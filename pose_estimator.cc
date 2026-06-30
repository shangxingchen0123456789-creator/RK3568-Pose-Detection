/**
 * @file pose_estimator.cc
 * @brief RKNN YOLOv8-Pose 人体姿态估计实现 (异步版本)
 * 
 * 核心优化策略:
 * 1. 异步推理 (Async Inference): 解码线程与NPU推理线程分离，避免NPU耗时(20~30ms)阻塞解码(5ms)
 *    采用 "Sample and Hold" 机制，主线程按需抽帧送入推理，不会堆积延迟。
 * 2. 低分辨率输入: 将模型输入修改为 320x320，使 NPU 推理速度提升近 4 倍，满足实时性要求。
 * 3. 硬件预处理: 预留 RGA 加速接口，卸载 CPU 的 Resize/CVTCOLOR 压力。
 */

#include "pose_estimator.h"
#include <fstream>
#include <algorithm>
#include <cstring>
#include <cmath>
#include <chrono>

// RGA 支持 (条件编译)
#ifdef USE_RGA
#include "im2d.h"
#include "RgaUtils.h"
#endif

// ============================================================================
// 工具函数与数学辅助计算
// ============================================================================

static unsigned char* load_model(const char* filename, int* model_size) {
    std::ifstream file(filename, std::ios::binary | std::ios::ate);
    if (!file.is_open()) {
        printf("Error: Cannot open model file: %s\n", filename);
        return nullptr;
    }
    
    *model_size = static_cast<int>(file.tellg());
    file.seekg(0, std::ios::beg);
    
    unsigned char* model_data = new unsigned char[*model_size];
    file.read(reinterpret_cast<char*>(model_data), *model_size);
    file.close();
    
    return model_data;
}

static void dump_tensor_attr(rknn_tensor_attr* attr) {
    printf("  index=%d, name=%s, n_dims=%d, dims=[%d, %d, %d, %d]\n",
           attr->index, attr->name, attr->n_dims,
           attr->dims[0], attr->dims[1], attr->dims[2], attr->dims[3]);
}

static inline float sigmoid(float x) {
    return 1.0f / (1.0f + expf(-x));
}

static float dfl_softmax(const float* data, int len) {
    float sum = 0;
    float result = 0;
    for (int i = 0; i < len; i++) {
        sum += expf(data[i]);
    }
    for (int i = 0; i < len; i++) {
        float weight = expf(data[i]) / sum;
        result += weight * i;
    }
    return result;
}

// ============================================================================
// PoseEstimator 实现
// ============================================================================

PoseEstimator::PoseEstimator()
    : initialized_(false)
    , ctx_(0)
    , model_input_width_(640)
    , model_input_height_(640)
    , model_input_channel_(3)
    , use_low_resolution_(true)
    , input_attrs_(nullptr)
    , output_attrs_(nullptr)
    , thread_running_(false)
    , has_pending_frame_(false)
    , pending_img_width_(0)
    , pending_img_height_(0) {
    memset(&io_num_, 0, sizeof(io_num_));
}

PoseEstimator::~PoseEstimator() {
    deinit();
}

PoseEstimator& PoseEstimator::getInstance() {
    static PoseEstimator instance;
    return instance;
}

int PoseEstimator::init(const char* model_path, bool use_320) {
    if (initialized_) {
        printf("PoseEstimator already initialized\n");
        return 0;
    }
    
    use_low_resolution_ = use_320;
    printf("PoseEstimator: Loading model from %s (use 320x320: %s)\n", 
           model_path, use_320 ? "YES" : "NO");
    
    int model_size = 0;
    unsigned char* model_data = load_model(model_path, &model_size);
    if (!model_data) {
        return -1;
    }
    
    // 2. 初始化 RKNN 环境并分配上下文 ctx_
    int ret = rknn_init(&ctx_, model_data, model_size, 0, NULL);
    delete[] model_data;
    
    if (ret < 0) {
        printf("Error: rknn_init failed, ret=%d\n", ret);
        return -1;
    }
    
    rknn_sdk_version version;
    ret = rknn_query(ctx_, RKNN_QUERY_SDK_VERSION, &version, sizeof(version));
    if (ret == 0) {
        printf("RKNN SDK Version: %s, Driver Version: %s\n",
               version.api_version, version.drv_version);
    }
    
    ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num_, sizeof(io_num_));
    if (ret < 0) {
        printf("Error: rknn_query IN_OUT_NUM failed\n");
        rknn_destroy(ctx_);
        return -1;
    }
    printf("Model input num: %d, output num: %d\n", io_num_.n_input, io_num_.n_output);
    
    input_attrs_ = new rknn_tensor_attr[io_num_.n_input];
    memset(input_attrs_, 0, sizeof(rknn_tensor_attr) * io_num_.n_input);
    for (uint32_t i = 0; i < io_num_.n_input; i++) {
        input_attrs_[i].index = i;
        rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &input_attrs_[i], sizeof(rknn_tensor_attr));
        printf("Input tensor %d:\n", i);
        dump_tensor_attr(&input_attrs_[i]);
    }
    
    output_attrs_ = new rknn_tensor_attr[io_num_.n_output];
    memset(output_attrs_, 0, sizeof(rknn_tensor_attr) * io_num_.n_output);
    for (uint32_t i = 0; i < io_num_.n_output; i++) {
        output_attrs_[i].index = i;
        rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &output_attrs_[i], sizeof(rknn_tensor_attr));
        printf("Output tensor %d:\n", i);
        dump_tensor_attr(&output_attrs_[i]);
    }
    
    if (input_attrs_[0].fmt == RKNN_TENSOR_NCHW) {
        model_input_channel_ = input_attrs_[0].dims[1];
        model_input_height_ = input_attrs_[0].dims[2];
        model_input_width_ = input_attrs_[0].dims[3];
    } else {
        model_input_height_ = input_attrs_[0].dims[1];
        model_input_width_ = input_attrs_[0].dims[2];
        model_input_channel_ = input_attrs_[0].dims[3];
    }
    printf("Model input size: %dx%dx%d\n", model_input_width_, model_input_height_, model_input_channel_);
    
    initialized_ = true;
    
    // 启动异步推理线程
    thread_running_ = true;
    inference_thread_ = std::thread(&PoseEstimator::inferenceThread, this);
    
    printf("PoseEstimator initialized (async mode)\n");
    return 0;
}

void PoseEstimator::deinit() {
    // 停止推理线程
    if (thread_running_) {
        thread_running_ = false;
        input_cv_.notify_all();
        if (inference_thread_.joinable()) {
            inference_thread_.join();
        }
    }
    
    if (input_attrs_) {
        delete[] input_attrs_;
        input_attrs_ = nullptr;
    }
    if (output_attrs_) {
        delete[] output_attrs_;
        output_attrs_ = nullptr;
    }
    if (ctx_) {
        rknn_destroy(ctx_);
        ctx_ = 0;
    }
    initialized_ = false;
    printf("PoseEstimator deinitialized\n");
}

/**
 * @brief 提交图像进行异步推理（生产者入口）
 * 
 * 核心优化点：
 * 1. 降低主线程阻塞：主线程只负责快速缩放并放入队列，不等待 NPU 运行。
 * 2. 内存带宽优化：如果开启低分辨率模式，在拷贝到子线程前先 resize，减少内存拷贝开销。
 * 3. 抽样保持机制：如果子线程忙，新帧会覆盖旧帧，确保检测到的总是最新画面，无延迟堆积。
 */
void PoseEstimator::submitFrame(const cv::Mat& img) {
    if (!initialized_ || img.empty()) return;
    
    // 加锁保护 pending_frame_，防止推理线程正在读取时被修改
    std::lock_guard<std::mutex> lock(input_mutex_);
    
    if (use_low_resolution_) {
        // --- 第一级预处理：快速下采样 ---
        // 使用 INTER_NEAREST（最近邻插值）是最快的缩放算法，几乎不占 CPU
        int target_size = 320; 
        float scale = std::min((float)target_size / img.cols, (float)target_size / img.rows);
        int new_w = static_cast<int>(img.cols * scale);
        int new_h = static_cast<int>(img.rows * scale);
        cv::resize(img, pending_frame_, cv::Size(new_w, new_h), 0, 0, cv::INTER_NEAREST);
    } else {
        // 全分辨率模式，直接拷贝
        img.copyTo(pending_frame_);
    }
    
    // 记录原始宽高，这是后续将坐标映射回原图的唯一依据
    pending_img_width_ = img.cols;
    pending_img_height_ = img.rows;
    has_pending_frame_ = true;
    
    // 唤醒处于阻塞等待状态的推理线程
    input_cv_.notify_one();
}

int PoseEstimator::getLatestResults(std::vector<PoseResult>& poses) {
    std::lock_guard<std::mutex> lock(output_mutex_);
    poses = latest_poses_;
    return static_cast<int>(poses.size());
}

/**
 * @brief 推理执行子线程（消费者核心）
 * 
 * 流程：等待主线程信号 -> 取帧 -> 最终预处理 -> NPU 推理 -> 后处理解码 -> 更新结果
 */
void PoseEstimator::inferenceThread() {
    printf("[AsyncInference] Thread started\n");
    
    while (thread_running_) {
        cv::Mat frame;
        int orig_width, orig_height;
        
        // --- 1. 等待新任务 ---
        {
            std::unique_lock<std::mutex> lock(input_mutex_);
            // 使用条件变量阻塞，直到有新帧或线程关闭，避免空转消耗 CPU
            input_cv_.wait(lock, [this] { 
                return has_pending_frame_ || !thread_running_; 
            });
            
            if (!thread_running_) break;
            
            // 拷贝出待处理的图像，随即将 lock 释放，让主线程能立刻塞入下一帧
            frame = pending_frame_.clone();
            orig_width = pending_img_width_;
            orig_height = pending_img_height_;
            has_pending_frame_ = false; 
        }
        
        if (frame.empty()) continue;
        
        // --- 2. 最终预处理 (Letterbox) ---
        cv::Mat input_img;
        float scale;
        int pad_x, pad_y;
        preprocess(frame, input_img, scale, pad_x, pad_y);
        
        // --- 3. 准备 NPU 输入数据包 ---
        rknn_input inputs[1];
        memset(inputs, 0, sizeof(inputs));
        inputs[0].index = 0;
        inputs[0].type = RKNN_TENSOR_UINT8; // NPU 输入通常使用 Uint8 量化数据，速度最快
        inputs[0].size = model_input_width_ * model_input_height_ * model_input_channel_;
        inputs[0].fmt = RKNN_TENSOR_NHWC;  // YOLO 模型通常采用 NHWC (RGBRGB...) 排布
        inputs[0].buf = input_img.data;
        
        int ret = rknn_inputs_set(ctx_, io_num_.n_input, inputs);
        if (ret < 0) continue;
        
        // --- 4. 真正执行推理 (最耗时的一步) ---
        // 这是在 NPU 硬件上运行的，耗时一般在 20ms - 40ms 左右
        ret = rknn_run(ctx_, nullptr);
        if (ret < 0) continue;
        
        // --- 5. 获取原始输出张量 ---
        rknn_output outputs[io_num_.n_output];
        memset(outputs, 0, sizeof(outputs));
        for (uint32_t i = 0; i < io_num_.n_output; i++) {
            outputs[i].want_float = 1;  // 让 SDK 自动做反量化，直接吐出 float32，方便后处理计算
        }
        
        ret = rknn_outputs_get(ctx_, io_num_.n_output, outputs, NULL);
        if (ret < 0) continue;
        
        // --- 6. 后处理与坐标还原 ---
        std::vector<PoseResult> poses;
        
        // 如果开启了低分辨率，这里的总缩放需要叠加两层的 scale
        float total_scale = scale;
        if (use_low_resolution_) {
            float pre_scale = std::min(320.0f / orig_width, 320.0f / orig_height);
            total_scale = scale * pre_scale;
        }
        
        // 解码输出结果，将检测到的 Pose 放入结果向量
        postprocess(outputs, io_num_.n_output, poses, total_scale, pad_x, pad_y,
                    orig_width, orig_height, 0.5f, 0.45f);
        
        // 关键：释放 SDK 申请的推理输出内存，否则会造成严重的硬件内存泄漏
        rknn_outputs_release(ctx_, io_num_.n_output, outputs);
        
        // --- 7. 更新全局最新结果 ---
        {
            // 加锁后将结果 std::move 到共享区域，供 drawSkeleton 获取
            std::lock_guard<std::mutex> lock(output_mutex_);
            latest_poses_ = std::move(poses);
        }
    }
    
    printf("[AsyncInference] Thread stopped\n");
}

int PoseEstimator::preprocess(const cv::Mat& img, cv::Mat& input_img, 
                               float& scale, int& pad_x, int& pad_y) {
    int img_w = img.cols;
    int img_h = img.rows;
    
    float scale_w = (float)model_input_width_ / img_w;
    float scale_h = (float)model_input_height_ / img_h;
    scale = std::min(scale_w, scale_h);
    
    int new_w = static_cast<int>(img_w * scale);
    int new_h = static_cast<int>(img_h * scale);
    
    pad_x = (model_input_width_ - new_w) / 2;
    pad_y = (model_input_height_ - new_h) / 2;
    
#ifdef USE_RGA
    // RGA 硬件加速 (如果可用)
    // TODO: 实现 RGA 加速版本
    // imresize(src_buf, dst_buf, ...);
#endif
    
    // OpenCV 版本 (软件实现)
    cv::Mat resized;
    cv::resize(img, resized, cv::Size(new_w, new_h), 0, 0, cv::INTER_LINEAR);
    
    input_img = cv::Mat(model_input_height_, model_input_width_, CV_8UC3, cv::Scalar(128, 128, 128));
    resized.copyTo(input_img(cv::Rect(pad_x, pad_y, new_w, new_h)));
    
    cv::cvtColor(input_img, input_img, cv::COLOR_BGR2RGB);
    
    return 0;
}

/**
 * @brief YOLOv8-Pose 后处理算法
 * 
 * YOLOv8-Pose 输出通常分为多个头 (为了特征金字塔 P3/P4/P5):
 * 这里假设输出有 4 个张量:
 * [0-2]: 检测头 (Det), 分别对应 8x8, 16x16, 32x32 降采样网格
 * [3]: 关键点头 (Kpt)，包含所有 Anchor 的关键点预测
 * 
 * 处理步骤:
 * 1. 遍历特征图，利用 Sigmoid 获取置信度 (Conf)
 * 2. 对高置信度目标，利用 DFL (Distribution Focal Loss) 解码 BBox 坐标
 * 3. 提取对应的 17 个关键点 (Kpt x, y, conf)
 * 4. 坐标逆缩放映射回原图尺寸
 * 5. NMS (非极大值抑制) 去除重叠框
 */
/**
 * @brief YOLOv8-Pose 后处理算法核心（从张量解包到人体姿态结果）
 */
int PoseEstimator::postprocess(rknn_output* outputs, int output_count,
                                std::vector<PoseResult>& poses,
                                float scale, int pad_x, int pad_y,
                                int img_width, int img_height,
                                float conf_threshold, float nms_threshold) {
    if (output_count < 4) {
        return -1;
    }
    
    // YOLOv8 采用特征金字塔结构，共有三个不同分辨率的网格层 (P3, P4, P5)
    const int strides[] = {8, 16, 32};
    const int grid_sizes[] = {80, 40, 20}; // 模型输入 640/stride 得到的网格
    const int DFL_LEN = 16;  // DFL 预测层长度
    
    // 第四个张量 outputs[3] 包含了全图所有锚点的关键点信息
    float* kpt_data = (float*)outputs[3].buf;
    
    std::vector<PoseResult> candidates;
    int anchor_idx = 0; // 全图锚点索引，累加定位 kpt 
    
    // 遍历每一个检测头（80x80, 40x40, 20x20）
    for (int head = 0; head < 3; head++) {
        float* det_data = (float*)outputs[head].buf;
        int grid_h = grid_sizes[head];
        int grid_w = grid_sizes[head];
        int stride = strides[head];
        
        // 遍历网格中的每一个中心点
        for (int y = 0; y < grid_h; y++) {
            for (int x = 0; x < grid_w; x++) {
                int idx = y * grid_w + x;
                
                // 1. 提取置信度：跳过前面的偏移量数据，直接读取最后一位
                float conf = sigmoid(det_data[64 * grid_h * grid_w + idx]);
                
                // 海选：过滤掉置信度不足的点
                if (conf < conf_threshold) {
                    anchor_idx++;  // 即使跳过，也要累加索引以对齐关键点数据
                    continue;
                }
                
                // 2. 解码边界框 (BBox)：使用 DFL 算法
                // 模型预测的是左右上下四个方向到网格中心的“距离分布”
                float dfl_box[4];
                for (int i = 0; i < 4; i++) {
                    float dfl_vals[DFL_LEN];
                    for (int j = 0; j < DFL_LEN; j++) {
                        dfl_vals[j] = det_data[(i * DFL_LEN + j) * grid_h * grid_w + idx];
                    }
                    // 对 16 个预测值求 Softmax 期望，得到精准的距离值
                    dfl_box[i] = dfl_softmax(dfl_vals, DFL_LEN);
                }
                
                // 计算当前网格在 640x640 画布上的绝对坐标
                float cx = (x + 0.5f) * stride;
                float cy = (y + 0.5f) * stride;
                float x1 = cx - dfl_box[0] * stride;
                float y1 = cy - dfl_box[1] * stride;
                float x2 = cx + dfl_box[2] * stride;
                float y2 = cy + dfl_box[3] * stride;
                
                PoseResult pose;
                // --- 坐标逆变换：将 640 画布坐标映射回 1080P/720P 原图 ---
                pose.x1 = (x1 - pad_x) / scale;
                pose.y1 = (y1 - pad_y) / scale;
                pose.x2 = (x2 - pad_x) / scale;
                pose.y2 = (y2 - pad_y) / scale;
                pose.score = conf;
                
                // 边界裁切限制
                pose.x1 = std::max(0.0f, std::min(pose.x1, (float)img_width));
                pose.y1 = std::max(0.0f, std::min(pose.y1, (float)img_height));
                pose.x2 = std::max(0.0f, std::min(pose.x2, (float)img_width));
                pose.y2 = std::max(0.0f, std::min(pose.y2, (float)img_height));
                
                // 3. 提取关键点 (Keypoints)
                for (int k = 0; k < 17; k++) {
                    // 索引公式：第 k 个关节 * 3(x,y,conf) * 全图总锚点数(8400) + 分量偏移 + 人的编号
                    float kx = kpt_data[k * 3 * 8400 + 0 * 8400 + anchor_idx];
                    float ky = kpt_data[k * 3 * 8400 + 1 * 8400 + anchor_idx];
                    float kc = sigmoid(kpt_data[k * 3 * 8400 + 2 * 8400 + anchor_idx]);
                    
                    // 关键点也同样需要做逆缩放还原
                    pose.keypoints[k].x = (kx - pad_x) / scale;
                    pose.keypoints[k].y = (ky - pad_y) / scale;
                    pose.keypoints[k].confidence = kc;
                    
                    pose.keypoints[k].x = std::max(0.0f, std::min(pose.keypoints[k].x, (float)img_width));
                    pose.keypoints[k].y = std::max(0.0f, std::min(pose.keypoints[k].y, (float)img_height));
                }
                
                candidates.push_back(pose);
                anchor_idx++;
            }
        }
    }
    
    // NMS：非极大值抑制。移除针对同一目标的重复检测框
    nms(candidates, nms_threshold);
    poses = std::move(candidates);
    return 0;
}

float PoseEstimator::iou(const PoseResult& a, const PoseResult& b) {
    float inter_x1 = std::max(a.x1, b.x1);
    float inter_y1 = std::max(a.y1, b.y1);
    float inter_x2 = std::min(a.x2, b.x2);
    float inter_y2 = std::min(a.y2, b.y2);
    
    float inter_w = std::max(0.0f, inter_x2 - inter_x1);
    float inter_h = std::max(0.0f, inter_y2 - inter_y1);
    float inter_area = inter_w * inter_h;
    
    float area_a = (a.x2 - a.x1) * (a.y2 - a.y1);
    float area_b = (b.x2 - b.x1) * (b.y2 - b.y1);
    
    return inter_area / (area_a + area_b - inter_area + 1e-6f);
}

void PoseEstimator::nms(std::vector<PoseResult>& poses, float nms_threshold) {
    std::sort(poses.begin(), poses.end(), [](const PoseResult& a, const PoseResult& b) {
        return a.score > b.score;
    });
    
    std::vector<bool> suppressed(poses.size(), false);
    std::vector<PoseResult> result;
    
    for (size_t i = 0; i < poses.size(); i++) {
        if (suppressed[i]) continue;
        
        result.push_back(poses[i]);
        
        for (size_t j = i + 1; j < poses.size(); j++) {
            if (suppressed[j]) continue;
            if (iou(poses[i], poses[j]) > nms_threshold) {
                suppressed[j] = true;
            }
        }
    }
    
    poses = std::move(result);
}

void PoseEstimator::drawSkeleton(cv::Mat& img, const std::vector<PoseResult>& poses) {
    cv::Scalar skeleton_color(0, 255, 0);
    cv::Scalar keypoint_color(0, 0, 255);
    cv::Scalar bbox_color(255, 0, 0);
    
    for (const auto& pose : poses) {
        cv::rectangle(img, 
                      cv::Point(static_cast<int>(pose.x1), static_cast<int>(pose.y1)),
                      cv::Point(static_cast<int>(pose.x2), static_cast<int>(pose.y2)),
                      bbox_color, 2);
        
        char text[32];
        snprintf(text, sizeof(text), "%.2f", pose.score);
        cv::putText(img, text, 
                    cv::Point(static_cast<int>(pose.x1), static_cast<int>(pose.y1) - 5),
                    cv::FONT_HERSHEY_SIMPLEX, 0.5, bbox_color, 1);
        
        int num_connections = sizeof(SKELETON_CONNECTIONS) / sizeof(SKELETON_CONNECTIONS[0]);
        for (int i = 0; i < num_connections; i++) {
            int idx1 = SKELETON_CONNECTIONS[i][0];
            int idx2 = SKELETON_CONNECTIONS[i][1];
            
            const auto& kp1 = pose.keypoints[idx1];
            const auto& kp2 = pose.keypoints[idx2];
            
            if (kp1.confidence > 0.3f && kp2.confidence > 0.3f) {
                cv::line(img,
                         cv::Point(static_cast<int>(kp1.x), static_cast<int>(kp1.y)),
                         cv::Point(static_cast<int>(kp2.x), static_cast<int>(kp2.y)),
                         skeleton_color, 2);
            }
        }
        
        for (int k = 0; k < 17; k++) {
            const auto& kp = pose.keypoints[k];
            if (kp.confidence > 0.3f) {
                cv::circle(img, 
                           cv::Point(static_cast<int>(kp.x), static_cast<int>(kp.y)),
                           4, keypoint_color, -1);
            }
        }
    }
}
