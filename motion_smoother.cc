#include "motion_smoother.h"
#include <cmath>
#include <algorithm>
#include <iostream>
#include <chrono>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

// MVP 宏块大小 (Rockchip 默认 16x16)
#define MB_SIZE 16

MotionSmoother::MotionSmoother() 
    : min_cutoff_(1.0f), beta_(0.0f), d_cutoff_(1.0f), initialized_(false)
{
}

MotionSmoother& MotionSmoother::getInstance() {
    static MotionSmoother instance;
    return instance;
}

void MotionSmoother::init(float min_cutoff, float beta, float d_cutoff) {
    min_cutoff_ = min_cutoff;
    beta_ = beta;
    d_cutoff_ = d_cutoff;
    initialized_ = true;
    printf("[MotionSmoother] Init: min_fc=%.2f, beta=%.3f\n", min_cutoff, beta);
}

// 辅助函数: 获取当前时间戳 (秒)
static double get_timestamp() {
    using namespace std::chrono;
    return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count() / 1000000.0;
}

// 辅助函数: 计算低通滤波 alpha
static float calculate_alpha(float cutoff, double dt) {
    if (cutoff <= 0.0f) return 1.0f; // No filtering
    float tau = 1.0f / (2.0f * M_PI * cutoff);
    return 1.0f / (1.0f + tau / dt);
}

std::vector<PoseResult> MotionSmoother::update(
    const std::vector<PoseResult>& raw_poses,
    const void* mv_data,
    size_t mv_size,
    int width,
    int height
) {
    if (!initialized_ || raw_poses.empty()) {
        return raw_poses;
    }

    // 1. 准备 MvInfo 数组
    const MvInfo* mvs = nullptr;
    size_t mv_count = 0;
    int mv_stride = 0; // 横向有多少个宏块

    if (mv_data && mv_size > 0) {
        // 假设 mv_data 是连续的 MvInfo 数组
        // 校验大小是否匹配
        size_t mb_cols = (width + MB_SIZE - 1) / MB_SIZE;
        size_t mb_rows = (height + MB_SIZE - 1) / MB_SIZE;
        mv_count = mb_cols * mb_rows;
        
        // 简单校验：如果传入的大小至少够存这么多结构体
        if (mv_size >= mv_count * sizeof(MvInfo)) {
            mvs = (const MvInfo*)mv_data;
            mv_stride = mb_cols;
        } else {
             // 可能是数据格式不匹配，或者压缩后的格式
             // 为安全起见，若大小不符则忽略MV，仅做基础平滑
             // printf("[MotionSmoother] Warning: MV size mismatch. Expected >= %zu, got %zu\n", mv_count * sizeof(MvInfo), mv_size);
        }
    }

    // 2.【发明点3】全局运动补偿 (GMC)
    cv::Point2f global_mv(0.0f, 0.0f);
    if (mvs) {
        global_mv = getGlobalMotionVector(mvs, mv_count);
        if (std::abs(global_mv.x) > 0.1 || std::abs(global_mv.y) > 0.1) {
            // printf("[MotionSmoother] GMC: (%.2f, %.2f)\n", global_mv.x, global_mv.y);
        }
    }

    double current_time = get_timestamp();
    std::vector<PoseResult> smoothed_poses = raw_poses; // 复制一份

    // 对检测到的每个人进行处理
    // 注意：这里简单通过索引对应，实际应用应该使用 tracking_id
    for (size_t i = 0; i < smoothed_poses.size(); ++i) {
        int person_id = i; // 暂时用索引代替ID
        
        // 确保状态存在
        if (filter_states_.find(person_id) == filter_states_.end()) {
            filter_states_[person_id] = PersonFilterState();
        }

        // 3. 遍历17个关键点
        for (int k = 0; k < 17; ++k) {
            float raw_x = raw_poses[i].keypoints[k].x;
            float raw_y = raw_poses[i].keypoints[k].y;
            float conf = raw_poses[i].keypoints[k].confidence;

            // 如果置信度太低，直接跳过或者重置滤波器
            if (conf < 0.2f) {
                continue;
            }

            // 4.【发明点1 & 2】获取该点的局部 MV (SAD 加权)
            // 注意：NPU输出的坐标通常是像素坐标 (0~width)，如果是归一化的需转换
            // 假设 PoseResult 里是像素坐标
            cv::Point2f kp_pos(raw_x, raw_y);
            cv::Point2f local_mv(0.0f, 0.0f);

            if (mvs) {
                local_mv = getLocalMotionVector(kp_pos, mvs, mv_stride, width, height);
            }

            // 5.【发明点3】计算净运动向量 (Net Motion Vector)
            // Net = Local - Global
            float vx_net = local_mv.x - global_mv.x;
            float vy_net = local_mv.y - global_mv.y;
            
            // MV 模长，作为"真实速度"的观测值
            float v_magnitude = std::sqrt(vx_net * vx_net + vy_net * vy_net);

            // 6.【发明点4】调用 MV 驱动的 1 Euro Filter
            // 分别平滑 X 和 Y，但使用同一个速度模长 v_magnitude 来控制截止频率 fc
            // 这是为了保证 X/Y 轴的延迟一致，防止轨迹畸变
            
            float smooth_x = filterLowPass(raw_x, v_magnitude, k, 0, current_time, person_id);
            float smooth_y = filterLowPass(raw_y, v_magnitude, k, 1, current_time, person_id);

            // 写回结果
            smoothed_poses[i].keypoints[k].x = smooth_x;
            smoothed_poses[i].keypoints[k].y = smooth_y;
        }
    }

    return smoothed_poses;
}

cv::Point2f MotionSmoother::getLocalMotionVector(
    const cv::Point2f& kp, 
    const MvInfo* mvs, 
    int mv_stride, 
    int width, 
    int height
) {
    // 映射到宏块坐标
    int mb_x = (int)(kp.x) / MB_SIZE;
    int mb_y = (int)(kp.y) / MB_SIZE;
    int mb_cols = (width + MB_SIZE - 1) / MB_SIZE;
    int mb_rows = (height + MB_SIZE - 1) / MB_SIZE;

    // 边界检查
    if (mb_x < 0 || mb_x >= mb_cols || mb_y < 0 || mb_y >= mb_rows) {
        return cv::Point2f(0, 0);
    }

    // 【发明点1】SAD 加权 3x3 邻域
    float sum_vx = 0.0f;
    float sum_vy = 0.0f;
    float sum_weight = 0.0f;

    // 搜索 3x3 邻域
    for (int dy = -1; dy <= 1; ++dy) {
        for (int dx = -1; dx <= 1; ++dx) {
            int cx = mb_x + dx;
            int cy = mb_y + dy;

            if (cx >= 0 && cx < mb_cols && cy >= 0 && cy < mb_rows) {
                int idx = cy * mv_stride + cx;
                const MvInfo& mv = mvs[idx];

                // 【发明点1】权重 w = 1 / (SAD + epsilon)
                // SAD越小，置信度越高
                float weight = 1.0f / (mv.sad + 1.0f);
                
                // MvInfo 中的 xy 通常是 1/4 像素精度，需要除以4
                // 注意：具体格式取决于MPP解码器的实现，这里假设是带小数的定点数
                float vx = mv.x / 4.0f; 
                float vy = mv.y / 4.0f;

                sum_vx += vx * weight;
                sum_vy += vy * weight;
                sum_weight += weight;
            }
        }
    }

    if (sum_weight > 0.0001f) {
        return cv::Point2f(sum_vx / sum_weight, sum_vy / sum_weight);
    } else {
        return cv::Point2f(0, 0);
    }
}

cv::Point2f MotionSmoother::getGlobalMotionVector(const MvInfo* mvs, size_t count) {
    // 【发明点2】直方图众数法
    // 简化实现：对 x 和 y 分别统计
    // 假设运动范围在 -64 到 +64 像素之间，以 1/4 像素为单位
    
    // 为了性能，只采样部分点 (例如每隔4个点取一个)
    if (count == 0) return cv::Point2f(0,0);
    
    // 简单桶计数
    // Map: value -> count
    // MV 值通常集中在 0 附近
    // 这里用一个简单数组做桶，为了速度
    const int RANGE = 128; // +/- 32 pixels
    const int OFFSET = RANGE;
    int hist_x[2 * RANGE + 1] = {0};
    int hist_y[2 * RANGE + 1] = {0};

    size_t step = (count > 1000) ? 4 : 1; // 降采样
    for (size_t i = 0; i < count; i += step) {
        int vx = mvs[i].x / 4; // 取整像素
        int vy = mvs[i].y / 4;
        
        if (vx >= -RANGE && vx <= RANGE) hist_x[vx + OFFSET]++;
        if (vy >= -RANGE && vy <= RANGE) hist_y[vy + OFFSET]++;
    }

    // 找众数
    int max_x = 0, mode_x = 0;
    int max_y = 0, mode_y = 0;

    for (int i = 0; i < 2 * RANGE + 1; ++i) {
        if (hist_x[i] > max_x) { max_x = hist_x[i]; mode_x = i - OFFSET; }
        if (hist_y[i] > max_y) { max_y = hist_y[i]; mode_y = i - OFFSET; }
    }

    // 如果众数的数量占比太低，说明是杂乱运动，GMC设为0
    // 例如众数占比 < 20%
    if (max_x < (count / step) * 0.2) mode_x = 0;
    if (max_y < (count / step) * 0.2) mode_y = 0;

    return cv::Point2f((float)mode_x, (float)mode_y);
}

float MotionSmoother::filterLowPass(
    float raw_val, 
    float mv_velocity, 
    int kp_idx, 
    int axis, 
    double timestamp,
    int person_id
) {
    OneEuroState& state = (axis == 0) 
        ? filter_states_[person_id].kps_x[kp_idx] 
        : filter_states_[person_id].kps_y[kp_idx];

    if (state.first_run) {
        state.x_prev = raw_val;
        state.dx_prev = 0.0f;
        state.t_prev = timestamp;
        state.first_run = false;
        return raw_val;
    }

    double dt = timestamp - state.t_prev;
    // 防止 dt 过小或过大
    if (dt <= 0.0) return state.x_prev; 
    if (dt > 1.0) { // 丢帧太久，重置
        state.x_prev = raw_val;
        state.t_prev = timestamp;
        return raw_val;
    }

    // 更新时间
    state.t_prev = timestamp;

    // --- 【发明点4】截止频率计算 ---
    // 传统 1 Euro: fc = min + beta * |dx|
    // 本发明: fc = min + beta * |mv_velocity|
    // 使用 MV 直接作为速度观测，避免了 dx 的噪声反馈
    
    // 但是，为了平滑性，最好也对速度本身做一点点低通 (d_cutoff)，但这会引入延迟
    // 专利建议直接使用 MV 瞬时值，或者极轻微的平滑
    float cutoff = min_cutoff_ + beta_ * std::abs(mv_velocity);

    // 计算 alpha
    float alpha = calculate_alpha(cutoff, dt);

    // 滤波
    float x_hat = alpha * raw_val + (1.0f - alpha) * state.x_prev;

    // 更新状态
    state.x_prev = x_hat;
    
    // 更新 dx (仅用于调试或后续扩展，当前逻辑不需要 dx 反馈到 fc)
    // state.dx_prev = (x_hat - state.x_prev) / dt; 

    return x_hat;
}
