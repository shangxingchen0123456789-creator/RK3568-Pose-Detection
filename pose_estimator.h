/**
 * @file pose_estimator.h
 * @brief RKNN YOLOv8-Pose 人体姿态估计模块 (异步版本)
 * 
 * 支持 RGA 硬件加速、低分辨率输入、异步推理
 */

#ifndef _POSE_ESTIMATOR_H_
#define _POSE_ESTIMATOR_H_

#include <vector>
#include <string>
#include <thread>
#include <mutex>
#include <atomic>
#include <condition_variable>
#include <opencv2/opencv.hpp>
#include "rknn_api.h"

// ============================================================================
// 数据结构定义
// ============================================================================

struct PoseKeypoint {
    float x;
    float y;
    float confidence;
    
    PoseKeypoint() : x(0), y(0), confidence(0) {}
};

struct PoseResult {
    float x1, y1, x2, y2;
    float score;
    PoseKeypoint keypoints[17];
};

// COCO 17 关键点索引
enum CocoKeypoint {
    NOSE = 0, LEFT_EYE = 1, RIGHT_EYE = 2, LEFT_EAR = 3, RIGHT_EAR = 4,
    LEFT_SHOULDER = 5, RIGHT_SHOULDER = 6, LEFT_ELBOW = 7, RIGHT_ELBOW = 8,
    LEFT_WRIST = 9, RIGHT_WRIST = 10, LEFT_HIP = 11, RIGHT_HIP = 12,
    LEFT_KNEE = 13, RIGHT_KNEE = 14, LEFT_ANKLE = 15, RIGHT_ANKLE = 16
};

// 骨架连接定义
static const int SKELETON_CONNECTIONS[][2] = {
    {NOSE, LEFT_EYE}, {NOSE, RIGHT_EYE},
    {LEFT_EYE, LEFT_EAR}, {RIGHT_EYE, RIGHT_EAR},
    {LEFT_SHOULDER, RIGHT_SHOULDER},
    {LEFT_SHOULDER, LEFT_ELBOW}, {RIGHT_SHOULDER, RIGHT_ELBOW},
    {LEFT_ELBOW, LEFT_WRIST}, {RIGHT_ELBOW, RIGHT_WRIST},
    {LEFT_SHOULDER, LEFT_HIP}, {RIGHT_SHOULDER, RIGHT_HIP},
    {LEFT_HIP, RIGHT_HIP},
    {LEFT_HIP, LEFT_KNEE}, {RIGHT_HIP, RIGHT_KNEE},
    {LEFT_KNEE, LEFT_ANKLE}, {RIGHT_KNEE, RIGHT_ANKLE}
};

// ============================================================================
// 姿态估计器类 (异步版本)
// ============================================================================

class PoseEstimator {
public:
    /**
     * @brief 初始化姿态估计器
     * @param model_path RKNN 模型文件路径
     * @param use_320 使用 320x320 低分辨率输入 (默认 true)
     * @return 0 成功, <0 失败
     */
    int init(const char* model_path, bool use_320 = true);
    
    /**
     * @brief 释放资源
     */
    void deinit();
    
    /**
     * @brief 提交图像进行异步推理
     * @param img 输入 BGR 图像
     */
    void submitFrame(const cv::Mat& img);
    
    /**
     * @brief 获取最新的检测结果 (非阻塞)
     * @param poses 输出结果
     * @return 检测到的人数
     */
    int getLatestResults(std::vector<PoseResult>& poses);
    
    /**
     * @brief 在图像上绘制骨架
     */
    void drawSkeleton(cv::Mat& img, const std::vector<PoseResult>& poses);
    
    /**
     * @brief 获取单例实例
     */
    static PoseEstimator& getInstance();
    
    bool isInitialized() const { return initialized_; }

private:
    PoseEstimator();
    ~PoseEstimator();
    
    PoseEstimator(const PoseEstimator&) = delete;
    PoseEstimator& operator=(const PoseEstimator&) = delete;
    
    // 预处理 (支持 RGA 加速)
    int preprocess(const cv::Mat& img, cv::Mat& input_img, float& scale, int& pad_x, int& pad_y);
    
    // 后处理
    int postprocess(rknn_output* outputs, int output_count,
                    std::vector<PoseResult>& poses,
                    float scale, int pad_x, int pad_y,
                    int img_width, int img_height,
                    float conf_threshold, float nms_threshold);
    
    void nms(std::vector<PoseResult>& poses, float nms_threshold);
    float iou(const PoseResult& a, const PoseResult& b);
    
    // 异步推理线程函数
    void inferenceThread();

private:
    bool initialized_;
    rknn_context ctx_;
    
    int model_input_width_;
    int model_input_height_;
    int model_input_channel_;
    bool use_low_resolution_;  // 使用 320x320
    
    rknn_input_output_num io_num_;
    rknn_tensor_attr* input_attrs_;
    rknn_tensor_attr* output_attrs_;
    
    // 异步推理相关
    std::thread inference_thread_;
    std::atomic<bool> thread_running_;
    std::mutex input_mutex_;
    std::mutex output_mutex_;
    std::condition_variable input_cv_;
    
    cv::Mat pending_frame_;          // 待处理的帧
    bool has_pending_frame_;
    int pending_img_width_;
    int pending_img_height_;
    
    std::vector<PoseResult> latest_poses_;  // 最新结果
};

#endif // _POSE_ESTIMATOR_H_
