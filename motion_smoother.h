#ifndef _MOTION_SMOOTHER_H_
#define _MOTION_SMOOTHER_H_

#include <vector>
#include <cstdint>
#include <opencv2/opencv.hpp>
#include <map>
#include "rk_hw_accel.h" // For basic types if needed
#include "pose_estimator.h" // For PoseResult, Point

/**
 * @brief Rockchip MV 数据结构 (模拟典型布局)
 * 通常每16x16宏块对应一个结构体
 */
struct MvInfo {
    int16_t x;       // x向量 (通常是1/4像素精度)
    int16_t y;       // y向量
    uint32_t sad;    // 绝对误差和 (Sum of Absolute Differences)
    // 其他字段如 ref_idx 等在此省略，由实际硬件决定
};

/**
 * @brief 改进版 1 Euro Filter 状态
 */
struct OneEuroState {
    float x_prev;    // 上一次平滑后的值
    float dx_prev;   // 上一次的速度(导数)
    double t_prev;   // 上一次的时间戳
    bool first_run;

    OneEuroState() : x_prev(0), dx_prev(0), t_prev(0), first_run(true) {}
};

/**
 * @brief 基于运动向量的时空协同平滑器
 * 核心发明点：SAD加权局部MV + 全局运动补偿 + MV驱动的自适应滤波
 */
class MotionSmoother {
public:
    static MotionSmoother& getInstance();

    /**
     * @brief 初始化平滑器 parameters
     * @param min_cutoff 最小截止频率 (Hz) - 对应静态时的强力平滑
     * @param beta 速度系数 - 对应动态时的响应速度
     * @param d_cutoff 导数(速度)滤波器的截止频率 (Hz)
     */
    void init(float min_cutoff = 0.5f, float beta = 0.05f, float d_cutoff = 1.0f);

    /**
     * @brief 更新并平滑姿态关键点
     * @param raw_poses NPU输出的原始关键点
     * @param mv_data 解码器导出的MV数据指针
     * @param mv_size MV数据大小
     * @param width 图像宽度
     * @param height 图像高度
     * @return 平滑后的关键点列表
     */
    std::vector<PoseResult> update(
        const std::vector<PoseResult>& raw_poses,
        const void* mv_data,
        size_t mv_size,
        int width,
        int height
    );

private:
    MotionSmoother();
    ~MotionSmoother() = default;

    // 禁止拷贝
    MotionSmoother(const MotionSmoother&) = delete;
    MotionSmoother& operator=(const MotionSmoother&) = delete;

    /**
     * @brief 计算关键点处的局部精细运动向量 (SAD加权)
     */
    cv::Point2f getLocalMotionVector(
        const cv::Point2f& kp, 
        const MvInfo* mvs, 
        int mv_stride, 
        int width, 
        int height
    );

    /**
     * @brief 计算全局背景运动向量 (GMC) - 直方图众数法
     */
    cv::Point2f getGlobalMotionVector(
        const MvInfo* mvs, 
        size_t count
    );

    /**
     * @brief 执行单点 1 Euro 滤波 (MV驱动)
     */
    float filterLowPass(float raw_val, float mv_velocity, int kp_idx, int axis, double timestamp, int person_id);

private:
    float min_cutoff_;
    float beta_;
    float d_cutoff_;
    bool initialized_;

    // 每个关键点的滤波器状态 (假设最多支持6人，每人17个点，每个点有x,y两个轴)
    // 使用 map 映射: [person_id] -> State
    struct PersonFilterState {
        std::vector<OneEuroState> kps_x; // [17]
        std::vector<OneEuroState> kps_y; // [17]
        
        PersonFilterState() {
            kps_x.resize(17);
            kps_y.resize(17);
        }
    };
    
    std::map<int, PersonFilterState> filter_states_;
};

#endif // _MOTION_SMOOTHER_H_
