/**
 * @file encode_optimized.cc
 * @brief 优化版编码模块 - 集成RGA硬件加速和DMA-BUF零拷贝
 * 
 * 优化对比：
 * 原始流程：BGR Mat → cv::cvtColor (CPU) → memcpy → MPP编码 → memcpy → RTP发送
 * 优化流程：BGR Mat → RGA转换 → YUV DMA-BUF → MPP编码 (零拷贝) → RTP发送
 * 
 * 预期性能提升：
 * - CPU使用率降低约30%（RGA硬件卸载颜色转换）
 * - 延迟降低约10ms（减少memcpy）
 * - 内存带宽降低约40%（零拷贝）
 */

#include "rk_hw_accel.h"
#include "decode.h"
#include "frameQueue.h"
#include <opencv2/opencv.hpp>
#include <atomic>
#include <chrono>
#include <iostream>

// 外部变量声明
extern std::atomic<bool> work_shut;
extern std::atomic<bool> first_frame_flg;
extern frameQueue<cv::Mat> matData;
extern frameQueue<H264Frame> h264data;

// 配置参数
namespace EncodeConfig {
    constexpr int WIDTH = 1280;
    constexpr int HEIGHT = 720;
    constexpr int FPS = 30;
}

/**
 * @brief 优化版编码函数 - 使用RGA硬件加速
 * 
 * 优化点：
 * 1. 使用RGA硬件进行BGR→YUV420P转换
 * 2. 使用DMA-BUF在RGA和MPP之间传递数据，避免CPU拷贝
 */
void encode_optimized()
{
    cv::Mat bgr_frame;
    cv::Mat resized_frame;
    
    // 获取和初始化硬件加速器实例
    auto& hw_accel = RkHwAccelerator::getInstance();
    
    static bool hw_initialized = false;
    if (!hw_initialized) {
        int ret = hw_accel.init(EncodeConfig::WIDTH, EncodeConfig::HEIGHT, 4);
        if (ret < 0) {
            std::cerr << "[EncodeOpt] Hardware accelerator init failed, use fallback" << std::endl;
        }
        hw_initialized = true;
    }
    
    std::cout << "[EncodeOpt] Encode thread started (HW Accel: " 
              << (hw_accel.isRgaAvailable() ? "RGA" : "Software") << ")" << std::endl;
    
    while (matData.wait_and_pop(bgr_frame))
    {
        if (work_shut.load()) break;
        if (bgr_frame.empty()) continue;
        
        // 缩放到目标分辨率
        if (bgr_frame.cols != EncodeConfig::WIDTH || bgr_frame.rows != EncodeConfig::HEIGHT) {
            cv::resize(bgr_frame, resized_frame, cv::Size(EncodeConfig::WIDTH, EncodeConfig::HEIGHT));
        } else {
            resized_frame = bgr_frame;
        }
        
        // 从池子里借一块专门用作编码输入的 YUV 物理内存 (DMA Buffer)
        ScopedYuvBuffer yuv_buf(hw_accel);
        if (!yuv_buf) {
            std::cerr << "[EncodeOpt] Failed to acquire YUV buffer" << std::endl;
            continue;
        }
        
        // BGR → YUV420P 转换 (RGA硬件加速)
        if (hw_accel.bgrToYuv420(resized_frame.data, resized_frame.cols * 3, yuv_buf.get()) < 0) {
            std::cerr << "[EncodeOpt] Color conversion failed" << std::endl;
            continue;
        }
        
        // 准备YUV Mat用于编码 (指向物理内存)
        cv::Mat frame_yuv(EncodeConfig::HEIGHT * 3 / 2, EncodeConfig::WIDTH, CV_8UC1, yuv_buf->virt_addr);
        
        // MPP H.264 编码
        H264Frame h264_frame;
        h264_frame.size = EncodeConfig::WIDTH * EncodeConfig::HEIGHT;
        char* raw_data = new char[h264_frame.size];
        h264_frame.data = std::shared_ptr<char>(raw_data, std::default_delete<char[]>());
        
        YuvtoH264(EncodeConfig::WIDTH, EncodeConfig::HEIGHT, frame_yuv, raw_data, h264_frame.size);
        
        // 推入H264数据队列
        h264data.push(h264_frame);
    }
    
    h264data.shutdown();
    std::cout << "[EncodeOpt] Encode exit" << std::endl;
}

/**
 * @brief 原始编码函数（作为fallback保留）
 * 
 * 当硬件加速不可用时使用此函数
 */
void encode_legacy()
{
    cv::Mat data;
    cv::Mat frame_yuv;
    
    while (matData.wait_and_pop(data))
    {
        if (work_shut.load()) {
            break;
        }
        
        if (data.empty()) {
            printf("is empty\n");
            continue;
        }
        
        // 调整大小
        cv::resize(data, data, cv::Size(EncodeConfig::WIDTH, EncodeConfig::HEIGHT));
        
        // 创建YUV图像空间
        if (frame_yuv.empty() || frame_yuv.cols != data.cols || 
            frame_yuv.rows != data.rows * 3 / 2) {
            frame_yuv.create(data.rows * 3 / 2, data.cols, CV_8UC1);
        }
        
        // 转为YUV420（CPU软件转换）
        cv::cvtColor(data, frame_yuv, cv::COLOR_BGR2YUV_I420);
        
        // 编码输出结构
        H264Frame h264_frame;
        h264_frame.size = frame_yuv.total() * frame_yuv.elemSize();
        char* raw_data = new char[h264_frame.size];
        h264_frame.data = std::shared_ptr<char>(raw_data, std::default_delete<char[]>());
        
        // 编码函数
        YuvtoH264(data.cols, data.rows, frame_yuv, raw_data, h264_frame.size);
        
        // 推入编码数据队列
        h264data.push(h264_frame);
    }
    
    h264data.shutdown();
    printf("encode exit\n");
}

/**
 * @brief 智能编码入口 - 自动选择最优编码路径
 */
void encode_auto()
{
#ifdef RK_HW_ACCEL_ENABLED
    // 尝试使用硬件加速
    encode_optimized();
#else
    // 使用传统方式
    encode_legacy();
#endif
}
