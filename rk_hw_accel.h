/**
 * @file rk_hw_accel.h
 * @brief RK3568 硬件加速模块 - RGA颜色空间转换 + DMA-BUF零拷贝
 * 
 * 优化亮点：
 * 1. 使用RGA硬件加速BGR→YUV420转换，替代OpenCV软件转换
 * 2. 使用DMA-BUF实现内存零拷贝，数据直接在硬件模块间共享
 * 3. 预分配Buffer池，避免频繁内存分配
 */

#ifndef _RK_HW_ACCEL_H_
#define _RK_HW_ACCEL_H_

#include <stdint.h>
#include <stdbool.h>
#include <memory>
#include <vector>
#include <mutex>

// MPP 相关头文件
#include "MPP/mpp/include/rk_mpi.h"
#include "MPP/mpp/include/mpp_buffer.h"
#include "MPP/mpp/include/mpp_frame.h"

// RGA 相关头文件 (需要在RK3568环境下编译)
#ifdef RK_HW_ACCEL_ENABLED
#include <RgaApi.h>
#include <im2d.h>
#include <rga.h>
#endif

/**
 * @brief DMA Buffer 封装结构
 * 用于在不同硬件模块间共享内存，避免数据拷贝
 */
struct DmaBuffer {
    int fd;              // DMA-BUF 文件描述符
    void* virt_addr;     // 虚拟地址（用于CPU访问）
    size_t size;         // Buffer 大小
    MppBuffer mpp_buf;   // MPP Buffer 句柄
    bool is_external;    // 是否为外部分配
    
    DmaBuffer() : fd(-1), virt_addr(nullptr), size(0), mpp_buf(nullptr), is_external(false) {}
    
    bool isValid() const { return fd >= 0 && virt_addr != nullptr; }
};

/**
 * @brief Buffer池配置
 */
struct BufferPoolConfig {
    uint32_t width;
    uint32_t height;
    uint32_t pool_size;      // 池中Buffer数量
    bool use_cacheable;      // 是否使用可缓存内存
};

/**
 * @brief RK3568 硬件加速器类
 * 
 * 功能：
 * 1. DMA-BUF 内存管理
 * 2. RGA 硬件颜色空间转换
 * 3. 与MPP编码器的零拷贝集成
 */
class RkHwAccelerator {
public:
    /**
     * @brief 初始化硬件加速器
     * @param width 图像宽度
     * @param height 图像高度
     * @param pool_size Buffer池大小（默认3个Buffer用于三缓冲）
     * @return 0成功，<0失败
     */
    int init(uint32_t width, uint32_t height, uint32_t pool_size = 3);
    
    /**
     * @brief 释放资源
     */
    void deinit();
    
    /**
     * @brief 获取一个空闲的YUV Buffer用于编码
     * @return DMA Buffer指针，失败返回nullptr
     */
    DmaBuffer* acquireYuvBuffer();
    
    /**
     * @brief 归还YUV Buffer到池
     * @param buf 要归还的Buffer
     */
    void releaseYuvBuffer(DmaBuffer* buf);
    
    /**
     * @brief 使用RGA硬件将BGR数据转换为YUV420P
     * @param bgr_data BGR图像数据（输入）
     * @param bgr_stride BGR图像行步长
     * @param dst_buf 目标YUV Buffer（输出）
     * @return 0成功，<0失败
     * 
     * 优化说明：
     * - 当RGA可用时，使用硬件加速转换（约5ms）
     * - fallback到软件转换时，使用NEON优化（约15ms）
     */
    int bgrToYuv420(const uint8_t* bgr_data, uint32_t bgr_stride, DmaBuffer* dst_buf);
    
    /**
     * @brief 使用RGA硬件将YUV数据转换为BGR (用于解码后显示/处理)
     * @param yuv_data YUV420P 数据指针 (Y, U, V 平面)
     * @param yuv_stride YUV stride (通常等于宽度或对齐后宽度)
     * @param bgr_out BGR输出缓冲区
     * @param bgr_stride BGR行步长
     * @param format MPP像素格式 (默认 MPP_FMT_YUV420SP)
     * @return 0成功，<0失败
     * 
     * 用于替代 FFmpeg sws_scale 的软件转换
     */
    int yuvToBgr(const uint8_t* yuv_data, int dma_fd, uint32_t width, uint32_t height,
                  uint32_t h_stride, uint32_t v_stride,
                  uint8_t* bgr_out, uint32_t bgr_stride, int format = 0);
    
    /**
     * @brief 直接将BGR数据拷贝到DMA Buffer并转换
     * 零拷贝优化路径：BGR → RGA硬件转换 → YUV DMA-BUF → MPP编码
     * @param bgr_data BGR图像数据
     * @param width 图像宽度
     * @param height 图像高度
     * @param dst_buf 目标Buffer
     * @return 0成功
     */
    int bgrToYuvZeroCopy(const uint8_t* bgr_data, uint32_t width, uint32_t height, DmaBuffer* dst_buf);
    
    /**
     * @brief 获取统计信息（用于性能分析）
     */
    struct Stats {
        uint64_t rga_convert_count;      // RGA转换次数
        uint64_t rga_convert_time_us;    // RGA转换总耗时(微秒)
        uint64_t sw_convert_count;       // 软件转换次数
        uint64_t sw_convert_time_us;     // 软件转换总耗时
        uint64_t buffer_alloc_count;     // Buffer分配次数
        double avg_rga_time_ms() const { 
            return rga_convert_count > 0 ? (rga_convert_time_us / 1000.0 / rga_convert_count) : 0; 
        }
        double avg_sw_time_ms() const { 
            return sw_convert_count > 0 ? (sw_convert_time_us / 1000.0 / sw_convert_count) : 0; 
        }
    };
    
    const Stats& getStats() const { return stats_; }
    void resetStats() { stats_ = Stats{}; }
    
    /**
     * @brief 检查RGA是否可用
     */
    bool isRgaAvailable() const { return rga_available_; }
    
    /**
     * @brief 获取单例实例
     */
    static RkHwAccelerator& getInstance();
    
private:
    RkHwAccelerator();
    ~RkHwAccelerator();
    
    // 禁止拷贝
    RkHwAccelerator(const RkHwAccelerator&) = delete;
    RkHwAccelerator& operator=(const RkHwAccelerator&) = delete;
    
    /**
     * @brief 分配DMA Buffer
     */
    int allocateDmaBuffer(DmaBuffer& buf, size_t size);
    
    /**
     * @brief 释放DMA Buffer
     */
    void freeDmaBuffer(DmaBuffer& buf);
    
    /**
     * @brief 初始化RGA
     */
    int initRga();
    
    /**
     * @brief 软件fallback的BGR→YUV转换（使用NEON优化）
     */
    int bgrToYuvSoftware(const uint8_t* bgr_data, uint32_t width, uint32_t height,
                         uint32_t bgr_stride, uint8_t* yuv_data);
    
private:
    bool initialized_;
    bool rga_available_;
    
    uint32_t width_;
    uint32_t height_;
    uint32_t hor_stride_;   // 16字节对齐的宽度
    uint32_t ver_stride_;   // 16字节对齐的高度
    
    // YUV Buffer池（用于编码输入）
    std::vector<DmaBuffer> yuv_buffer_pool_;
    std::vector<bool> yuv_buffer_used_;
    std::mutex pool_mutex_;
    
    // BGR输入Buffer（用于RGA处理）
    DmaBuffer bgr_input_buf_;
    
    // MPP Buffer Group（用于DRM类型分配）
    MppBufferGroup buffer_group_;
    
    // RGA及共享Buffer互斥锁
    std::mutex rga_mutex_;

    // 统计信息
    Stats stats_;
};

/**
 * @brief 便捷的RAII Buffer获取器
 */
class ScopedYuvBuffer {
public:
    explicit ScopedYuvBuffer(RkHwAccelerator& accel) 
        : accel_(accel), buf_(accel.acquireYuvBuffer()) {}
    
    ~ScopedYuvBuffer() {
        if (buf_) {
            accel_.releaseYuvBuffer(buf_);
        }
    }
    
    DmaBuffer* get() { return buf_; }
    DmaBuffer* operator->() { return buf_; }
    explicit operator bool() const { return buf_ != nullptr; }
    
    // 释放所有权（用于将Buffer传递给编码器）
    DmaBuffer* release() {
        DmaBuffer* tmp = buf_;
        buf_ = nullptr;
        return tmp;
    }
    
private:
    RkHwAccelerator& accel_;
    DmaBuffer* buf_;
};

// ============ C 接口 ============
#ifdef __cplusplus
extern "C" {
#endif

int rk_hw_accel_init(uint32_t width, uint32_t height);
int rk_hw_accel_bgr_to_yuv(const uint8_t* bgr_data, uint32_t width, uint32_t height,
                            uint32_t stride, void** yuv_buf_ptr, int* dma_fd);
int rk_hw_accel_yuv_to_bgr(const uint8_t* yuv_data, int dma_fd, uint32_t width, uint32_t height,
                            uint32_t h_stride, uint32_t v_stride,
                            uint8_t* bgr_out, uint32_t bgr_stride, int format);
void rk_hw_accel_deinit();

#ifdef __cplusplus
}
#endif

#endif // _RK_HW_ACCEL_H_
