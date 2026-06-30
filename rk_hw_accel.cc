/**
 * @file rk_hw_accel.cc
 * @brief RK3568 硬件加速模块实现
 * 
 * 核心优化实现：
 * 1. DMA-BUF 零拷贝 - 使用MPP DRM Buffer分配，获取fd传递给RGA/编码器
 * 2. RGA 硬件加速 - BGR→YUV420P 颜色空间转换
 * 3. Buffer池管理 - 预分配Buffer避免运行时分配开销
 */

#include "rk_hw_accel.h"
#include <chrono>
#include <cstring>
#include <mutex>
#include <iostream>

#include <RgaApi.h>
#include <im2d.h>
#include <rga.h>

// 16字节对齐宏
#ifndef MPP_ALIGN
#define MPP_ALIGN(x, a)  (((x) + (a) - 1) & ~((a) - 1))
#endif

//=============================================================================
// RkHwAccelerator 实现
//=============================================================================

RkHwAccelerator& RkHwAccelerator::getInstance() {
    static RkHwAccelerator instance;
    return instance;
}

RkHwAccelerator::RkHwAccelerator() 
    : initialized_(false)
    , rga_available_(false)
    , width_(0)
    , height_(0)
    , hor_stride_(0)
    , ver_stride_(0)
    , buffer_group_(nullptr)
    , stats_{} {
}

RkHwAccelerator::~RkHwAccelerator() {
    deinit();
}

int RkHwAccelerator::init(uint32_t width, uint32_t height, uint32_t pool_size) {
    if (initialized_) {
        std::cerr << "[RkHwAccel] Already initialized" << std::endl;
        return -1;
    }
    
    width_ = width;
    height_ = height;
    hor_stride_ = MPP_ALIGN(width, 16);   // MPP要求16字节对齐
    ver_stride_ = MPP_ALIGN(height, 16);
    
    std::cout << "[RkHwAccel] Initializing: " << width << "x" << height 
              << " (stride: " << hor_stride_ << "x" << ver_stride_ << ")" << std::endl;
    
    // 1. 创建MPP Buffer Group (使用DRM类型以支持DMA-BUF)
    MPP_RET ret = mpp_buffer_group_get_internal(&buffer_group_, MPP_BUFFER_TYPE_DRM);
    if (ret != MPP_OK) {
        std::cerr << "[RkHwAccel] Failed to create DRM buffer group, ret=" << ret << std::endl;
        // Fallback到普通类型
        ret = mpp_buffer_group_get_internal(&buffer_group_, MPP_BUFFER_TYPE_ION);
        if (ret != MPP_OK) {
            std::cerr << "[RkHwAccel] Failed to create ION buffer group, ret=" << ret << std::endl;
            return -2;
        }
        std::cout << "[RkHwAccel] Using ION buffer (fallback)" << std::endl;
    } else {
        std::cout << "[RkHwAccel] Using DRM buffer (DMA-BUF enabled)" << std::endl;
    }
    
    // 2. 计算YUV420P buffer大小 (Y: w*h + U: w*h/4 + V: w*h/4 = w*h*3/2)
    size_t yuv_size = hor_stride_ * ver_stride_ * 3 / 2;
    
    // 3. 预分配YUV Buffer池
    yuv_buffer_pool_.resize(pool_size);
    yuv_buffer_used_.resize(pool_size, false);
    
    for (uint32_t i = 0; i < pool_size; i++) {
        int alloc_ret = allocateDmaBuffer(yuv_buffer_pool_[i], yuv_size);
        if (alloc_ret < 0) {
            std::cerr << "[RkHwAccel] Failed to allocate YUV buffer " << i << std::endl;
            deinit();
            return -3;
        }
        stats_.buffer_alloc_count++;
        std::cout << "[RkHwAccel] YUV Buffer " << i << " allocated: fd=" 
                  << yuv_buffer_pool_[i].fd << ", size=" << yuv_size << std::endl;
    }
    
    // 4. 分配BGR输入Buffer (用于RGA硬件转换)
    size_t bgr_size = hor_stride_ * ver_stride_ * 3;  // BGR888
    int bgr_ret = allocateDmaBuffer(bgr_input_buf_, bgr_size);
    if (bgr_ret < 0) {
        std::cerr << "[RkHwAccel] Failed to allocate BGR input buffer" << std::endl;
        // BGR buffer分配失败不是致命错误，软件路径仍可用
    } else {
        stats_.buffer_alloc_count++;
        std::cout << "[RkHwAccel] BGR Buffer allocated: fd=" << bgr_input_buf_.fd << std::endl;
    }
    
    // 5. 初始化RGA
    int rga_ret = initRga();
    if (rga_ret == 0) {
        rga_available_ = true;
        std::cout << "[RkHwAccel] RGA hardware acceleration enabled" << std::endl;
    } else {
        rga_available_ = false;
        std::cout << "[RkHwAccel] RGA not available, using software fallback" << std::endl;
    }
    
    initialized_ = true;
    std::cout << "[RkHwAccel] Initialization complete" << std::endl;
    
    return 0;
}

void RkHwAccelerator::deinit() {
    if (!initialized_) {
        return;
    }
    
    std::cout << "[RkHwAccel] Deinitializing..." << std::endl;
    
    // 释放YUV Buffer池
    for (auto& buf : yuv_buffer_pool_) {
        freeDmaBuffer(buf);
    }
    yuv_buffer_pool_.clear();
    yuv_buffer_used_.clear();
    
    // 释放BGR Buffer
    freeDmaBuffer(bgr_input_buf_);
    
    // 释放Buffer Group
    if (buffer_group_) {
        mpp_buffer_group_put(buffer_group_);
        buffer_group_ = nullptr;
    }
    
    initialized_ = false;
    
    // 打印统计信息
    std::cout << "[RkHwAccel] Stats: RGA converts=" << stats_.rga_convert_count 
              << " (avg " << stats_.avg_rga_time_ms() << "ms)" << std::endl;
}

int RkHwAccelerator::allocateDmaBuffer(DmaBuffer& buf, size_t size) {
    if (!buffer_group_) {
        return -1;
    }
    
    // 使用MPP分配DRM/ION Buffer
    MPP_RET ret = mpp_buffer_get(buffer_group_, &buf.mpp_buf, size);
    if (ret != MPP_OK || !buf.mpp_buf) {
        std::cerr << "[RkHwAccel] mpp_buffer_get failed, ret=" << ret << std::endl;
        return -2;
    }
    
    // 获取虚拟地址（用于CPU写入）
    buf.virt_addr = mpp_buffer_get_ptr(buf.mpp_buf);
    if (!buf.virt_addr) {
        mpp_buffer_put(buf.mpp_buf);
        buf.mpp_buf = nullptr;
        return -3;
    }
    
    // 获取DMA-BUF fd（用于硬件模块间共享）
    buf.fd = mpp_buffer_get_fd(buf.mpp_buf);
    buf.size = size;
    buf.is_external = false;
    
    return 0;
}

void RkHwAccelerator::freeDmaBuffer(DmaBuffer& buf) {
    if (buf.mpp_buf && !buf.is_external) {
        mpp_buffer_put(buf.mpp_buf);
    }
    buf.fd = -1;
    buf.virt_addr = nullptr;
    buf.size = 0;
    buf.mpp_buf = nullptr;
}

int RkHwAccelerator::initRga() {
    // RGA初始化
    
    int ret = c_RkRgaInit();
    if (ret < 0) {
        std::cerr << "[RkHwAccel] c_RkRgaInit failed: " << ret << ". Trying implicit mode..." << std::endl;
    } else {
         std::cout << "[RkHwAccel] c_RkRgaInit success!" << std::endl;
         return 0;
    }
    
    // 尝试查询RGA信息 (新版 librga 可能不需要 init)
    IM_STATUS status = imcheck({}, {}, {}, {});
    if (status == IM_STATUS_NOERROR || status == IM_STATUS_SUCCESS) {
        std::cout << "[RkHwAccel] imcheck passed, RGA available." << std::endl;
        return 0;
    }
    
    std::cerr << "[RkHwAccel] RGA init failed, status=" << status << std::endl;
    return -1;
}

DmaBuffer* RkHwAccelerator::acquireYuvBuffer() {
    std::lock_guard<std::mutex> lock(pool_mutex_);
    
    for (size_t i = 0; i < yuv_buffer_pool_.size(); i++) {
        if (!yuv_buffer_used_[i]) {
            yuv_buffer_used_[i] = true;
            return &yuv_buffer_pool_[i];
        }
    }
    
    std::cerr << "[RkHwAccel] No free YUV buffer available" << std::endl;
    return nullptr;
}

void RkHwAccelerator::releaseYuvBuffer(DmaBuffer* buf) {
    std::lock_guard<std::mutex> lock(pool_mutex_);
    
    for (size_t i = 0; i < yuv_buffer_pool_.size(); i++) {
        if (&yuv_buffer_pool_[i] == buf) {
            yuv_buffer_used_[i] = false;
            return;
        }
    }
    
    std::cerr << "[RkHwAccel] Unknown buffer returned to pool" << std::endl;
}

int RkHwAccelerator::bgrToYuv420(const uint8_t* bgr_data, uint32_t bgr_stride, DmaBuffer* dst_buf) {
    if (!bgr_data || !dst_buf || !dst_buf->isValid()) {
        return -1;
    }
    
    // 加锁保护共享 buffer bgr_input_buf_
    std::lock_guard<std::mutex> lock(rga_mutex_);

    auto start = std::chrono::high_resolution_clock::now();
    int ret = -1;
    
    if (rga_available_ && bgr_input_buf_.isValid()) {
        // ========== RGA 硬件加速路径 ==========
        
        // 1. 拷贝BGR数据到DMA Buffer（必要的一次拷贝）
        memcpy(bgr_input_buf_.virt_addr, bgr_data, height_ * bgr_stride);
        
        // 2. 配置RGA源图像
        rga_buffer_t src = wrapbuffer_fd(bgr_input_buf_.fd, width_, height_, 
                                         RK_FORMAT_BGR_888, hor_stride_, ver_stride_);
        
        // 3. 配置RGA目标图像
        rga_buffer_t dst = wrapbuffer_fd(dst_buf->fd, width_, height_,
                                         RK_FORMAT_YCbCr_420_P, hor_stride_, ver_stride_);
        
        // 4. 执行RGA颜色空间转换
        IM_STATUS status = imcvtcolor(src, dst, RK_FORMAT_BGR_888, RK_FORMAT_YCbCr_420_P);
        
        if (status == IM_STATUS_SUCCESS) {
            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
            stats_.rga_convert_count++;
            stats_.rga_convert_time_us += duration.count();
            return 0;
        } else {
            std::cerr << "[RkHwAccel] RGA convert failed, status=" << status << std::endl;
        }
    }

    return ret;
}

int RkHwAccelerator::bgrToYuvZeroCopy(const uint8_t* bgr_data, uint32_t width, 
                                       uint32_t height, DmaBuffer* dst_buf) {
    // 零拷贝优化路径
    // 对于BGR→YUV转换，至少需要一次数据传输（BGR到DMA Buffer）
    // 但YUV输出直接在DMA Buffer中，可以零拷贝传给编码器
    return bgrToYuv420(bgr_data, width * 3, dst_buf);
}

// 引入 MPP Frame 定义以使用 MppFrameFormat
#include "MPP/mpp/include/mpp_frame.h"

int RkHwAccelerator::yuvToBgr(const uint8_t* yuv_data, int dma_fd, uint32_t width, uint32_t height, 
                               uint32_t h_stride, uint32_t v_stride,
                               uint8_t* bgr_out, uint32_t bgr_stride, int format) {
    if (!yuv_data || !bgr_out) {
        return -1;
    }
    
    // 加锁保护共享 buffer bgr_input_buf_
    std::lock_guard<std::mutex> lock(rga_mutex_);

    // 确定格式 (屏蔽 flags)
    int fmt = format & MPP_FRAME_FMT_MASK;
    
    // DEBUG: 打印原始格式以检查 Tile/FBC 标志
    static int last_raw_fmt = -1;
    if (format != last_raw_fmt) {
        last_raw_fmt = format;
        std::cout << "[RkHwAccel] Raw Format: 0x" << std::hex << format << std::dec 
                  << " (Base: " << fmt << ")" << std::endl;
    }
    
    auto start = std::chrono::high_resolution_clock::now();
    
    if (rga_available_) {
        // 确定 RGA 格式
        RgaSURF_FORMAT rga_fmt = RK_FORMAT_YCbCr_420_SP; // 默认 NV12
        if (fmt == MPP_FMT_YUV420P) {
            rga_fmt = RK_FORMAT_YCbCr_420_P;
        } else if (fmt == MPP_FMT_YUV422SP) {
            rga_fmt = RK_FORMAT_YCbCr_422_SP;
        }

        // ========== RGA 硬件加速 YUV→BGR (Zero-Copy 优先) ==========
        rga_buffer_t src;
        bool use_zero_copy = (dma_fd >= 0);
        DmaBuffer* temp_yuv_buf = nullptr;

        if (use_zero_copy) {
            // 方案A: 零拷贝 - 直接使用解码器输出的 DMA-BUF
            src = wrapbuffer_fd(dma_fd, width, height, rga_fmt, h_stride, v_stride);
        } else {
            // 方案B: 拷贝模式 (Fallback)
            // 1. 分配临时YUV DMA Buffer
            temp_yuv_buf = acquireYuvBuffer();
            if (!temp_yuv_buf) {
                std::cerr << "[RkHwAccel] Failed to acquire YUV buffer" << std::endl;
                return -1;
            }
            
            // 2. 拷贝YUV数据
            size_t yuv_size;
            // Force NV12 size calculation
            yuv_size = h_stride * v_stride * 3 / 2;
            
            if (yuv_size > temp_yuv_buf->size) {
                 std::cerr << "[RkHwAccel] Buffer too small: need " << yuv_size << ", has " << temp_yuv_buf->size << std::endl;
                 releaseYuvBuffer(temp_yuv_buf);
                 return -1;
            }
            memcpy(temp_yuv_buf->virt_addr, yuv_data, yuv_size);
            
            // 3. 配置RGA源
            src = wrapbuffer_fd(temp_yuv_buf->fd, width, height, rga_fmt, h_stride, v_stride);
        }
        
        // 4. 配置RGA目标图像 (BGR)
        if (!bgr_input_buf_.isValid()) {
            if (temp_yuv_buf) releaseYuvBuffer(temp_yuv_buf);
            return -1;
        }
        
        rga_buffer_t dst = wrapbuffer_fd(bgr_input_buf_.fd, width, height,
                                         RK_FORMAT_BGR_888, width, height); 
        
        // 5. 执行RGA颜色空间转换
        IM_STATUS status = imcvtcolor(src, dst, rga_fmt, RK_FORMAT_BGR_888);
        
        if (temp_yuv_buf) {
            releaseYuvBuffer(temp_yuv_buf);
        }
        
        if (status == IM_STATUS_SUCCESS) {
            // 拷贝结果到输出buffer
            memcpy(bgr_out, bgr_input_buf_.virt_addr, height * bgr_stride);
            
            auto end = std::chrono::high_resolution_clock::now();
            auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
            stats_.rga_convert_count++;
            stats_.rga_convert_time_us += duration.count();
            return 0;
        } else {
            std::cerr << "[RkHwAccel] RGA YUV->BGR failed, status=" << status << std::endl;
        }
    }
    
    return -1;
}

//=============================================================================
// 与现有编码流程的集成接口
//=============================================================================

/**
 * @brief 将DMA Buffer与MPP Frame关联（零拷贝编码入口）
 * 
 * 使用方式:
 * 1. acquireYuvBuffer() 获取DMA Buffer
 * 2. bgrToYuv420() 转换数据到Buffer
 * 3. 调用此函数将Buffer绑定到MppFrame
 * 4. 将Frame送入编码器（无需额外拷贝）
 */
extern "C" int rk_hw_accel_bind_frame(MppFrame frame, DmaBuffer* dma_buf) {
    if (!frame || !dma_buf || !dma_buf->mpp_buf) {
        return -1;
    }
    
    // 直接设置Frame的Buffer为DMA Buffer（零拷贝关键）
    mpp_frame_set_buffer(frame, dma_buf->mpp_buf);
    
    return 0;
}

/**
 * @brief 便捷接口：一键初始化硬件加速器
 */
extern "C" int rk_hw_accel_init(uint32_t width, uint32_t height) {
    return RkHwAccelerator::getInstance().init(width, height);
}

/**
 * @brief 便捷接口：执行BGR→YUV转换
 */
extern "C" int rk_hw_accel_convert(const uint8_t* bgr_data, uint32_t stride,
                                    void** yuv_buf_ptr, int* dma_fd) {
    auto& accel = RkHwAccelerator::getInstance();
    
    DmaBuffer* buf = accel.acquireYuvBuffer();
    if (!buf) {
        return -1;
    }
    
    int ret = accel.bgrToYuv420(bgr_data, stride, buf);
    if (ret < 0) {
        accel.releaseYuvBuffer(buf);
        return ret;
    }
    
    if (yuv_buf_ptr) *yuv_buf_ptr = buf->virt_addr;
    if (dma_fd) *dma_fd = buf->fd;
    
    // 注意：调用者需要在使用完后调用 rk_hw_accel_release()
    return 0;
}

extern "C" void rk_hw_accel_deinit() {
    RkHwAccelerator::getInstance().deinit();
}

/**
 * @brief C接口: YUV420P → BGR 转换 (用于解码后替代sws_scale)
 */
extern "C" int rk_hw_accel_yuv_to_bgr(const uint8_t* yuv_data, int dma_fd, uint32_t width, uint32_t height,
                                       uint32_t h_stride, uint32_t v_stride,
                                       uint8_t* bgr_out, uint32_t bgr_stride, int format) {
    auto& accel = RkHwAccelerator::getInstance();
    return accel.yuvToBgr(yuv_data, dma_fd, width, height, h_stride, v_stride, bgr_out, bgr_stride, format);
}
