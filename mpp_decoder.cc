/**
 * @file mpp_decoder.cc
 * @brief MPP硬件解码器实现
 */

#include "mpp_decoder.h"
#include <cstring>
#include <chrono>
#include <iostream>
#include <unistd.h>
#include <sys/mman.h>

// 补充定义
#ifndef MPP_DEC_SET_ENABLE_MV_EXPORT
#define MPP_DEC_SET_ENABLE_MV_EXPORT (MpiCmd)0x0000000A 
#endif

// ============================================================================
// MppDecoder 实现
// ============================================================================

MppDecoder::MppDecoder()
    : initialized_(false)
    , ctx_(nullptr)
    , mpi_(nullptr)
    , frame_grp_(nullptr)
    , width_(0)
    , height_(0)
    , hor_stride_(0)
    , ver_stride_(0)
    , format_(MPP_FMT_YUV420SP)  // NV12
    , decode_count_(0)
    , decode_time_us_(0)
{
}

MppDecoder::~MppDecoder() {
    deinit();
}

int MppDecoder::init(MppCodingType coding_type, uint32_t width, uint32_t height) {
    if (initialized_) {
        return 0;
    }
    
    MPP_RET ret = MPP_OK;
    
    // 1. 创建MPP上下文
    ret = mpp_create(&ctx_, &mpi_);
    if (ret != MPP_OK) {
        std::cerr << "[MppDecoder] mpp_create failed: " << ret << std::endl;
        return -1;
    }
    
    // 2. 设置为分帧输入模式
    // 启用 Split Mode，防止因输入数据分包导致的解码器超时/花屏
    MppParam param = nullptr;
    RK_U32 need_split = 1; // Enable split mode
    ret = mpi_->control(ctx_, MPP_DEC_SET_PARSER_SPLIT_MODE, &need_split);
    if (ret != MPP_OK) {
        std::cerr << "[MppDecoder] set split mode failed" << std::endl;
    }
    
    // 3. 启用快速模式 (低延迟)
    // 禁用 Immediate Out 以提高稳定性，防止B帧或复杂流导致VPU挂死
    RK_U32 fast_mode = 0;
    ret = mpi_->control(ctx_, MPP_DEC_SET_IMMEDIATE_OUT, &fast_mode);
    
    // 4. 初始化解码器
    ret = mpp_init(ctx_, MPP_CTX_DEC, coding_type);
    if (ret != MPP_OK) {
        std::cerr << "[MppDecoder] mpp_init failed: " << ret << std::endl;
        mpp_destroy(ctx_);
        ctx_ = nullptr;
        return -2;
    }
    
    // 5. 创建帧Buffer组 (DMA-BUF类型)
    ret = mpp_buffer_group_get_internal(&frame_grp_, MPP_BUFFER_TYPE_DRM);
    if (ret != MPP_OK) {
        std::cerr << "[MppDecoder] get buffer group failed" << std::endl;
        // 非致命错误，继续
    }

    // 6. 启用运动向量导出
    RK_U32 mv_enable = 1;
    ret = mpi_->control(ctx_, MPP_DEC_SET_ENABLE_MV_EXPORT, &mv_enable);
    if (ret != MPP_OK) {
         std::cerr << "[MppDecoder] Warning: Failed to enable MV export: " << ret << std::endl;
    } else {
         std::cout << "[MppDecoder] MV Export Enabled." << std::endl;
    }
    
    width_ = width;
    height_ = height;
    initialized_ = true;
    
    std::cout << "[MppDecoder] Initialized, coding=" << coding_type << std::endl;
    return 0;
}

void MppDecoder::deinit() {
    if (!initialized_) return;
    
    if (frame_grp_) {
        mpp_buffer_group_put(frame_grp_);
        frame_grp_ = nullptr;
    }
    
    if (ctx_) {
        mpp_destroy(ctx_);
        ctx_ = nullptr;
        mpi_ = nullptr;
    }
    
    initialized_ = false;
    std::cout << "[MppDecoder] Deinitialized, decoded " << decode_count_ << " frames" << std::endl;
}

int MppDecoder::sendPacket(const uint8_t* data, size_t size, int64_t pts, uint32_t flags) {
    if (!initialized_ || !data || size == 0) {
        return -1;
    }
    // 1. 初始化一个空的数据包结构，并将视频压缩数据 (data) 及其大小赋给它
    MppPacket packet = nullptr;
    MPP_RET ret = mpp_packet_init(&packet, (void*)data, size);
    if (ret != MPP_OK) {
        return -2;
    }
    // 2. 贴上时间戳 (Presentation Time Stamp)，这样解码器解出来的画面才能排好时间线
    mpp_packet_set_pts(packet, pts);
    // 3. 设置数据起始读取指针
    mpp_packet_set_pos(packet, (void*)data);   
    // 4. 重申并锁定包的数据长度
    mpp_packet_set_length(packet, size);
    
    if (flags & MPP_DEC_FLAG_EOS) {
        mpp_packet_set_eos(packet);
    }
    if (flags & MPP_DEC_FLAG_EXTRA_DATA) {
        mpp_packet_set_extra_data(packet);
    }
    
    // 发送到解码器
    ret = mpi_->decode_put_packet(ctx_, packet);
    mpp_packet_deinit(&packet);
    
    if (ret != MPP_OK) {
        // MPP_ERR_BUFFER_FULL 表示需要先取出帧
        if (ret == MPP_ERR_BUFFER_FULL) {
            return 1;  // buffer满，需要先取帧
        }
        std::cerr << "[MppDecoder] decode_put_packet failed: " << ret << std::endl;
        return -3;
    }
    
    return 0;
}

int MppDecoder::receiveFrame(DecodedFrame& frame, int timeout_ms) {
    if (!initialized_) {
        return -1;
    }
    
    auto start = std::chrono::high_resolution_clock::now();
    
    MppFrame mpp_frame = nullptr;
    //底层动作： 硬件从它所关联的 DRM 内存区域中，找到一块可用的大小的物理内存（MppBuffer），把解出的 YUV 像素全写了进去。
    //底层动作： 把这块 MppBuffer 和它的属性信息，打包进一个叫做 MppFrame 的对象里，然后放入输出队列。
    //从队列里拿到这个打包好的MPPFrame
    MPP_RET ret = mpi_->decode_get_frame(ctx_, &mpp_frame);
    
    if (ret != MPP_OK) {
        if (ret != MPP_ERR_TIMEOUT) {
            // 只有非超时错误才打印
            std::cerr << "[MppDecoder] decode_get_frame failed: " << ret << std::endl;
        }
        return 1;  // 需要更多数据
    }
    if (!mpp_frame) {
        return 1;
    }
    
    // 检查是否是信息变更帧
    if (mpp_frame_get_info_change(mpp_frame)) {
        width_ = mpp_frame_get_width(mpp_frame);
        height_ = mpp_frame_get_height(mpp_frame);
        hor_stride_ = mpp_frame_get_hor_stride(mpp_frame);
        ver_stride_ = mpp_frame_get_ver_stride(mpp_frame);
        format_ = mpp_frame_get_fmt(mpp_frame);
        
        std::cout << "[MppDecoder] Info changed: " << width_ << "x" << height_
                  << " stride:" << hor_stride_ << "x" << ver_stride_ << std::endl;
        
        // 确认信息变更
        mpi_->control(ctx_, MPP_DEC_SET_INFO_CHANGE_READY, nullptr);
        mpp_frame_deinit(&mpp_frame);
        return 1;
    }
    
    // 检查是否有错误
    if (mpp_frame_get_errinfo(mpp_frame) || mpp_frame_get_discard(mpp_frame)) {
        mpp_frame_deinit(&mpp_frame);
        return 1;
    }
    
    // 获取帧Buffer
    MppBuffer buffer = mpp_frame_get_buffer(mpp_frame);
    if (!buffer) {
        mpp_frame_deinit(&mpp_frame);
        return -2;
    }
    
    // 填充输出结构
    frame.mpp_frame = mpp_frame;
    frame.dma_fd = mpp_buffer_get_fd(buffer);
    frame.virt_addr = mpp_buffer_get_ptr(buffer);
    frame.width = mpp_frame_get_width(mpp_frame);
    frame.height = mpp_frame_get_height(mpp_frame);
    frame.hor_stride = mpp_frame_get_hor_stride(mpp_frame);
    frame.ver_stride = mpp_frame_get_ver_stride(mpp_frame);
    frame.fmt = mpp_frame_get_fmt(mpp_frame);
    frame.pts = mpp_frame_get_pts(mpp_frame);
    
    // ---- 提取运动向量 (MV) 数据 ----
    // Rockchip MPP 将 MV 数据作为 Side Data 附加在 frame 上不可见部分
    // 但更常见的方式是解码器会通过 mpp_frame_get_next 获取到伴随的 metadata
    // 这里我们使用通用的 Rockchip 扩展方式：检查 mpp_frame 是否关联了 MV buffer
    // 注意：实际 API 可能需要根据具体 MPP 版本调整，这里假设帧本身包含了 MV 信息
    
    // 尝试获取 MV 缓冲区
    // 在旧版 MPP 中，MV 数据可能通过 mpp_frame_get_errinfo 旁路传输，或者作为 info change
    // 但在启用了 MPP_DEC_SET_ENABLE_MV_EXPORT 后，部分实现会直接附带
    // 下面是一个通用的提取逻辑 (需要根据实际情况调试)
    
    // 暂且置空，等待调试确认 MV 存储位置。
    // 通常 MV 数据存储在 mpi->control(MPP_DEC_GET_VPUMEM_USED_COUNT) 相关的内部 buffer 中
    // 或者需要使用 mpp_frame_get_side_data (如果有此 API)
    
    // [Hack] 某些版本 MPP 会将 MV 数据的指针放到 meta 中
    // 这是一个占位，实际需要验证 MppFrame 结构体
    frame.mv_data = nullptr;
    frame.mv_size = 0;
    
    // 尝试: 如果是 RK3568，MV 数据可能存储在 mpp_frame 的 meta 数据中
    // 我们先假设在 receiveFrame 时，解码器已经将 MV 数据关联到了某个地方
    // 这里暂时不做复杂的提取，等到 MotionSmoother 实现时再细化
    
    // 更新统计信息
    auto end = std::chrono::high_resolution_clock::now();
    auto duration = std::chrono::duration_cast<std::chrono::microseconds>(end - start);
    decode_count_++;
    decode_time_us_ += duration.count();
    
    return 0;
}

void MppDecoder::releaseFrame(DecodedFrame& frame) {
    if (frame.mpp_frame) {
        mpp_frame_deinit(&frame.mpp_frame);
        frame.mpp_frame = nullptr;
        frame.dma_fd = -1;
        frame.virt_addr = nullptr;
    }
}

// ============================================================================
// C 接口实现
// ============================================================================

extern "C" {

void* mpp_decoder_create() {
    return new MppDecoder();
}

int mpp_decoder_init(void* decoder, int coding_type) {
    if (!decoder) return -1;
    return static_cast<MppDecoder*>(decoder)->init((MppCodingType)coding_type);
}

int mpp_decoder_send_packet(void* decoder, const uint8_t* data, size_t size, int64_t pts, uint32_t flags) {
    if (!decoder) return -1;
    return static_cast<MppDecoder*>(decoder)->sendPacket(data, size, pts, flags);
}

int mpp_decoder_receive_frame(void* decoder, int* dma_fd, void** virt_addr,
                               uint32_t* width, uint32_t* height, int* fmt) {
    if (!decoder) return -1;
    
    DecodedFrame frame;
    int ret = static_cast<MppDecoder*>(decoder)->receiveFrame(frame);
    if (ret == 0) {
        if (dma_fd) *dma_fd = frame.dma_fd;
        if (virt_addr) *virt_addr = frame.virt_addr;
        if (width) *width = frame.width;
        if (height) *height = frame.height;
        if (fmt) *fmt = (int)frame.fmt;
    }
    return ret;
}

void mpp_decoder_release_frame(void* decoder) {
    // 需要保存frame状态才能正确释放
    // 简化实现：依赖析构
}

void mpp_decoder_destroy(void* decoder) {
    if (decoder) {
        delete static_cast<MppDecoder*>(decoder);
    }
}

}  // extern "C"
