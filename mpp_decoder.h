/**
 * @file mpp_decoder.h
 * @brief MPP硬件解码器封装 - 替代FFmpeg软解码
 * 
 * 优势:
 * 1. 使用RK3568 VPU硬件解码，CPU占用↓50%
 * 2. 输出DMA-BUF可直接传递给RGA/编码器，零拷贝
 */

#ifndef _MPP_DECODER_H_
#define _MPP_DECODER_H_

#include <stdint.h>
#include <functional>
#include <thread>
#include <atomic>
#include <queue>
#include <mutex>
#include <condition_variable>

// [DEBUG_SYNC_CHECK] If you see this on Linux, sync is working.

// MPP 头文件
#include "MPP/mpp/include/rk_mpi.h"
#include "MPP/mpp/include/mpp_buffer.h"
#include "MPP/mpp/include/mpp_frame.h"
#include "MPP/mpp/include/mpp_packet.h"

#define MPP_DEC_FLAG_EOS        (1 << 0)
#define MPP_DEC_FLAG_EXTRA_DATA (1 << 1)

/**
 * @brief 解码帧结构 (零拷贝)
 */
struct DecodedFrame {
    int dma_fd;           // DMA-BUF 文件描述符 (零拷贝关键)
    void* virt_addr;      // 虚拟地址 (CPU访问时使用)
    uint32_t width;
    uint32_t height;
    uint32_t hor_stride;  // 水平stride (可能有对齐)
    uint32_t ver_stride;  // 垂直stride
    MppFrameFormat fmt;   // 像素格式
    MppFrame mpp_frame;   // MPP帧句柄 (用于释放)
    int64_t pts;          // 时间戳
    
    // 运动向量数据 (Side Data) - 确保此字段存在
    void* mv_data;        // 运动向量缓冲区指针
    size_t mv_size;       // 运动向量数据大小

    DecodedFrame() : dma_fd(-1), virt_addr(nullptr), mpp_frame(nullptr), mv_data(nullptr), mv_size(0) {}

    bool isValid() const { return dma_fd >= 0 && mpp_frame != nullptr; }
};

/**
 * @brief MPP硬件解码器
 */
class MppDecoder {
public:
    MppDecoder();
    ~MppDecoder();
    
    /**
     * @brief 初始化解码器
     * @param coding_type 编码类型 (MPP_VIDEO_CodingAVC = H.264)
     * @param width 期望宽度 (0=自动检测)
     * @param height 期望高度 (0=自动检测)
     * @return 0成功
     */
    int init(MppCodingType coding_type, uint32_t width = 0, uint32_t height = 0);
    
    /**
     * @brief 释放资源
     */
    void deinit();
    
    /**
     * @brief 发送H.264 NALU数据到解码器
     * @param data H.264数据
     * @param size 数据大小
     * @param pts 时间戳 (可选)
     * @return 0成功
     */
    int sendPacket(const uint8_t* data, size_t size, int64_t pts = 0, uint32_t flags = 0);
    
    /**
     * @brief 接收解码后的帧
     * @param frame 输出帧 (零拷贝，DMA-BUF)
     * @param timeout_ms 超时毫秒 (0=非阻塞)
     * @return 0=成功获取帧, 1=需要更多数据, <0=错误
     */
    int receiveFrame(DecodedFrame& frame, int timeout_ms = 0);
    
    /**
     * @brief 释放帧资源 (使用完毕后必须调用)
     */
    void releaseFrame(DecodedFrame& frame);
    
    /**
     * @brief 检查解码器是否就绪
     */
    bool isReady() const { return initialized_; }
    
    /**
     * @brief 获取输出格式 (初始化后可用)
     */
    uint32_t getWidth() const { return width_; }
    uint32_t getHeight() const { return height_; }
    MppFrameFormat getFormat() const { return format_; }
    
private:
    bool initialized_;
    
    MppCtx ctx_;
    MppApi *mpi_;
    MppBufferGroup frame_grp_;
    
    uint32_t width_;
    uint32_t height_;
    uint32_t hor_stride_;
    uint32_t ver_stride_;
    MppFrameFormat format_;
    
    // 统计
    uint64_t decode_count_;
    uint64_t decode_time_us_;
};

// ============ C 接口 (便于集成) ============
#ifdef __cplusplus
extern "C" {
#endif

void* mpp_decoder_create();
int mpp_decoder_init(void* decoder, int coding_type);
int mpp_decoder_send_packet(void* decoder, const uint8_t* data, size_t size, int64_t pts, uint32_t flags);
int mpp_decoder_receive_frame(void* decoder, int* dma_fd, void** virt_addr, 
                               uint32_t* width, uint32_t* height, int* fmt);
void mpp_decoder_release_frame(void* decoder);
void mpp_decoder_destroy(void* decoder);

#ifdef __cplusplus
}
#endif

#endif // _MPP_DECODER_H_
