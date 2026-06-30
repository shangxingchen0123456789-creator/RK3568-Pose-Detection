/**
 * @file main.cc
 * @brief 主程序入口 - RK3568 实时姿态检测与 GB28181 推流系统
 *
 * 整体架构: 5线程协同模型(生产者-消费者)
 * ┌──────────────┐   ┌─────────────┐   ┌──────────────┐   ┌───────────┐   ┌──────────────┐
 * │ 解码线程      │──→│ 姿态推理线程  │   │ 编码线程      │──→│ 推流线程   │   │ SIP信令线程   │
 * │ (decode)     │   │ (inference) │   │ (encode)     │   │ (work)    │   │ (SipThread)  │
 * │ RTSP拉流     │   │ RKNN NPU   │   │ MPP H.264编码│   │ RTP/PS发送 │   │ GB28181注册  │
 * │ + MPP硬解码  │   │ YOLOv8-Pose│   │ + RGA加速    │   │ UDP传输   │   │ + 事件处理    │
 * └──────┬───────┘   └──────┬──────┘   └──────┬───────┘   └───────────┘   └──────────────┘
 *        │                  │                  │
 *        │  submitFrame()   │                  │
 *        ├─────────────────→│                  │
 *        │  getResults()    │                  │
 *        │←─────────────────│                  │
 *        │                                     │
 *        │           set_Mat(bgr)              │
 *        ├────────────────────────────────────→│
 *        │          matData 队列               │
 *
 * 数据流:
 *   RTSP → FFmpeg Demux → MPP VPU硬解码 → RGA(YUV→BGR) → 姿态检测 + 骨架绘制 → BGR帧入队
 *   → RGA(BGR→YUV) → MPP H.264编码 → PS封装 → RTP/UDP → GB28181平台
 */

#include <iostream>
#include <thread>
#include <mutex>
#include <condition_variable>
#include <queue>
#include <opencv2/opencv.hpp>
#include "push.h"
#include "pose_estimator.h"
#include "pose_estimator.h"
#include "mpp_decoder.h"
#include "rk_hw_accel.h"
#include "motion_smoother.h"

extern "C"
{
#include <libavcodec/avcodec.h>
#include <libavformat/avformat.h>
#include <libswscale/swscale.h>
#include <libavutil/imgutils.h>
#include <libavcodec/bsf.h>
}

// ----------------------------------------------
bool running = true;   // 全局运行标志，用于优雅退出所有线程

// 编译开关：使用MPP硬件解码还是FFmpeg软解码
#define USE_MPP_DECODER 1

#if USE_MPP_DECODER
// ----------------- MPP硬件解码线程 -----------------
void decode_thread_func(const std::string &rtsp_url)
{
    printf("[MPP] 使用硬件解码\n");
    av_log_set_level(AV_LOG_ERROR);
    avformat_network_init();

    // 1. FFmpeg负责RTSP demux (获取H.264数据包)
    AVFormatContext *format_ctx = avformat_alloc_context();
    AVDictionary *options = NULL;
    
    av_dict_set(&options, "rtsp_transport", "tcp", 0);
    av_dict_set(&options, "stimeout", "5000000", 0);
    av_dict_set(&options, "fflags", "nobuffer", 0);
    // Increase probe size & analyze duration to fix "not enough frames" error
    // and prevent decoder timeouts due to bad stream start.
    av_dict_set(&options, "probesize", "2097152", 0);       // 2MB (was 32KB)
    av_dict_set(&options, "analyzeduration", "2000000", 0); // 2 seconds (was 0.1s)
    av_dict_set(&options, "buffer_size", "2097152", 0);     // Increase buffer (was 512KB)

    if (avformat_open_input(&format_ctx, rtsp_url.c_str(), NULL, &options) != 0)
    {
        std::cerr << "Failed to open RTSP stream." << std::endl;
        return;
    }

    if (avformat_find_stream_info(format_ctx, NULL) < 0)
    {
        std::cerr << "Failed to get stream info." << std::endl;
        return;
    }

    int video_stream_index = -1;
    int width = 0, height = 0;
    for (unsigned int i = 0; i < format_ctx->nb_streams; i++)
    {
        if (format_ctx->streams[i]->codecpar->codec_type == AVMEDIA_TYPE_VIDEO)
        {
            video_stream_index = i;
            width = format_ctx->streams[i]->codecpar->width;
            height = format_ctx->streams[i]->codecpar->height;
            break;
        }
    }

    if (video_stream_index == -1)
    {
        std::cerr << "No video stream found." << std::endl;
        return;
    }

    printf("[MPP] Video: %dx%d\n", width, height);

    // 2. 初始化MPP硬件解码器
    MppDecoder mpp_decoder;
    if (mpp_decoder.init(MPP_VIDEO_CodingAVC, width, height) < 0)
    {
        std::cerr << "[MPP] Failed to init decoder, falling back to software" << std::endl;
        return;
    }
    
    // 3. 初始化RGA (用于YUV→BGR转换)
    rk_hw_accel_init(width, height);

    // 4. 分配BGR缓冲区
    cv::Mat bgr_frame(height, width, CV_8UC3);

    AVPacket *packet = av_packet_alloc();
    int frame_count = 0;
    int data_packet_count = 0;

    // 5. 初始化 bitstream filter
    // 将 MP4 格式的 H.264 → Annex-B 格式 (00 00 00 01 开头)
    // MPP 解码器只接受 Annex-B 格式
    const AVBitStreamFilter *bsf = av_bsf_get_by_name("h264_mp4toannexb");
    AVBSFContext *bsf_ctx = NULL;
    av_bsf_alloc(bsf, &bsf_ctx);
    avcodec_parameters_copy(bsf_ctx->par_in, format_ctx->streams[video_stream_index]->codecpar);
    av_bsf_init(bsf_ctx);

    // 发送转换后(Annex B)的 extradata 到 MPP 解码器
    if (bsf_ctx->par_out->extradata_size > 0) {
        printf("[MPP] Sending BSF converted extradata size: %d\n", bsf_ctx->par_out->extradata_size);
        // MPP_PACKET_FLAG_EXTRA_DATA = 0x00000004
        int ret = mpp_decoder.sendPacket(
            bsf_ctx->par_out->extradata,
            bsf_ctx->par_out->extradata_size,
            0,
            MPP_DEC_FLAG_EXTRA_DATA // flags: Extra Data
        );
        if (ret < 0) {
            std::cerr << "[MPP] Failed to send extradata: " << ret << std::endl;
        }
    }

    std::cout << "[MPP] 解码线程启动..." << std::endl;

    // -------------------------------------------------------------
    // 封装处理单帧的逻辑 (避免 Buffer Full 重试代码和正常代码重复)
    // -------------------------------------------------------------
    auto process_decoded_frame = [&](DecodedFrame& dec_frame, int& current_frame_cnt) {
        if (!dec_frame.virt_addr) return;

        // 打印格式信息 (仅变化时)
        static int last_fmt = -1;
        if ((int)dec_frame.fmt != last_fmt) {
            last_fmt = (int)dec_frame.fmt;
            printf("[MPP] Format changed to: %d\n", last_fmt);
        }

        // RGA: YUV -> BGR
        // 使用 bgr_frame.step 确保 stride 正确 (虽然 CV_8UC3 width*3 通常是对的)
        rk_hw_accel_yuv_to_bgr(
            (const uint8_t*)dec_frame.virt_addr,
            dec_frame.dma_fd,
            dec_frame.width,
            dec_frame.height,
            dec_frame.hor_stride,
            dec_frame.ver_stride,
            bgr_frame.data,
            (uint32_t)bgr_frame.step, // Use actual Mat stride
            (int)dec_frame.fmt
        );

        // 姿态检测逻辑
        if (PoseEstimator::getInstance().isInitialized()) {
            current_frame_cnt++; // 统一计数器

            // 1. 每5帧提交一次推理
            if (current_frame_cnt % 5 == 0) {
                PoseEstimator::getInstance().submitFrame(bgr_frame);
            }
            
            // 2. 更新结果 (Strict Sample and Hold)
            // 始终读取最新结果，只要非空就更新 "持有" 的骨架
            std::vector<PoseResult> tmp_poses;
            int count = PoseEstimator::getInstance().getLatestResults(tmp_poses);
            
            static std::vector<PoseResult> held_poses;
            if (count > 0) {
                held_poses = tmp_poses;
            }

            // 3. 【新增】使用 MotionSmoother 进行时空平滑
            // 即使 held_poses 没有更新（NPU还在跑），我们也要用最新的 MV 来平滑它
            // 这样可以消除 NPU 输出本身的抖动，并利用 MV 进行微小的"位置推算"
            std::vector<PoseResult> smoothed_poses;
            if (!held_poses.empty()) {
                // 如果有 MV 数据，则使用 MV 平滑
                if (dec_frame.mv_data && dec_frame.mv_size > 0) {
                    smoothed_poses = MotionSmoother::getInstance().update(
                        held_poses, 
                        dec_frame.mv_data, 
                        dec_frame.mv_size, 
                        width, 
                        height
                    );
                } else {
                    // 没有 MV (如 I 帧)，则回退到基础平滑或直接使用原始值
                    // update 内部已经处理了 mv_data=nullptr 的情况 (会做纯时间滤波)
                    smoothed_poses = MotionSmoother::getInstance().update(
                        held_poses, 
                        nullptr, 
                        0, 
                        width, 
                        height
                    );
                }
            }
            
            // 4. 绘制平滑后的骨架
            if (!smoothed_poses.empty()) {
                PoseEstimator::getInstance().drawSkeleton(bgr_frame, smoothed_poses);
            }
        }

        // 发送到编码队列 (必须 Clone)
        cv::Mat frame_copy = bgr_frame.clone();
        set_Mat(frame_copy);
    };

    while (av_read_frame(format_ctx, packet) >= 0 && running)
    {
        if (packet->stream_index == video_stream_index)
        {
            // 应用 bitstream filter
            int ret = av_bsf_send_packet(bsf_ctx, packet);
            if (ret < 0) {
                av_packet_unref(packet);
                continue;
            }
            
            while (av_bsf_receive_packet(bsf_ctx, packet) == 0) {
                // 发送H.264数据到MPP解码器 (带重试机制)
                int ret = 0;
                int retry_count = 0;
                
                while (true) {
                    ret = mpp_decoder.sendPacket(packet->data, packet->size, packet->pts);
                    
                    if (ret == 0) break; // 发送成功
                    
                    if (ret == 1) { // MPP_ERR_BUFFER_FULL
                        // 尝试取出一些帧以腾出空间
                        DecodedFrame dec_frame;
                        if (mpp_decoder.receiveFrame(dec_frame) == 0) {
                            // 调用统一的处理逻辑
                            process_decoded_frame(dec_frame, frame_count);
                            mpp_decoder.releaseFrame(dec_frame);
                        } else {
                             // Buffer满但取不出帧，等待
                            std::this_thread::sleep_for(std::chrono::milliseconds(2));
                            retry_count++;
                            if (retry_count > 100) {
                                std::cerr << "[MPP] Buffer full timeout, dropping packet" << std::endl;
                                break;
                            }
                        }
                        continue; // 重试发送
                    }
                    
                    if (ret < 0) {
                        std::cerr << "[MPP] Send packet failed: " << ret << std::endl;
                        break;
                    }
                }

                // 正常获取解码后的帧 (处理剩余帧)
                DecodedFrame dec_frame;
                while (mpp_decoder.receiveFrame(dec_frame) == 0)
                {
                    process_decoded_frame(dec_frame, frame_count);
                    mpp_decoder.releaseFrame(dec_frame);
                }
            }
        }
        av_packet_unref(packet);
    }

    std::cout << "[MPP] 解码线程结束，释放资源..." << std::endl;
    av_bsf_free(&bsf_ctx);

    av_packet_free(&packet);
    avformat_close_input(&format_ctx);
    avformat_network_deinit();
    rk_hw_accel_deinit();
}

#else
// ----------------- FFmpeg软解码线程 (备用) -----------------
void decode_thread_func(const std::string &rtsp_url)
{
   
    printf("[FFmpeg] 使用软件解码 (无 MV 平滑)\n");
   
}
#endif

// ----------------- 主程序 -----------------
int main()
{
    // 初始化姿态估计器 (使用320x320低分辨率模式加速)
    const char* model_path = "/pose/model/yolov8n-pose.rknn";
    if (PoseEstimator::getInstance().init(model_path, true) < 0) {  // true = 使用320x320
        std::cerr << "Warning: Failed to init PoseEstimator, running without pose estimation" << std::endl;
    }
    
    // 初始化运动平滑器
    // min_cutoff=0.5 (静态平滑强), beta=0.05 (动态响应快), d_cutoff=1.0
    MotionSmoother::getInstance().init(0.5f, 0.05f, 1.0f);

    pushToGB28181();
    std::cout << "init" << std::endl;
    std::string rtsp_url = "rtsp://192.168.1.1:8554/live";

    std::thread decode_thread(decode_thread_func, rtsp_url);

    decode_thread.join();
    
    // 清理
    PoseEstimator::getInstance().deinit();

    return 0;
}
