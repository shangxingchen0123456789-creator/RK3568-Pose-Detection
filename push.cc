/**
 * @file push.cc
 * @brief GB28181 推流模块 - SIP信令 + H.264 RTP推流
 *
 * 本模块实现 GB28181 国标协议的完整推流流程:
 * 1. SIP 信令线程: 基于 eXosip 库处理 REGISTER/INVITE/ACK/BYE 等 SIP 消息
 * 2. 编码线程: 从 matData 队列取 BGR 帧 → BGR→YUV → MPP H.264编码 → 入 h264data 队列
 * 3. 推流线程: 从 h264data 队列取 H.264 数据 → PS封装 → RTP/UDP 发送
 *
 * 线程模型:
 *   SipThread (SIP事件循环) → 收到 CALL_ACK → 启动 encode_thread + work_thread
 *                           → 收到 CALL_CLOSED → 停止编码和推流
 */

#include "test.h"
#include "./gb28181.h"
#include "decode.h"
using namespace std;
#define UACPORT "15060"
#include "push.h"

// RGA硬件加速编码函数声明 (定义在 encode_optimized.cc)
extern void encode_auto();

// ==================== 全局状态变量 ====================
atomic<bool> is_runing(false);            // 推流是否正在运行
atomic<bool> work_thread(true);           // 工作线程运行标志
atomic<bool> work_shut(false);            // 工作线程关闭信号
atomic<bool> is_check(true);              // 队列检查标志 (上电时需要检查)

std::atomic<bool> first_frame_flg(true);  // 是否为会话首帧标志
std::mutex is_check_mtx;                  // 队列检查互斥锁
std::condition_variable cond_check;       // 队列检查条件变量

// H.264编码数据队列: 编码线程(生产者) → 推流线程(消费者)
// 容量30帧，约1000ms缓冲，平衡延迟与抗抖动
frameQueue<H264Frame> h264data(30);

// 辅助函数：判断是否为关键帧 (IDR 或 SPS)
static bool isKeyFrame(const char *data, size_t size) {
    if (!data || size < 5) return false;
    
    size_t i = 0;
    // 简单扫描前几字节寻找 Start Code
    while (i < size - 4 && i < 100) { // 只扫描前100字节
        if (data[i] == 0 && data[i+1] == 0) {
            if (data[i+2] == 1) { // 00 00 01
                int type = data[i+3] & 0x1F;
                if (type == 5 || type == 7) return true;
                i += 3;
            } else if (data[i+2] == 0 && data[i+3] == 1) { // 00 00 00 01
                int type = data[i+4] & 0x1F;
                if (type == 5 || type == 7) return true;
                i += 4;
            } else {
                i++;
            }
        } else {
            i++;
        }
    }
    return false;
}

/**
 * @brief 推流工作线程 - 从 h264data 队列取数据并通过 RTP/UDP 发送
 *
 * 关键设计:
 * 1. 等待关键帧: 首次推流必须从 IDR/SPS 开始，避免花屏
 * 2. Wall-Clock PTS: 使用 steady_clock 计算时间戳，保证 90kHz 时钟精度
 * 3. PS封装: 将 H.264 NAL 数据封装为 PS 包再通过 RTP 发送 (GB28181 要求)
 *
 * @param sdp_info SDP信息（值传递避免多线程竞争）
 * @param udp_socket UDP发送套接字
 * @param packer RTP打包器状态
 */
void work(SDPInfo sdp_info, int udp_socket, Data_Info_s &packer)
{
    // 设置非阻塞模式
    int ul = 1;
    if (ioctl(udp_socket, FIONBIO, &ul) == -1) {
        std::cerr << "[Push] 设置 socket 非阻塞失败: " << strerror(errno) << std::endl;
        return;
    }

    std::cout << "[Push] work 线程启动, SSRC=" << sdp_info.ssrc << std::endl;

    // 解析远端端口
    uint16_t remote_port = 0;
    try {
        remote_port = static_cast<uint16_t>(std::stoul(sdp_info.mediaStreams.port));
    } catch (...) {
        std::cerr << "[Push] Error: Invalid port in SDP: " << sdp_info.mediaStreams.port << std::endl;
        return;
    }

    // 准备缓冲区
    const size_t MAX_PACKET_SIZE = 1024 * 1024; // 1MB
    std::unique_ptr<char[]> buf_data(new char[MAX_PACKET_SIZE]);
    char *buf = buf_data.get();
    
    H264Frame data;
    bool waiting_for_keyframe = true;
    
    // 时间基准，用于计算 Wall-Clock PTS
    auto stream_start_time = std::chrono::steady_clock::now();
    uint32_t initial_timestamp = packer.s64CurPts; 

    while (!work_shut)
    {
        if (!h264data.wait_and_pop(data)) continue;

        if (PES_HDR_LEN + data.size > MAX_PACKET_SIZE) {
            std::cerr << "[Push] 帧过大 (" << data.size << ")，丢弃" << std::endl;
            continue;
        }

        // 计算当前帧的 Wall-Clock PTS
        auto now = std::chrono::steady_clock::now();
        auto elapsed_ms = std::chrono::duration_cast<std::chrono::milliseconds>(now - stream_start_time).count();
        packer.s64CurPts = initial_timestamp + (elapsed_ms * 90);

        if (waiting_for_keyframe) {
            // 第一帧需要是关键帧(防花屏)
            if (isKeyFrame(data.data.get(), data.size)) {
                std::cout << "[Push] 检测到关键帧，开始推流 (PTS=" << packer.s64CurPts << ")" << std::endl;
                waiting_for_keyframe = false;
                
                stream_start_time = now;
                packer.s64CurPts = initial_timestamp; 

                auto nalus = splitNalus(data.data.get(), data.size);
                int ret = gb28181_streampackageForH264_first(nalus, &packer, 0, 
                                                             sdp_info.connectionAddress.ip.c_str(), 
                if (ret < 0) {
                    std::cerr << "[Push] 第一帧发送失败: " << ret << std::endl;
                    return; 
                }
            } else {
                continue;
            }
        } else {
            // 9. 正常帧处理
            memcpy(buf + PES_HDR_LEN, data.data.get(), data.size);
            gb28181_streampackageForH264(buf + PES_HDR_LEN, data.size, &packer, 0, 
                                         sdp_info.connectionAddress.ip.c_str(), 
                                         remote_port, 
                                         udp_socket);
        }

    }
    
    if (udp_socket >= 0) {
        close(udp_socket);
    }
    std::cout << "[Push] work 线程退出" << std::endl;
}

// BGR帧数据队列: 解码线程(生产者) → 编码线程(消费者)
// 容量30帧，缓冲解码和编码之间的速率差异
frameQueue<cv::Mat> matData(30);
int set_Mat(cv::Mat &img)
{
    if (!matData.push(img))
    {
        printf("set mat failed\n");
        return -1;
    }
}
void checkQueueThread()
{
    while (1)
    {
        // 程序起来就需要检查
        std::unique_lock<std::mutex> lock(is_check_mtx); // 获取锁
        cond_check.wait(lock, []()
                        { return is_check.load(); });
        if (matData.size() == 10)
        {
            cout << "need to clear queue" << endl;
            matData.clear();
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(30)); // 控制检查的效率
    }
}
/**
 * @brief SIP 信令线程 - GB28181 协议核心事件循环
 *
 * 处理的 SIP 事件:
 * - REGISTRATION_SUCCESS: 注册成功，启动心跳线程，上报通道目录
 * - REGISTRATION_FAILURE: 注册失败，处理认证挑战 (401 Digest Auth)
 * - CALL_INVITE: 收到 INVITE，解析 SDP 获取媒体参数
 * - CALL_ACK: 收到 ACK，启动编码线程和推流线程
 * - CALL_CLOSED: 收到 BYE，停止编码和推流，释放 socket
 * - MESSAGE_NEW: 处理 MESSAGE 消息 (Catalog 查询等)
 */
void SipThread(GB28181Connect gbinvite, SDPInfo sdp_info, GB28Info gbinfo)
{
    int registerID;
    atomic<bool> first_register_thread(true);
    std::thread encode_thread;
    std::thread work_thread;
    std::thread check_thread(checkQueueThread);
    check_thread.detach();
    Data_Info_s packer;
    int udp_socket = -1;
    eXosip_t *ctx; // eXosip 句柄
    int ret = 0;
    // 初始化 eXosip
    ctx = eXosip_malloc();
    if (ctx == NULL)
    {
        fprintf(stderr, "Could not initialize eXosip2.\n");
        return;
    }

    if (eXosip_init(ctx) != 0)
    {
        std::cerr << "[SIP] 初始化 eXosip 失败！\n";
        return;
    }
    //  设置本地监听地址和端口
    ret = eXosip_listen_addr(ctx, IPPROTO_UDP, NULL, atoi(gbinfo.devicePort.c_str()), AF_INET, 0);//eXosip_listen_addr(UDP, 15060)
    if (ret != 0)
    {
        fprintf(stderr, "Could not set listening address.\n");
        eXosip_quit(ctx);
        return;
    }

    printf("eXosip2 初始化成功\n");

    // 发送 REGISTER 请求
    registerID = gbinvite.send_register(ctx, gbinfo);

    // 事件循环
    while (1)
    {
        // eXosip_lock(ctx);
        eXosip_event_t *event;
        event = eXosip_event_wait(ctx, 0, 40); // 侦听是否有消息到来
        eXosip_lock(ctx);
        eXosip_automatic_action(ctx);
        eXosip_unlock(ctx);
        if (event == NULL)
        {
            continue;
        }
        printf("receive news: %d\n", event->type);

        // 处理事件
        switch (event->type)
        {
        case EXOSIP_REGISTRATION_SUCCESS:
        {
            printf("返回码:%d\n", event->response->status_code);
            printf("register success。\n");
            if (first_register_thread.load())
            {
                std::thread t(register_thread, 30, ctx, event, registerID);
                t.detach(); // 线程分离

                first_register_thread.store(false);
                // 注册成功后主动上报通道目录
                printf("主动上报通道目录...\n");
                gbinvite.respond_catalog_by_message(ctx, 1, gbinfo);
            }
        }
        break;
        case EXOSIP_REGISTRATION_FAILURE:
        {
            gbinvite.handleRegister(ctx, event, gbinfo);
        }

        break; // 确保在处理完事件后跳出 switch 语句

        case EXOSIP_MESSAGE_NEW:
        {
            printf("Received SIP message\n");
            gbinvite.handleNews(ctx, event, gbinfo);
            break;
        }
        case EXOSIP_CALL_ACK:
        {
            printf("start ask\n");
            is_check.store(false);
            h264data.reset(50);
            printf("start com\n");
            udp_socket = socket(AF_INET, SOCK_DGRAM, 0);

            if (udp_socket < 0)
            {
                perror("socket creation failed");
                return;
            }
            struct sockaddr_in addr_local;
            memset(&addr_local, 0, sizeof(addr_local));
            addr_local.sin_family = AF_INET;
            addr_local.sin_port = htons(50099);             // 固定源端口
            addr_local.sin_addr.s_addr = htonl(INADDR_ANY); // 绑定所有本地 IP
            if (udp_socket < 0)
            {
                printf("socket has been close\n");
            }
            if (bind(udp_socket, (struct sockaddr *)&addr_local, sizeof(addr_local)) < 0)
            {
                perror("bind failed");
                close(udp_socket);
                return;
            }
            first_frame_flg.store(true);
            packer.s64CurPts = 0;
            packer.u32Ssrc = atoi(sdp_info.ssrc.c_str());
            packer.u16CSeq = 0;
            printf("receive answer\n");
            work_shut = false;
            encode_thread = std::thread(encode_auto);
            encode_thread.detach();
            printf("start work thred\n");
            // 推流线程

            work_thread = std::thread(work, sdp_info, udp_socket, std::ref(packer));
            work_thread.detach();
            break;
        }
        case EXOSIP_IN_SUBSCRIPTION_NEW:
        {
            gbinvite.handleSubcribe(ctx, event, gbinfo);
            break;
        }
        case EXOSIP_CALL_CLOSED:
        {
            printf("close\n");
            is_check.store(true);
            work_shut = true;
            cond_check.notify_one();
            if (udp_socket >= 0)
            {
                close(udp_socket);
                udp_socket = -1;
            }

            printf("encode_thread stopped\n");

            printf("work_thread stopped\n");

            // printf("close size=%d\n", h264data.size());

            break;
        }
        case EXOSIP_CALL_INVITE:

            gbinvite.handleInvite(ctx, event, gbinfo, sdp_info);
            break;
        }
        eXosip_event_free(event);
    }
    // 退出 eXosip
    eXosip_quit(ctx);
    free(ctx);
}
/**
 * @brief GB28181 推流服务入口
 * 配置设备信息 (IP/端口/设备编码/密码等)，启动 SIP 信令线程
 */
int pushToGB28181()
{
    int ret = 0;
    GB28Info gbinfo;
    gbinfo.devicePort = "15060";
    gbinfo.deviceIp = "192.168.1.230";                // RK3568 IP
    gbinfo.deviceName = "44010200491320000001";       // 设备编码（前10位与domain一致）
    gbinfo.servePort = "5060";
    gbinfo.serveIp = "192.168.1.100";                 // 虚拟机 IP（WVP平台）
    gbinfo.serveName = "44010200492000000001";        // 服务器 ID
    gbinfo.servePassword = "admin123";                // 密码
    gbinfo.pushPort = "50000";
    SDPInfo sdp_info;
    GB28181Connect gbinvite(gbinfo);

    try
    {
        printf("aaa\n");
        std::thread sip_thread(SipThread, gbinvite, sdp_info, gbinfo);
        sip_thread.detach();
    }
    catch (const std::exception &e)
    {
        std::cerr << "Exception caught while creating thread: " << e.what() << std::endl;
    }
}
