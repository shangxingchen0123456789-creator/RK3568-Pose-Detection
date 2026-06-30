/**
 * @file gb28181.h
 * @brief GB28181 协议信令控制模块
 *
 * 核心功能：
 * 1. SIP 协议处理 (基于 eXosip2): 设备注册、心跳、注销
 * 2. 媒体协商 (SDP 解析与应答): 处理 INVITE，解析对方 RTP 接收端口，回复 200 OK
 * 3. 平台交互 (MESSAGE/NOTIFY): 响应 Catalog(目录查询)、DeviceControl(设备控制)、MobilePosition(位置订阅)
 */

#ifndef _GB28181_H
#define _GB28181_H

#include <iostream>
#include "eXosip2/eXosip.h"
#include <netinet/in.h>
#include <thread>
#include <vector>
#include <sstream>
#include <map>
#include "others.h"
/**
 * @brief SDP 媒体流描述信息
 */
struct MediaStream
{
    string mediaType; // 媒体类型 (video/audio)
    string port;      // 端口号
    string protocol;  // 传输协议
    string trans;
    vector<string> payloadTypes; // 负载类型列表
    map<string, string> rtpmaps; // 编解码映射表
    vector<string> core;
};
struct connectionInfo
{
    string ip;
    string networkType;
    string addressType;
};
struct SessionInfo
{
    string username;
    string sessionID;
    string sessionVersion;
    string networkType;
    string addressType;
    string connectionAddress;
};

/**
 * @brief SDP 会话描述协议解析结果结构体
 */
struct SDPInfo
{
    string version;
    SessionInfo origin;
    string sessionName;
    connectionInfo connectionAddress;
    string timing;
    MediaStream mediaStreams;
    string ssrc;
};
/**
 * @brief GB28181 设备与平台配置信息
 * 存储从配置文件或命令行读取的 SIP 账号及 IP 端口配置
 */
struct GB28Info
{
    std::string serveName;      // SIP 服务器/平台国标 ID (20位)
    std::string serveIp;
    std::string servePort;
    std::string deviceName;
    std::string deviceIp;
    std::string devicePort;
    std::string servePassword;
    std::string pushPort;
};
/**
 * @brief GB28181 信令交互核心类
 * 封装了设备向 SIP 平台注册、响应各种请求的方法
 */
class GB28181Connect
{
public:
    explicit GB28181Connect(const GB28Info &gbinfo); // 必须显示调用构造函数 ，加上explicit
    // void register_thread(int second, eXosip_t *ctx, eXosip_event_t *event);
    int send_register(eXosip_t *ctx, GB28Info info);
    void respond_catalog_by_message(eXosip_t *ctx, int sn, const GB28Info &info);
    void respond_deviceControl_by_message(eXosip_t *ctx, int sn, const GB28Info &info);
    void respond_MobilePosition_by_subscribe(eXosip_t *ctx, int sn, const GB28Info &info);

    void send_channel_list(eXosip_t *ctx, int sn, GB28Info info);
    int handleRegister(eXosip_t *ctx, eXosip_event_t *event, GB28Info gbinfo);
    int handleNews(eXosip_t *ctx, eXosip_event_t *event, GB28Info gbinfo);
    int handleInvite(eXosip_t *ctx, eXosip_event_t *event, GB28Info gbinfo, SDPInfo &sdp_info);
    int handleSubcribe(eXosip_t *ctx, eXosip_event_t *event, GB28Info gbinfo);

    GB28Info info;
    SDPInfo sdp_info;
};
void register_thread(int second, eXosip_t *ctx, eXosip_event_t *event, int rID);
#endif //
