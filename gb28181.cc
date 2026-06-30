/**
 * @file gb28181.cc
 * @brief GB28181 信令协议实现文件
 *
 * 处理 SIP/SDP 解析及各个命令 (Register, Invite, Message_Catalog 等) 的构造和发送
 */

#include "./gb28181.h"
#include <mutex>

std::mutex eXosip_mutex;

/**
 * @brief 解析 SDP (Session Description Protocol) 字符串
 * @param sdp SDP 原文内容
 * @param info 解析结果保存对象
 * @return 0 成功, 负数表示解析失败
 */
int parseSDP(const string &sdp, SDPInfo &info)
{
    istringstream iss(sdp); // 根据空格来划分
    string line;
    MediaStream currentMedia;
    bool inMediaBlock = false;
    while (getline(iss, line))
    {
        if (line.empty())
            continue;
        size_t pos = line.find('='); // 找“=”
        if (pos == string::npos)
            continue;
        string key = line.substr(0, pos);    // 将字符串起始位置到=之前的值都给key
        string value = line.substr(pos + 1); // 将=后面的值给value，到子字符串结束
        if (key == "v")
        {
            info.version = value;
        }
        else if (key == "o")
        {
            string tmp = value;
            istringstream is(tmp); // 根据空格来划分
            // is >> o >> session.username >> session.sessionID >> session.sessionVersion >> session.networkType >> session.addressType >> session.connectionAddress;
            if (!(is >> info.origin.username >> info.origin.sessionID >> info.origin.sessionVersion >> info.origin.networkType >> info.origin.addressType >> info.origin.connectionAddress))
            {
                cout << "orin解析错误" << endl;
                return -3;
            }
        }
        else if (key == "s")
        {
            info.sessionName = value;
        }
        else if (key == "c")
        {
            string tmp = value;
            cout << "tmp:" << tmp << endl;
            // 提取IP:
            istringstream is(tmp); // 根据空格来划分
            if (!(is >> info.connectionAddress.networkType >> info.connectionAddress.addressType >> info.connectionAddress.ip))
            {
                cout << "connectionAddress解析错误" << endl;
                return -1;
            }
        }
        else if (key == "t")
        {
            info.timing = value;
        }
        else if (key == "m")
        {
            istringstream mStream(value);
            if (!(mStream >> info.mediaStreams.mediaType >> info.mediaStreams.port >> info.mediaStreams.protocol))
            {
                cout << "解析m失败" << endl;
                return -2;
            }
            string payload;
            // 读取剩下的
            while (mStream >> payload)
            {
                info.mediaStreams.payloadTypes.push_back(payload);
            }
        }
        else if (key == "a")
        {
            if (value.find("rtpmap:") == 0)
            {
                // 格式: rtpmap:<payload> <codec>/<clockrate>
                size_t colonPos = value.find(':');
                size_t spacePos = value.find(' ');
                size_t slashPos = value.find('/');

                if (spacePos != string::npos && slashPos != string::npos)
                {
                    string payloadType = value.substr(colonPos + 1, spacePos - colonPos - 1);
                    string codec = value.substr(spacePos + 1, slashPos - spacePos - 1);
                    string clockRate = value.substr(slashPos + 1);
                    info.mediaStreams.rtpmaps[payloadType] = value.substr(spacePos + 1);
                }
            }
            else if (value == "recvonly" || value == "sendonly")
            {
                info.mediaStreams.trans = value; // 将方向信息添加到协议中
            }
        }
        else if (key == "y")
        {
            info.ssrc = value;
        }
    }

    return 0;
}
GB28181Connect::GB28181Connect(const GB28Info &gbinfo) : info(gbinfo)
{
    cout << "服务器ID:" << this->info.serveName << endl;
    cout << "服务器ip:" << this->info.serveIp << endl;
    cout << "服务器密码:" << this->info.servePassword << endl;
    cout << "服务器端口:" << this->info.servePort << endl;
    cout << "设备ID:" << this->info.deviceIp << endl;
    cout << "设备ip" << this->info.deviceIp << endl;
    cout << "设备端口" << this->info.devicePort << endl;
}

/**
 * @brief 处理平台返回的注册响应 (包含 401 鉴权和 200 OK)
 *
 * GB28181 注册鉴权流程:
 * 1. 客户端发送无鉴权 REGISTER
 * 2. 平台返回 401 Unauthorized，并在 WWW-Authenticate 头携带 realm 和 nonce
 * 3. 客户端利用密码和 nonce 计算 MD5 response，重新发送带鉴权的 REGISTER
 * 4. 平台验证通过返回 200 OK
 */
int GB28181Connect::handleRegister(eXosip_t *ctx, eXosip_event_t *event, GB28Info gbinfo)
{
    if (event->response != NULL)
    {
        int status_code = event->response->status_code;
        printf("收到响应状态码: %d\n", status_code);
        if (status_code == 401)
        {
            printf("注册失败，收到 401 Unauthorized 错误。\n");
            // 此时可以进行重试或其他处理
            printf("event->rid: %d\n", event->rid);
            osip_www_authenticate_t *www_authenticate_header = nullptr;
            int ret = 0;
            ret = osip_message_get_www_authenticate(event->response, 0, &www_authenticate_header);
            if (ret != 0 || www_authenticate_header == nullptr || www_authenticate_header->realm == NULL)
            {
                printf("获取返回信息失败\n");
                return -1;
            }
            // 2. 添加认证信息

            eXosip_lock(ctx);
            /*
                16161616用户id需要与from头中的id相同
                密码是平台的密码
            */
            ret = eXosip_add_authentication_info(ctx, gbinfo.deviceName.c_str(), gbinfo.deviceName.c_str(), gbinfo.servePassword.c_str(), "MD5", www_authenticate_header->realm);
            eXosip_unlock(ctx);
            if (ret != 0)
            {
                printf("认证失败\n");
            }
            else
            {
                printf("认证成功\n");
            }
            // 重新注册
        }
        else
        {
            printf("注册失败，状态码: %d\n", status_code);
        }
    }
    return 0;
}
int i = 0;

/**
 * @brief 处理平台下发的 INVITE 点播流请求
 * 
 * 流程：
 * 1. 解析 INVITE 消息体中的 SDP，获取平台接收视频流的 IP 和 Port
 * 2. 构造 200 OK 响应，包含本机的 SDP 信息
 * 3. 成功后信令层会触发上层的 CALL_ACK 事件，从而启动推流线程向目标 IP:Port 打流
 */
int GB28181Connect::handleInvite(eXosip_t *ctx, eXosip_event_t *event, GB28Info gbinfo, SDPInfo &sdp_info)
{

    printf("receive invite%d\n", i);

    int status_code = event->response->status_code;
    printf("收到来电后的状态码：%d\n", status_code);
    // 获取SDP
    osip_body_t *body = NULL;
    if (event->request)
    {
        osip_message_get_body(event->request, 0, &body);
        if (body && body->body)
        {
            std::cout << "send body" << std::endl;
            std::cout << "body:" << body->body << endl;
            string sdp_content(body->body);
            cout << "原始SDP内容:\n"
                 << sdp_content << endl;
            parseSDP(sdp_content, sdp_info);
            //  3. 构造并发送200 OK响应
            osip_message_t *answer = NULL;
            stringstream ss;
            ss << "v=0\r\n";
            ss << "o=" << sdp_info.origin.username << " 0 0 IN IP4 " << "192.168.1.198" << "\r\n";
            ss << "s=Play\r\n";
            ss << "u=" << gbinfo.deviceName << ":255\r\n"; // 补全u字段
            ss << "c=IN IP4 " << "192.168.1.198" << "\r\n";
            ss << "t=0 0\r\n";
            ss << "m=video " << gbinfo.pushPort << " RTP/AVP 96\r\n";
            ss << "a=rtpmap:96 PS/90000\r\n";
            ss << "a=sendonly\r\n";
            ss << "y=" << sdp_info.ssrc << "\r\n";
            cout << "\n构造的SDP应答内容:\n"
                 << ss.str() << endl;
            gbinfo.pushPort = sdp_info.mediaStreams.port;
            string sdp_output_str = ss.str();

            size_t size = sdp_output_str.size();

            osip_message_t *message = event->request;

            printf("eXosip_call_build_answer\n");
            int status = eXosip_call_build_answer(ctx, event->tid, 200, &message);

            if (status != 0)
            {
                cout << "eXosip_call_build_sdp_answer fail" << endl;
                return -1;
            }

            osip_message_set_content_type(message, "APPLICATION/SDP");
            cout << "osip_message_set_content_type" << endl;
            osip_message_set_body(message, sdp_output_str.c_str(), sdp_output_str.size());
            cout << "osip_message_set_body" << endl;
            {
                std::lock_guard<std::mutex> lock(eXosip_mutex);
                int ret = eXosip_call_send_answer(ctx, event->tid, 200, message);
                if (ret != 0)
                {
                    printf("send sdp failed\n");
                }
            }

            cout << "eXosip_call_send_answer" << endl;
            return -1;
        }
    }
}
void GB28181Connect::respond_MobilePosition_by_subscribe(eXosip_t *ctx, int sn, const GB28Info &info)
{
    char xml[1024];
    snprintf(xml, sizeof(xml),
             "<?xml version=\"1.0\"?>\n"
             "<Response>\n"
             "<CmdType>MobilePosition</CmdType>\n"
             "<SN>%d</SN>\n"
             "<DeviceID>%s</DeviceID>\n"
             "<Result>OK</Result>\n"
             "</Response>",
             sn, info.deviceName.c_str());
    osip_message_t *notify = NULL;
    string to = "sip:" + info.serveName + "@" + info.serveIp + ":" + info.servePort;
    string from = "sip:" + info.deviceName + "@" + info.deviceIp + ":" + info.devicePort;
    int ret = eXosip_message_build_request(ctx, &notify, "MESSAGE", to.c_str(), from.c_str(), NULL);
    if (ret != 0)
    {
        printf("build notify fail\n");
        return;
    }
    osip_message_set_content_type(notify, "Application/MANSCDP+xml; charset=GB2312");
    osip_message_set_body(notify, xml, strlen(xml));

    if (eXosip_message_send_request(ctx, notify) < 0)
    {
        printf("Send MobilePosition MESSAGE failed.\n");
    }
    else
    {
        printf("MobilePosition MESSAGE response sent successfully.\n");
    }
}
int GB28181Connect::handleSubcribe(eXosip_t *ctx, eXosip_event_t *event, GB28Info gbinfo)
{
    printf("有订阅消息\n");

    if (event->request)
    {
        osip_body_t *body;
        int ret = osip_message_get_body(event->request, 0, &body);
        printf("osip_message_get_body 返回值: %d\n", ret); // 查看返回值
        // 需要解析body，这是穿过来的一个信息
        if (ret == 0 && body && body->body)
        {
            // 获取类型
            osip_content_type_t *content_type = osip_message_get_content_type(event->request);
            if (content_type && content_type->type && content_type->subtype)
            {
                std::string type(content_type->type);
                std::string subtype(content_type->subtype);
                if (type == "Application" && subtype == "MANSCDP+xml")
                {
                    std::string cmdType = extractCmdType(body->body);
                    if (cmdType == "MobilePosition")
                    {
                        osip_message_t *answer;
                        eXosip_insubscription_build_answer(ctx, event->tid, 200, &answer);
                        {
                            lock_guard<std::mutex> lock(eXosip_mutex);
                            eXosip_insubscription_send_answer(ctx, event->tid, 200, answer);
                            std::string sn = extractSN(body->body);
                            int num = std::stoi(sn);
                            respond_MobilePosition_by_subscribe(ctx, num, info);
                        }
                    }
                    else
                    {
                        osip_message_t *answer;
                        eXosip_insubscription_build_answer(ctx, event->tid, 200, &answer);
                        {
                            lock_guard<std::mutex> lock(eXosip_mutex);
                            eXosip_insubscription_send_answer(ctx, event->tid, 200, answer);
                            printf("send successfully\n");
                            std::string sn = extractSN(body->body);
                            int num = std::stoi(sn);
                            send_channel_list(ctx, num, gbinfo);
                        }
                    }
                }
            }
        }
        else
        {
            printf(" 没有消息体内容\n");
        }
    }
}
void GB28181Connect::respond_catalog_by_message(eXosip_t *ctx, int sn, const GB28Info &info)
{
    // 构造通道编码：前8位与设备编码相同，第11-12位为13表示摄像机
    // 设备编码示例：44010200491320000001
    // 通道编码示例：44010200491310000001 (13表示前端设备-摄像机)
    std::string channelId = info.deviceName.substr(0, 10) + "1310000001";
    
    char xml[2048];
    snprintf(xml, sizeof(xml),
             "<?xml version=\"1.0\"?>\n"
             "<Response>\n"
             "  <CmdType>Catalog</CmdType>\n"
             "  <SN>%d</SN>\n"
             "  <DeviceID>%s</DeviceID>\n"
             "  <SumNum>1</SumNum>\n"
             "  <DeviceList Num=\"1\">\n"
             "    <Item>\n"
             "      <DeviceID>%s</DeviceID>\n"
             "      <Name>Camera1</Name>\n"
             "      <Manufacturer>RK3568</Manufacturer>\n"
             "      <Model>GB28181</Model>\n"
             "      <Owner>Owner</Owner>\n"
             "      <Parental>0</Parental>\n"
             "      <ParentID>%s</ParentID>\n"
             "      <SafetyWay>0</SafetyWay>\n"
             "      <RegisterWay>1</RegisterWay>\n"
             "      <Secrecy>0</Secrecy>\n"
             "      <Status>ON</Status>\n"
             "      <IPAddress>%s</IPAddress>\n"
             "      <Port>%s</Port>\n"
             "    </Item>\n"
             "  </DeviceList>\n"
             "</Response>",
             sn,
             info.deviceName.c_str(),    // 设备ID
             channelId.c_str(),           // 通道ID (不同于设备ID)
             info.deviceName.c_str(),     // 父设备ID
             info.deviceIp.c_str(),       // 设备IP
             info.devicePort.c_str());    // 设备端口
             
    // 构造响应 MESSAGE
    osip_message_t *msg = nullptr;

    std::string to = "sip:" + info.serveName + "@" + info.serveIp + ":" + info.servePort;
    std::string from = "sip:" + info.deviceName + "@" + info.deviceIp + ":" + info.devicePort;

    if (eXosip_message_build_request(ctx, &msg, "MESSAGE", to.c_str(), from.c_str(), NULL) != 0)
    {
        printf("Build MESSAGE failed.\n");
        return;
    }

    osip_message_set_content_type(msg, "Application/MANSCDP+xml");
    osip_message_set_body(msg, xml, strlen(xml));

    if (eXosip_message_send_request(ctx, msg) < 0)
    {
        printf("Send Catalog MESSAGE failed.\n");
    }
    else
    {
        printf("Catalog MESSAGE response sent successfully.\n");
        printf("Channel ID: %s\n", channelId.c_str());
    }
}
void GB28181Connect::respond_deviceControl_by_message(eXosip_t *ctx, int sn, const GB28Info &info)
{
    char xml[1024];
    snprintf(xml, sizeof(xml),
             "<?xml version=\"1.0\"?>\n"
             "<Response>\n"
             "<CmdType>DeviceControl</CmdType>\n"
             "<SN>%d</SN>\n"
             "<DeviceID>%s</DeviceID>\n"
             "<Result>OK</Result>\n"
             "</Response>",
             sn, info.deviceName.c_str());
    osip_message_t *msg = nullptr;
    std::string to = "sip:" + info.serveName + "@" + info.serveIp + ":" + info.servePort;
    std::string from = "sip:" + info.deviceName + "@" + info.deviceIp + ":" + info.devicePort;
    if (eXosip_message_build_request(ctx, &msg, "MESSAGE", to.c_str(), from.c_str(), NULL) != 0)
    {
        printf("Build MESSAGE failed.\n");
        return;
    }
    osip_message_set_content_type(msg, "Application/MANSCDP+xml; charset=GB2312");
    osip_message_set_body(msg, xml, strlen(xml));

    if (eXosip_message_send_request(ctx, msg) < 0)
    {
        printf("Send DeviceControl MESSAGE failed.\n");
    }
    else
    {
        printf("DeviceControl MESSAGE response sent successfully.\n");
    }
}

int GB28181Connect::handleNews(eXosip_t *ctx, eXosip_event_t *event, GB28Info gbinfo)
{
    printf("handleNews called, event type: %d\n", event->type);
    
    if (!event->request)
    {
        printf("No request in event\n");
        return -1;
    }
    
    osip_body_t *body;
    int ret = osip_message_get_body(event->request, 0, &body);
    printf("osip_message_get_body ret: %d\n", ret);
    
    if (ret != 0 || !body || !body->body)
    {
        printf("No message body\n");
        return -1;
    }
    
    printf("Message body:\n%s\n", body->body);
    
    osip_content_type_t *content_type = osip_message_get_content_type(event->request);
    if (!content_type || !content_type->type || !content_type->subtype)
    {
        printf("No content type\n");
        return -1;
    }
    
    std::string type(content_type->type);
    std::string subtype(content_type->subtype);
    
    if (type != "Application" || subtype != "MANSCDP+xml")
    {
        printf("Content type not MANSCDP+xml: %s/%s\n", type.c_str(), subtype.c_str());
        return -1;
    }
    
    std::string cmdType = extractCmdType(body->body);
    std::string sn = extractSN(body->body);
    printf("CmdType: %s, SN: %s\n", cmdType.c_str(), sn.c_str());
    
    if (cmdType == "Catalog")
    {
        printf("Processing Catalog query\n");
        osip_message_t *answer = nullptr;
        eXosip_message_build_answer(ctx, event->tid, 200, &answer);
        if (answer)
        {
            lock_guard<std::mutex> lock(eXosip_mutex);
            eXosip_message_send_answer(ctx, event->tid, 200, answer);
            int sn_num = std::stoi(sn);
            respond_catalog_by_message(ctx, sn_num, gbinfo);
        }
    }
    else if (cmdType == "DeviceControl")
    {
        printf("Processing DeviceControl\n");
        osip_message_t *answer = nullptr;
        eXosip_message_build_answer(ctx, event->tid, 200, &answer);
        if (answer)
        {
            lock_guard<std::mutex> lock(eXosip_mutex);
            eXosip_message_send_answer(ctx, event->tid, 200, answer);
            int sn_num = std::stoi(sn);
            respond_deviceControl_by_message(ctx, sn_num, gbinfo);
        }
    }
    
    return 0;
}

/**
 * @brief 向 SIP 平台发送初始注册请求 (无鉴权)
 */
int GB28181Connect::send_register(eXosip_t *ctx, GB28Info info)
{

    osip_message_t *reg = NULL;
    char *contact = NULL;
    int registration_id;

    // 构建 From、To 和 Contact 头
    string to = "sip:" + info.serveName + "@" + info.serveIp + ":" + info.servePort;
    string from = "sip:" + info.deviceName + "@" + info.deviceIp + ":" + info.devicePort;
    printf("from:%s\n", from.c_str());
    // 创建 REGISTER 请求
    // 想服务器注册
    // from：客户端地址，proxy服务器地址，contact和from相同
    registration_id = eXosip_register_build_initial_register(ctx, from.c_str(), to.c_str(), contact, 60, &reg);
    if (registration_id < 0)
    {
        std::cerr << "[SIP] 构建 REGISTER 请求失败！\n";
        return -1;
    }
    printf("registration_id:%d\n", registration_id);

    // 发送 REGISTER 请求
    {
        lock_guard<std::mutex> lock(eXosip_mutex);
        if (eXosip_register_send_register(ctx, registration_id, reg) != 0)
        {
            std::cerr << "[SIP] 发送 REGISTER 请求失败！\n";
            return -1;
        }
    }

    std::cout << "[SIP] REGISTER 请求已发送。\n";
    return registration_id;
}
void GB28181Connect::send_channel_list(eXosip_t *ctx, int sn, GB28Info info)
{
    char tmp[2048]; // 增大缓冲区防止溢出
    const char *xml =
        "<?xml version=\"1.0\"?>\n"
        "<Response>\n"
        "  <CmdType>Catalog</CmdType>\n"
        "  <SN>%d</SN>\n"
        "  <DeviceID>%lld</DeviceID>\n"
        "  <SumNum>1</SumNum>\n" // 放在 DeviceList 之前
        "  <DeviceList>\n"
        "    <Item>\n"
        "      <DeviceID>%lld</DeviceID>\n"
        "      <Name>通道1</Name>\n"
        "      <Manufacturer>厂商名称</Manufacturer>\n"
        "      <Model>型号</Model>\n"
        "      <Owner>Owner</Owner>\n"
        "      <Parental>0</Parental>\n"
        "      <ParentID>%lld</ParentID>\n"
        "      <SafetyWay>0</SafetyWay>\n"
        "      <RegisterWay>1</RegisterWay>\n"
        "      <Secrecy>0</Secrecy>\n"
        "      <Status>ON</Status>\n"
        "      <IPAddress>%s</IPAddress>\n"
        "      <Port>%d</Port>\n"
        "    </Item>\n"
        "  </DeviceList>\n"
        "</Response>";
    char formatted_xml[2048];
    snprintf(formatted_xml, sizeof(formatted_xml), xml, sn, atoll(info.deviceName.c_str()), atoll(info.deviceName.c_str()), atoll(info.deviceName.c_str()), info.serveIp.c_str(), atoi(info.serveIp.c_str())); // 使用tid作为SN

    osip_message_t *notify = NULL;
    string to = "sip:" + info.serveName + "@" + info.serveIp + ":" + info.servePort;
    string from = "sip:" + info.deviceName + "@" + info.deviceIp + ":" + info.devicePort;
    const char *eventvalue = "Catalog";
    const char *msgtype = "Application/MANSCDP+xml; charset=GB2312";
    int ret = eXosip_message_build_request(ctx, &notify, "NOTIFY", to.c_str(), from.c_str(), NULL);
    if (ret != 0)
    {
        printf("build notify fail\n");
        return;
    }
    osip_message_set_header(notify, "Event", eventvalue);
    osip_message_set_header(notify, "Subscription-State", "active");
    if (notify != NULL)
    {
        strncpy(tmp, formatted_xml, sizeof(tmp) - 1);
        // char gb2312_xml[2048];
        tmp[sizeof(tmp) - 1] = '\0';
        // utf8_to_gb2312(tmp, gb2312_xml, sizeof(gb2312_xml));
        osip_message_set_body(notify, tmp, strlen(tmp));
        osip_message_set_content_type(notify, msgtype);
    }

    ret = eXosip_message_send_request(ctx, notify);
    if (ret < 0)
    {
        printf("send notify fail\n");
    }
    else
    {
        printf("Catalog NOTIFY sent successfully\n");
    }
}

/**
 * @brief 定时发送注册保温 (心跳) 线程
 * 国标要求设备定时向平台发送 REGISTER 进行保活
 */
void register_thread(int second, eXosip_t *ctx, eXosip_event_t *event, int rID)
{
    while (1)
    {
        std::this_thread::sleep_for(std::chrono::seconds(second));
        int ret = 0;
        osip_message_t *register_message = NULL;
        eXosip_lock(ctx);
        // 构建注册
        ret = eXosip_register_build_register(ctx, rID, 60, &register_message);
        eXosip_unlock(ctx);
        if (ret != 0)
        {
            printf("eXosip_register_build_register fail:%d\n", ret);
            // 等待上一个注册的操作完成
            std::this_thread::sleep_for(std::chrono::seconds(5)); // 错误时稍等重试
            continue;
        }
        else
        {
            printf("eXosip_register_build_register success:%d\n", ret);
        }
        // eXosip_lock(ctx);
        //  发送注册消息
        {
            lock_guard<std::mutex> lock(eXosip_mutex);
            ret = eXosip_register_send_register(ctx, event->rid, register_message);
            // eXosip_unlock(ctx);
            if (ret != 0)
            {
                printf("eXosip_register_send_register fail%d\n", ret); // 释放消息内存
                // std::this_thread::sleep_for(std::chrono::seconds(5)); // 错误时稍等重试
            }
            else
            {
                printf("re REGISTER message sent successfully\n");
            }
        }
    }
}