# GB28181 视频监控推流系统

一个基于 GB28181 标准的视频监控推流系统，支持从 RTSP 视频源接收流，通过硬件编码后推送到 GB28181 平台。

本项目实现了完整的 GB28181 视频推流功能，包括：
- RTSP 视频流解码
- Rockchip MPP 硬件 H.264 编码
- GB28181 协议栈（SIP/SDP/RTP）
- PS 流封装和 RTP 传输
- 多线程实时处理架构

## 功能特性

**RTSP 流接收**：支持 TCP/UDP 方式接收 RTSP 视频流
**硬件编码**：使用 Rockchip MPP 硬件编码器，支持 H.264 Baseline Profile
**GB28181 协议**：完整实现 SIP 信令、SDP 协商、RTP/PS 打包
**实时推流**：多线程架构，支持 30fps 实时推流
**自动注册**：支持设备自动注册和心跳保活
**队列管理**：智能队列管理，防止内存溢出
**关键帧处理**：正确识别和处理 H.264 关键帧（IDR）

## 技术栈

### 核心库
- **FFmpeg** - RTSP 流解码（libavcodec, libavformat, libswscale）
- **Rockchip MPP** - 硬件视频编码
- **OpenCV 4.1** - 图像处理与格式转换
- **eXosip2** - SIP 协议实现
- **libosipparser2** - SIP 消息解析

### 协议标准
- **GB28181** - 中国视频监控联网标准
- **SIP** - 会话初始协议
- **RTP/RTCP** - 实时传输协议
- **PS** - MPEG-2 Program Stream

## 🏗️ 系统架构

```
┌─────────────┐
│  RTSP源     │
└──────┬──────┘
       │
       ▼
┌─────────────────┐
│  解码线程       │  (FFmpeg解码)
│  decode_thread  │
└──────┬──────────┘
       │ BGR图像
       ▼
┌─────────────────┐
│  图像队列       │  (frameQueue<Mat>)
└──────┬──────────┘
       │
       ▼
┌─────────────────┐
│  编码线程       │  (MPP硬件编码)
│  encode_thread  │
└──────┬──────────┘
       │ H.264 NALU
       ▼
┌─────────────────┐
│  H.264队列      │  (frameQueue<H264Frame>)
└──────┬──────────┘
       │
       ▼
┌─────────────────┐
│  推流线程       │  (RTP/PS打包)
│  work_thread    │
└──────┬──────────┘
       │ RTP/UDP
       ▼
┌─────────────────┐
│  GB28181平台    │
└─────────────────┘

┌─────────────────┐
│  SIP信令线程    │  (eXosip2)
│  SipThread      │
└─────────────────┘
```

## 📦 编译要求

### 依赖库
- FFmpeg（libavcodec, libavformat, libswscale, libavutil）
- Rockchip MPP 库
- OpenCV 4.1+
- eXosip2
- libosip2

### 目录结构要求
项目需要以下目录结构：
```
demo-gb/
├── install/              # eXosip2 安装目录
│   ├── include/eXosip2/
│   └── lib/
├── MPP/                  # MPP 相关库
│   ├── mpp/include/
│   ├── mpp/lib/
│   ├── osal/inc/
│   └── opencv4-1/
└── build/                # 编译输出目录
```

## 🔨 编译步骤

### 1. 修改 CMakeLists.txt 路径

根据你的实际路径修改 `CMakeLists.txt` 中的路径：






## 配置说明

### GB28181 配置

在 `push.cc` 的 `pushToGB28181()` 函数中配置设备信息：

```cpp
GB28Info gbinfo;
gbinfo.devicePort = "15060";        // 设备SIP端口
gbinfo.deviceIp = "192.168.1.198";  // 设备IP地址
gbinfo.deviceName = "32000000001320104389";  // 设备编码（20位）
gbinfo.servePort = "5060";          // 平台SIP端口
gbinfo.serveIp = "103.85.84.253";   // 平台IP地址
gbinfo.serveName = "34020000002000000001";   // 平台编码（20位）
gbinfo.servePassword = "123456";    // 平台密码
gbinfo.pushPort = "50000";          // 推流端口
```

### RTSP 配置

在 `main.cc` 中配置 RTSP 源地址：

```cpp
std::string rtsp_url = "rtsp://admin:password@192.168.1.13:554/Streaming/Channels/101";
```

### 编码参数配置

在 `decode.cc` 的 `test_mpp_setup()` 函数中配置编码参数：

```cpp
p->fps = 30;          // 帧率
p->gop = 30;          // GOP大小
p->bps = 4096 * 1024; // 码率（4Mbps）
p->width = 1280;      // 宽度
p->height = 720;      // 高度
```

##  使用方法

### 1. 启动程序

```bash
cd build
./demo
```

### 2. 工作流程

1. **初始化**：程序启动后自动初始化 GB28181 连接
2. **注册**：向平台发送 REGISTER 请求
3. **等待邀请**：等待平台发送 INVITE 请求
4. **SDP 协商**：解析平台 SDP，构造应答
5. **开始推流**：收到 ACK 后启动编码和推流线程
6. **持续推流**：持续接收 RTSP 流并推送到平台

### 3. 日志输出


## 目录结构

```
demo-gb/
├── CMakeLists.txt          # CMake 构建文件
├── main.cc                 # 主程序入口（RTSP解码）
├── gb28181.cc/h            # GB28181协议实现
├── decode.cc/h             # MPP硬件编码实现
├── push.cc/h               # 推流控制实现
├── test.cc/h               # RTP/PS打包实现
├── others.cc/h             # 工具函数（编码转换、XML解析）
├── frameQueue.h            # 线程安全队列模板
├── install/                # eXosip2库
│   ├── include/
│   └── lib/
├── MPP/                    # MPP相关库和头文件
│   ├── mpp/
│   ├── osal/
│   └── opencv4-1/
├── build/                  # 编译输出目录
└── test/                   # 测试代码
```

## 🔍 核心模块说明

### 1. GB28181 协议模块 (`gb28181.cc/h`)
- SIP 信令处理（REGISTER、INVITE、MESSAGE、SUBSCRIBE）
- SDP 解析与构造
- 设备注册与心跳保活
- XML 消息处理（Catalog、DeviceControl 等）

### 2. 编码模块 (`decode.cc/h`)
- MPP 硬件编码器初始化
- YUV420 到 H.264 编码
- NALU 分割与处理
- 编码参数配置

### 3. 推流模块 (`push.cc/h`)
- 多线程协调管理
- 编码队列管理
- 推流线程控制
- 队列溢出保护

### 4. RTP/PS 打包模块 (`test.cc/h`)
- PS 流封装（PS头、系统头、PSM、PES头）
- RTP 打包与分片
- NALU 处理
- UDP 发送



