/**
 * @file push.h
 * @brief GB28181 推流模块接口
 *
 * 提供 GB28181 国标视频监控协议的推流功能:
 * - pushToGB28181(): 启动 SIP 信令线程，处理注册/INVITE/BYE 等 SIP 消息
 * - set_Mat(): 将解码后的 BGR 帧送入编码队列，供编码线程消费
 */

#ifndef _PUSH_H
#define _PUSH_H
#include <opencv2/opencv.hpp>

/**
 * @brief 启动 GB28181 推流服务
 * 内部会创建 SIP 信令线程，处理设备注册、通道目录上报、INVITE 接听等
 * @return 0 成功
 */
int pushToGB28181();

/**
 * @brief 将 BGR 帧推入编码队列 (matData)
 * 解码线程完成姿态检测和骨架绘制后调用此函数
 * @param img BGR 格式图像帧
 * @return 0 成功, -1 队列已满或已关闭
 */
int set_Mat(cv::Mat &img);
#endif

