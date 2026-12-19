/*
 * gw_cloud.h —— 新大陆物联网云平台 TCP 接入（《设备接入协议-TCP.doc》）
 *  - 连接 ndp.nlecloud.com:8600，t=1 连接请求 / t=2 响应
 *  - t=3 上报传感器数据（datatype=1,datas={...}）/ t=4 确认
 *  - t=5 命令请求 → 转 0x81 下发 STM32 → t=6 命令响应
 *  - "$#AT#" / "$OK##" 心跳；断网缓存 200 条、重连补传；指令按 cmdid 去重
 */
#ifndef GW_CLOUD_H
#define GW_CLOUD_H

#include <stdbool.h>
#include <stdint.h>

void gw_cloud_init(void);
void gw_cloud_poll(void);
void gw_cloud_on_enable(void);    /* 切到云平台模式：重置退避，尽快重连 */
void gw_cloud_on_disable(void);   /* 切到 AI 模式：立即断开、不再重连 */
bool gw_cloud_is_online(void);
const char *gw_cloud_state_str(void);

#endif /* GW_CLOUD_H */
