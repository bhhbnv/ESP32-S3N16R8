/*
 * gw_protocol.h —— STM32 <-> ESP32 二进制帧协议（需求文档 7.1 / 7.2）
 *
 * 帧格式：
 *   | 帧头 0xAA 0x55 | ver 0x01 | type 1B | seq 2B(大端) |
 *   | len 2B(大端) | payload N (JSON, N<=1024) | CRC16 2B(小端) |
 *   CRC-16/MODBUS（初值 0xFFFF，多项式 0xA001），覆盖 ver ~ payload。
 *
 * 与 STM32 侧 bsp/BSP_wifi_uart/bsp_wifi_uart.c 的实现完全一致。
 */
#ifndef GW_PROTOCOL_H
#define GW_PROTOCOL_H

#include <stdint.h>
#include <stdbool.h>
#include <cJSON.h>

#define GW_FRAME_HEAD0           0xAAu
#define GW_FRAME_HEAD1           0x55u
#define GW_FRAME_VER             0x01u
#define GW_FRAME_MAX_PAYLOAD     1024u
#define GW_FRAME_OVERHEAD        10u
#define GW_FRAME_MAX_SIZE        (GW_FRAME_MAX_PAYLOAD + GW_FRAME_OVERHEAD)

/* 消息类型（需求文档 7.2；其中 0x05 为本项目扩展，需求文档之外，STM32 屏幕开关切 ESP32 模式用） */
#define GW_MSG_SENSOR            0x01u   /* STM32 -> ESP32 传感器数据 */
#define GW_MSG_HEARTBEAT         0x02u   /* STM32 -> ESP32 心跳/状态 */
#define GW_MSG_ACK               0x03u   /* STM32 -> ESP32 指令应答（ACK/NACK） */
#define GW_MSG_EXEC_RESULT       0x04u   /* STM32 -> ESP32 执行结果 */
#define GW_MSG_MODE_SET          0x05u   /* STM32 -> ESP32 运行模式切换（{"mode":0|1}，0=cloud 1=ai） */
#define GW_MSG_CMD               0x81u   /* ESP32 -> STM32 执行器指令 */
#define GW_MSG_TIME_SYNC         0x82u   /* ESP32 -> STM32 时间同步 */
#define GW_MSG_CONFIG            0x83u   /* ESP32 -> STM32 配置下发 */
#define GW_MSG_HB_ACK            0x84u   /* ESP32 -> STM32 心跳应答 */

uint16_t gw_crc16(const uint8_t *buf, uint16_t len);

/* 组帧：返回整帧长度，失败返回 0 */
uint16_t gw_frame_build(uint8_t type, uint16_t seq, const char *payload,
                        uint8_t *out, uint16_t out_size);

/* 字节流接收状态机：可跨多次 feed 调用，异常字节自动重新找帧头 */
class GwFrameParser {
public:
    typedef void (*FrameCb)(uint8_t type, uint16_t seq, const uint8_t *payload, uint16_t len);

    void reset();
    void feed(const uint8_t *data, uint16_t len, FrameCb cb);

    uint32_t crcErrors() const { return m_crc_errors; }
    uint32_t framesOk() const { return m_frames_ok; }

private:
    enum State {
        ST_HEAD0 = 0, ST_HEAD1, ST_VER, ST_TYPE, ST_SEQ_H, ST_SEQ_L,
        ST_LEN_H, ST_LEN_L, ST_PAYLOAD, ST_CRC_L, ST_CRC_H
    };
    uint8_t  m_state = ST_HEAD0;
    uint8_t  m_buf[6 + GW_FRAME_MAX_PAYLOAD + 1];
    uint16_t m_pos = 0;
    uint16_t m_len = 0;
    uint16_t m_seq = 0;
    uint16_t m_crc = 0;
    uint8_t  m_type = 0;
    uint32_t m_crc_errors = 0;
    uint32_t m_frames_ok = 0;
};

/* ---- cJSON 小工具（gw_cloud / gw_ai 共用） ---- */
/* 从 JSON 值里解析动作："on"/"off"/"toggle"，解析不出返回 NULL。
 * 支持 数字(非0=on) / 布尔 / 字符串 / 对象({"action":...}|{"onoff":...}|{"state":...}) */
const char *gw_action_from_json(const cJSON *v);
/* 取整数字段，成功返回 true */
bool gw_get_int(const cJSON *obj, const char *key, long *out);
/* 取布尔-ish 数字字段（1/0），成功返回 true */
bool gw_get_num(const cJSON *obj, const char *key, double *out);

#endif /* GW_PROTOCOL_H */
