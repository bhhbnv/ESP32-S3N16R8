/*
 * gw_link.h —— ESP32 <-> STM32 串口链路层
 *  - UART1 接 STM32 UART5（PC12/PD2，115200 8N1）
 *  - 收 0x01 传感器 / 0x02 心跳 / 0x03 ACK / 0x04 执行结果 / 0x05 运行模式切换
 *  - 发 0x81 指令（带 ACK 超时重发）/ 0x82 时间同步 / 0x83 配置 / 0x84 心跳应答（含在线与 mode）
 */
#ifndef GW_LINK_H
#define GW_LINK_H

#include <stdint.h>
#include <stdbool.h>

#define GW_RELAY_COUNT        5

#define GW_CMD_SRC_CLOUD      1
#define GW_CMD_SRC_AI         2
#define GW_CMD_SRC_LOCAL      3

/* 与 STM32 侧 result 码一致；4 是本端超时 */
#define GW_RESULT_OK          0
#define GW_RESULT_BAD_CH      1
#define GW_RESULT_FAIL        2
#define GW_RESULT_UNKNOWN     3
#define GW_RESULT_TIMEOUT     4

typedef struct {
    bool     valid;        /* 收到过至少一帧 0x01 */
    uint32_t ts;           /* STM32 侧时间戳（未对时为 0） */
    float    temp;
    float    humi;
    int      soil1, soil2, soil3;
    int      human;        /* 位图 bit0=SR501-1 bit1=SR501-2 */
    int      human1, human2;
    int      relay[GW_RELAY_COUNT]; /* 1=吸合 */
    uint32_t rx_ms;        /* 最近一次收到 0x01 的 millis() */
    /* 心跳（0x02）带来的状态 */
    bool     hb_valid;
    uint8_t  hb_state;
    uint8_t  hb_relay;
    uint32_t hb_uptime;
    char     fw[16];
} gw_sensor_t;

typedef void (*GwSensorCb)(const gw_sensor_t *s);

typedef void (*GwCmdDoneCb)(uint8_t source, const char *cmd_id, const char *cloud_cmdid,
                            bool ok, int result, uint8_t ch, const char *action, int state);

void gw_link_init(void);
void gw_link_poll(void);

void gw_link_set_sensor_cb(GwSensorCb cb);
void gw_link_set_cmd_done_cb(GwCmdDoneCb cb);

bool     gw_link_get_sensor(gw_sensor_t *out);
uint8_t  gw_link_relay_bitmap(void);
bool     gw_link_relay_state(uint8_t ch0based);
uint32_t gw_link_last_rx_ms(void);
bool     gw_link_stm32_alive(void);
uint32_t gw_link_frames_ok(void);
uint32_t gw_link_crc_errors(void);

/* 下发 0x81 执行器指令。cmd_id 唯一字符串（≤63 字符，非法字符会被替换成 '_'）。
 * 返回队列槽位 >=0 成功，-1 失败（队列满/参数非法）。 */
int  gw_link_send_cmd(const char *cmd_id, uint8_t ch, const char *action,
                      uint32_t duration_ms, uint8_t source, const char *cloud_cmdid);
/* 下发 0x83 配置（传 0 表示该字段不改，至少一个 >0） */
bool gw_link_send_config(uint32_t report_ms, uint32_t heartbeat_ms);
/* 立即下发 0x82 时间同步（串口 `ts` 调试命令用，不等 NTP） */
bool gw_link_send_time_sync(uint32_t ts);

#endif /* GW_LINK_H */
