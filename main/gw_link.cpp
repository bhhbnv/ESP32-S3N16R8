#include "gw_link.h"
#include "config.h"
#include "gw_log.h"
#include "gw_protocol.h"
#include "gw_cloud.h"
#include "gw_mode.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <cJSON.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_err.h"
#include "driver/uart.h"

/* ---------------- 内部状态 ---------------- */
static GwFrameParser s_parser;
static uint16_t s_tx_seq = LINK_TX_SEQ_START;
static volatile uint32_t s_last_rx_ms = 0;
static GwSensorCb s_sensor_cb = NULL;
static GwCmdDoneCb s_done_cb = NULL;

static gw_sensor_t s_sensor;
static SemaphoreHandle_t s_data_mutex = NULL;
static SemaphoreHandle_t s_cmd_mutex = NULL;

typedef struct {
    bool     used;
    bool     acked;
    uint16_t seq;
    uint8_t  ch;
    char     action[10];
    char     cmd_id[64];
    char     cloud_cmdid[64];
    uint32_t duration_ms;
    uint8_t  source;
    uint32_t sent_ms;
    uint32_t acked_ms;
    uint8_t  retries;
} gw_pending_t;

static gw_pending_t s_pending[LINK_CMD_QUEUE_LEN];

static bool s_time_synced_once = false;
static uint32_t s_last_time_sync_ms = 0;
static bool s_alive_logged = false;

/* ---------------- 小工具 ---------------- */
static uint16_t next_tx_seq(void)
{
    s_tx_seq++;
    if (s_tx_seq == 0) s_tx_seq = 1;
    return s_tx_seq;
}

static uint32_t now_epoch(void)
{
    time_t t = time(NULL);
    return (t > 1700000000) ? (uint32_t)t : 0;
}

/* cmd_id 只保留安全字符，防止逃出 JSON 字符串 */
static void sanitize_id(const char *in, char *out, size_t out_size)
{
    if (out_size == 0) return;
    if (in == NULL) in = "";
    size_t i = 0;
    for (; in[i] != '\0' && i + 1 < out_size; i++) {
        char c = in[i];
        bool ok = (c >= '0' && c <= '9') || (c >= 'a' && c <= 'z') ||
                  (c >= 'A' && c <= 'Z') || c == '-' || c == '_' || c == '.' || c == ':';
        out[i] = ok ? c : '_';
    }
    out[i] = '\0';
}

static uint16_t send_frame(uint8_t type, uint16_t seq, const char *payload)
{
    static uint8_t tx[GW_FRAME_MAX_SIZE];
    uint16_t n = gw_frame_build(type, seq, payload, tx, sizeof(tx));
    if (n == 0) {
        LOG_W("frame build failed type=0x%02X len=%u", type, (unsigned)(payload ? strlen(payload) : 0));
        return 0;
    }
    uart_write_bytes(UART_NUM_1, tx, n);
    return n;
}

static void notify_done(const gw_pending_t *p, bool ok, int result, int state)
{
    LOG_I("cmd done: id=%s src=%u ok=%d result=%d ch=%u action=%s state=%d",
          p->cmd_id, (unsigned)p->source, ok ? 1 : 0, result,
          (unsigned)p->ch, p->action, state);
    if (s_done_cb) s_done_cb(p->source, p->cmd_id, p->cloud_cmdid, ok, result, p->ch, p->action, state);
}

static bool build_cmd_payload(const gw_pending_t *p, char *buf, size_t size)
{
    int n = snprintf(buf, size,
                     "{\"cmd_id\":\"%s\",\"ts\":%lu,\"ch\":%u,\"action\":\"%s\",\"duration_ms\":%lu}",
                     p->cmd_id, (unsigned long)now_epoch(), (unsigned)p->ch,
                     p->action, (unsigned long)p->duration_ms);
    return (n > 0 && (size_t)n < size);
}

static bool send_cmd_frame(const gw_pending_t *p)
{
    char payload[256];
    if (!build_cmd_payload(p, payload, sizeof(payload))) {
        LOG_E("cmd payload too long id=%s", p->cmd_id);
        return false;
    }
    return send_frame(GW_MSG_CMD, p->seq, payload) > 0;
}

/* ---------------- 收到 STM32 帧 ---------------- */
static void update_relay_from_bitmap(uint8_t bitmap)
{
    for (int i = 0; i < GW_RELAY_COUNT; i++) s_sensor.relay[i] = (bitmap >> i) & 1;
}

static void handle_sensor(const uint8_t *payload, uint16_t len)
{
    cJSON *root = cJSON_Parse((const char *)payload);
    if (root == NULL) {
        LOG_W("0x01 bad json len=%u", (unsigned)len);
        return;
    }

    bool first = false;
    xSemaphoreTake(s_data_mutex, portMAX_DELAY);
    first = !s_sensor.valid;
    s_sensor.valid = true;
    s_sensor.rx_ms = millis();

    long v;
    double d;
    if (gw_get_int(root, "ts", &v)) s_sensor.ts = (uint32_t)v;

    const cJSON *sens = cJSON_GetObjectItem(root, "sensors");
    if (cJSON_IsObject(sens)) {
        if (gw_get_num(sens, "temp", &d)) s_sensor.temp = (float)d;
        if (gw_get_num(sens, "humi", &d)) s_sensor.humi = (float)d;
        if (gw_get_int(sens, "soil1", &v)) s_sensor.soil1 = (int)v;
        if (gw_get_int(sens, "soil2", &v)) s_sensor.soil2 = (int)v;
        if (gw_get_int(sens, "soil3", &v)) s_sensor.soil3 = (int)v;
        if (gw_get_int(sens, "human", &v)) s_sensor.human = (int)v;
        if (gw_get_int(sens, "human1", &v)) s_sensor.human1 = (int)v;
        if (gw_get_int(sens, "human2", &v)) s_sensor.human2 = (int)v;
    }
    const cJSON *relay = cJSON_GetObjectItem(root, "relay");
    if (cJSON_IsArray(relay)) {
        int n = cJSON_GetArraySize(relay);
        for (int i = 0; i < GW_RELAY_COUNT && i < n; i++) {
            const cJSON *it = cJSON_GetArrayItem(relay, i);
            if (cJSON_IsNumber(it)) s_sensor.relay[i] = (it->valuedouble != 0.0) ? 1 : 0;
        }
    }
    gw_sensor_t snap = s_sensor;
    xSemaphoreGive(s_data_mutex);
    cJSON_Delete(root);

    LOG_D("0x01 temp=%.1f humi=%.1f soil=%d/%d/%d human=%d relay=%d%d%d%d%d",
          snap.temp, snap.humi, snap.soil1, snap.soil2, snap.soil3, snap.human,
          snap.relay[0], snap.relay[1], snap.relay[2], snap.relay[3], snap.relay[4]);
    if (first) {
        LOG_I("first 0x01 from STM32: temp=%.1f humi=%.1f soil=%d/%d/%d human=%d relay=%d%d%d%d%d",
              snap.temp, snap.humi, snap.soil1, snap.soil2, snap.soil3, snap.human,
              snap.relay[0], snap.relay[1], snap.relay[2], snap.relay[3], snap.relay[4]);
    }

    if (s_sensor_cb) s_sensor_cb(&snap);
}

static void handle_heartbeat(const uint8_t *payload, uint16_t len)
{
    cJSON *root = cJSON_Parse((const char *)payload);
    long v = 0;
    bool first = false;
    char fw_seen[16] = {0};
    unsigned long uptime_seen = 0;
    if (root) {
        xSemaphoreTake(s_data_mutex, portMAX_DELAY);
        first = !s_sensor.hb_valid;
        s_sensor.hb_valid = true;
        if (gw_get_int(root, "state", &v)) s_sensor.hb_state = (uint8_t)v;
        if (gw_get_int(root, "relay", &v)) {
            s_sensor.hb_relay = (uint8_t)v;
            update_relay_from_bitmap((uint8_t)v);
        }
        if (gw_get_int(root, "uptime", &v)) s_sensor.hb_uptime = (uint32_t)v;
        const cJSON *fw = cJSON_GetObjectItem(root, "fw");
        if (cJSON_IsString(fw) && fw->valuestring) {
            strncpy(s_sensor.fw, fw->valuestring, sizeof(s_sensor.fw) - 1);
            s_sensor.fw[sizeof(s_sensor.fw) - 1] = '\0';
        }
        snprintf(fw_seen, sizeof(fw_seen), "%s", s_sensor.fw);
        uptime_seen = (unsigned long)s_sensor.hb_uptime;
        xSemaphoreGive(s_data_mutex);
        cJSON_Delete(root);
        if (first) {
            LOG_I("first 0x02 heartbeat from STM32: fw=%s uptime=%lu s", fw_seen, uptime_seen);
        }
    } else {
        LOG_W("0x02 bad json len=%u", (unsigned)len);
    }

    /* 每条 0x02 都必须回 0x84，否则 STM32 30s 后判链路断开；带 mode 供 STM32 屏幕开关同步 */
    char ack[48];
    snprintf(ack, sizeof(ack), "{\"online\":%d,\"mode\":%d}",
             gw_cloud_is_online() ? 1 : 0, gw_mode_get());
    send_frame(GW_MSG_HB_ACK, next_tx_seq(), ack);
    LOG_D("0x02 heartbeat -> 0x84 %s", ack);
}

/* 在 s_pending 里找槽位（调用者须持有 s_cmd_mutex） */
static int find_pending_by_seq(uint16_t seq)
{
    for (int i = 0; i < LINK_CMD_QUEUE_LEN; i++) {
        if (s_pending[i].used && !s_pending[i].acked && s_pending[i].seq == seq) return i;
    }
    return -1;
}

static int find_pending_by_cmdid(const char *cmd_id)
{
    for (int i = 0; i < LINK_CMD_QUEUE_LEN; i++) {
        if (s_pending[i].used && strcmp(s_pending[i].cmd_id, cmd_id) == 0) return i;
    }
    return -1;
}

/* 收到 0x03 ACK/NACK：按 seq 匹配待执行指令（STM32 的 ACK 沿用 0x81 的 seq）。
 *   result=0 → 标记 acked，等 0x04 执行结果（见 poll_pending 的 2s 超时）；
 *   result≠0 → 直接判失败并通知回调（result 码原样带给云平台）。 */
static void handle_ack(uint16_t seq, const uint8_t *payload, uint16_t len)
{
    cJSON *root = cJSON_Parse((const char *)payload);
    long result = GW_RESULT_UNKNOWN;
    if (root) {
        gw_get_int(root, "result", &result);
        cJSON_Delete(root);
    } else {
        LOG_W("0x03 bad json len=%u", (unsigned)len);
    }

    gw_pending_t copy;
    bool failed = false;
    bool ok_ack = false;
    xSemaphoreTake(s_cmd_mutex, portMAX_DELAY);
    int idx = find_pending_by_seq(seq);
    if (idx >= 0) {
        if (result == 0) {
            s_pending[idx].acked = true;
            s_pending[idx].acked_ms = millis();
            copy = s_pending[idx];
            ok_ack = true;
        } else {
            copy = s_pending[idx];
            s_pending[idx].used = false;
            failed = true;
        }
    }
    xSemaphoreGive(s_cmd_mutex);

    if (idx < 0) {
        LOG_D("0x03 ACK seq=%u result=%ld (no pending: maybe 0x83 config ack)", (unsigned)seq, result);
        return;
    }
    if (failed) {
        LOG_W("0x03 NACK seq=%u id=%s result=%ld", (unsigned)seq, copy.cmd_id, result);
        notify_done(&copy, false, (int)result, -1);
    } else if (ok_ack) {
        LOG_I("0x03 ACK seq=%u id=%s OK, waiting 0x04", (unsigned)seq, copy.cmd_id);
    }
}

/* 收到 0x04 执行结果：按 cmd_id 匹配待执行指令并结束它。
 * state 用来刷新继电器影子状态（ch=0 时 state 是 5 路位图，ch=1~5 时是单路 0/1）。 */
static void handle_exec_result(const uint8_t *payload, uint16_t len)
{
    cJSON *root = cJSON_Parse((const char *)payload);
    if (root == NULL) { LOG_W("0x04 bad json len=%u", (unsigned)len); return; }

    char cmd_id[64] = {0};
    long ch = -1, state = -1, result = 0;
    const cJSON *jc = cJSON_GetObjectItem(root, "cmd_id");
    if (cJSON_IsString(jc) && jc->valuestring) sanitize_id(jc->valuestring, cmd_id, sizeof(cmd_id));
    gw_get_int(root, "ch", &ch);
    gw_get_int(root, "state", &state);
    gw_get_int(root, "result", &result);
    cJSON_Delete(root);

    /* 用执行结果立即刷新继电器影子状态 */
    if (state >= 0) {
        xSemaphoreTake(s_data_mutex, portMAX_DELAY);
        if (ch == 0) update_relay_from_bitmap((uint8_t)state);
        else if (ch >= 1 && ch <= GW_RELAY_COUNT) s_sensor.relay[ch - 1] = (state != 0) ? 1 : 0;
        xSemaphoreGive(s_data_mutex);
    }

    gw_pending_t copy;
    xSemaphoreTake(s_cmd_mutex, portMAX_DELAY);
    int idx = find_pending_by_cmdid(cmd_id);
    if (idx >= 0) {
        copy = s_pending[idx];
        s_pending[idx].used = false;
    }
    xSemaphoreGive(s_cmd_mutex);

    if (idx < 0) {
        LOG_D("0x04 exec result for unknown cmd_id=%s", cmd_id);
        return;
    }
    notify_done(&copy, result == 0, (int)result, (int)state);
}

/* 收到 0x05 运行模式切换：{"mode":0|1}（0=cloud，1=ai）；复用 gw_mode_set（写 NVS、处理云/AI 切换）。
 * 切换成功后立即主动回一条 0x84（payload 与心跳应答一致），STM32 侧据此确认并停止 0x05 超时重发；
 * mode 非法时只打警告、不回包。 */
static void handle_mode_set(const uint8_t *payload, uint16_t len)
{
    cJSON *root = cJSON_Parse((const char *)payload);
    long v = -1;
    if (root == NULL || !gw_get_int(root, "mode", &v) || (v != GW_MODE_CLOUD && v != GW_MODE_AI)) {
        LOG_W("0x05 bad mode payload len=%u", (unsigned)len);
    } else {
        gw_mode_set((int)v);
        LOG_I("0x05 mode set -> %s", gw_mode_name());
        char ack[48];
        snprintf(ack, sizeof(ack), "{\"online\":%d,\"mode\":%d}",
                 gw_cloud_is_online() ? 1 : 0, gw_mode_get());
        send_frame(GW_MSG_HB_ACK, next_tx_seq(), ack);
        LOG_D("0x05 -> 0x84 %s", ack);
    }
    if (root) cJSON_Delete(root);
}

static void on_frame(uint8_t type, uint16_t seq, const uint8_t *payload, uint16_t len)
{
    s_last_rx_ms = millis();
    switch (type) {
    case GW_MSG_SENSOR:      handle_sensor(payload, len); break;
    case GW_MSG_HEARTBEAT:   handle_heartbeat(payload, len); break;
    case GW_MSG_ACK:         handle_ack(seq, payload, len); break;
    case GW_MSG_EXEC_RESULT: handle_exec_result(payload, len); break;
    case GW_MSG_MODE_SET:    handle_mode_set(payload, len); break;
    default:
        LOG_D("rx unknown frame type=0x%02X seq=%u len=%u", type, (unsigned)seq, (unsigned)len);
        break;
    }
}

/* ---------------- 指令超时/重发 ---------------- */
/* 每轮主循环检查待执行槽位（s_pending，受 s_cmd_mutex 保护）：
 *   1) 未 ACK 且距上次发送 ≥ LINK_CMD_ACK_TIMEOUT_MS(1s)：
 *        retries < LINK_CMD_MAX_RETRIES(3) → 按原 seq 重发 0x81；
 *        已重发满 3 次仍无 ACK → 判超时失败，result = GW_RESULT_TIMEOUT(4)。
 *   2) 已 ACK 且距 ACK ≥ LINK_CMD_EXEC_TIMEOUT_MS(2s) 仍没等到 0x04：
 *        按成功结束（ok=true），state 传 -1 表示没拿到执行结果。
 * 发送/回调都在锁外进行，避免持锁发串口或回调进云平台。 */
static void poll_pending(void)
{
    uint32_t now = millis();
    for (int i = 0; i < LINK_CMD_QUEUE_LEN; i++) {
        gw_pending_t copy;
        bool resend = false, fail = false, ok = false;
        int result = 0, state = -1;

        xSemaphoreTake(s_cmd_mutex, portMAX_DELAY);
        gw_pending_t *p = &s_pending[i];
        if (p->used) {
            if (!p->acked && (uint32_t)(now - p->sent_ms) >= LINK_CMD_ACK_TIMEOUT_MS) {
                if (p->retries < LINK_CMD_MAX_RETRIES) {
                    p->retries++;
                    p->sent_ms = now;
                    copy = *p;
                    resend = true;
                } else {
                    copy = *p;
                    p->used = false;
                    fail = true;
                    result = GW_RESULT_TIMEOUT;
                }
            } else if (p->acked && (uint32_t)(now - p->acked_ms) >= LINK_CMD_EXEC_TIMEOUT_MS) {
                copy = *p;
                p->used = false;
                ok = true;
            }
        }
        xSemaphoreGive(s_cmd_mutex);

        if (resend) {
            LOG_W("cmd id=%s no ACK in %ums, resend %u/%u", copy.cmd_id,
                  (unsigned)LINK_CMD_ACK_TIMEOUT_MS, (unsigned)copy.retries, (unsigned)LINK_CMD_MAX_RETRIES);
            send_cmd_frame(&copy);
        }
        if (fail) {
            LOG_E("cmd id=%s timeout after %u retries", copy.cmd_id, (unsigned)copy.retries);
            notify_done(&copy, false, result, -1);
        }
        if (ok) {
            notify_done(&copy, true, 0, state);
        }
    }
}

/* ---------------- 时间同步 ---------------- */
static void poll_time_sync(void)
{
    time_t now = time(NULL);
    if (now < 1700000000) return;   /* NTP 尚未对时成功 */
    uint32_t ms = millis();
    if (s_time_synced_once && (uint32_t)(ms - s_last_time_sync_ms) < LINK_TIME_SYNC_PERIOD_MS) return;

    gw_link_send_time_sync((uint32_t)now);
}

/* 链路从断开变在线 / 在线变超时各打一条 INFO，方便联调时在 monitor 里看 */
static void poll_link_state_log(void)
{
    bool alive = gw_link_stm32_alive();
    if (alive == s_alive_logged) return;
    if (alive) {
        LOG_I("STM32 link UP: frames_ok=%lu crc_err=%lu",
              (unsigned long)s_parser.framesOk(), (unsigned long)s_parser.crcErrors());
    } else {
        LOG_W("STM32 link DOWN: no frame for %lu ms", (unsigned long)LINK_STM32_TIMEOUT_MS);
    }
    s_alive_logged = alive;
}

/* ---------------- 对外接口 ---------------- */

/* 初始化 UART1 与链路状态。
 * 锁与线程约定（注意 app_main 主循环是唯一调用 gw_link_poll 的任务）：
 *   s_data_mutex —— 保护 s_sensor（传感器快照 + 继电器影子状态），AI 任务在 core 0 也会读；
 *   s_cmd_mutex  —— 保护 s_pending（待执行指令表）与 s_tx_seq；取锁后先拷贝出局部副本再释放锁。 */
void gw_link_init(void)
{
    if (s_data_mutex == NULL) s_data_mutex = xSemaphoreCreateMutex();
    if (s_cmd_mutex == NULL)  s_cmd_mutex  = xSemaphoreCreateMutex();

    memset(&s_sensor, 0, sizeof(s_sensor));
    memset(s_pending, 0, sizeof(s_pending));
    s_parser.reset();
    s_tx_seq = LINK_TX_SEQ_START;
    s_last_rx_ms = 0;
    s_time_synced_once = false;
    s_alive_logged = false;

    uart_config_t ucfg = {};
    ucfg.baud_rate = STM32_UART_BAUD;
    ucfg.data_bits = UART_DATA_8_BITS;
    ucfg.parity = UART_PARITY_DISABLE;
    ucfg.stop_bits = UART_STOP_BITS_1;
    ucfg.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    ucfg.source_clk = UART_SCLK_DEFAULT;

    ESP_ERROR_CHECK(uart_driver_install(UART_NUM_1, STM32_UART_RX_BUF, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(UART_NUM_1, &ucfg));
    ESP_ERROR_CHECK(uart_set_pin(UART_NUM_1, STM32_UART_TX_PIN, STM32_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    LOG_I("STM32 UART1 ready: RX=GPIO%d TX=GPIO%d %u 8N1", STM32_UART_RX_PIN, STM32_UART_TX_PIN,
          (unsigned)STM32_UART_BAUD);
}

void gw_link_poll(void)
{
    /* 非阻塞读串口（IDF 驱动缓冲区里有多少读多少） */
    uint8_t buf[256];
    size_t avail = 0;
    uart_get_buffered_data_len(UART_NUM_1, &avail);
    int count = 0;
    if (avail > 0) {
        int want = (avail > sizeof(buf)) ? (int)sizeof(buf) : (int)avail;
        count = uart_read_bytes(UART_NUM_1, buf, (uint32_t)want, 0);
        if (count < 0) count = 0;
    }
    if (count > 0) s_parser.feed(buf, (uint16_t)count, on_frame);

    poll_pending();
    poll_time_sync();
    poll_link_state_log();
}

void gw_link_set_sensor_cb(GwSensorCb cb) { s_sensor_cb = cb; }
void gw_link_set_cmd_done_cb(GwCmdDoneCb cb) { s_done_cb = cb; }

bool gw_link_get_sensor(gw_sensor_t *out)
{
    if (out == NULL) return false;
    xSemaphoreTake(s_data_mutex, portMAX_DELAY);
    *out = s_sensor;
    xSemaphoreGive(s_data_mutex);
    return out->valid;
}

uint8_t gw_link_relay_bitmap(void)
{
    uint8_t mask = 0;
    xSemaphoreTake(s_data_mutex, portMAX_DELAY);
    for (int i = 0; i < GW_RELAY_COUNT; i++) {
        if (s_sensor.relay[i]) mask |= (uint8_t)(1u << i);
    }
    xSemaphoreGive(s_data_mutex);
    return mask;
}

bool gw_link_relay_state(uint8_t ch0based)
{
    if (ch0based >= GW_RELAY_COUNT) return false;
    xSemaphoreTake(s_data_mutex, portMAX_DELAY);
    bool on = s_sensor.relay[ch0based] != 0;
    xSemaphoreGive(s_data_mutex);
    return on;
}

uint32_t gw_link_last_rx_ms(void) { return s_last_rx_ms; }

uint32_t gw_link_frames_ok(void) { return s_parser.framesOk(); }
uint32_t gw_link_crc_errors(void) { return s_parser.crcErrors(); }

bool gw_link_stm32_alive(void)
{
    if (s_last_rx_ms == 0) return false;
    return (uint32_t)(millis() - s_last_rx_ms) <= LINK_STM32_TIMEOUT_MS;
}

/* 0x81 只接受 on / off / toggle 三种动作（与 STM32 app_downlink.c 的白名单一致） */
static bool action_valid(const char *action)
{
    return action != NULL &&
           (strcmp(action, "on") == 0 || strcmp(action, "off") == 0 || strcmp(action, "toggle") == 0);
}

/* 下发 0x81 指令：找空槽 → 分配 seq → 立即发帧；等 ACK/重发/超时由 poll_pending 处理。
 * ch 0 = 全部继电器，1~5 = 单路；cmd_id 会做字符清洗（sanitize_id）。 */
int gw_link_send_cmd(const char *cmd_id, uint8_t ch, const char *action,
                     uint32_t duration_ms, uint8_t source, const char *cloud_cmdid)
{
    if (!action_valid(action)) return -1;
    if (ch > GW_RELAY_COUNT) return -1;

    int idx = -1;
    gw_pending_t copy;
    xSemaphoreTake(s_cmd_mutex, portMAX_DELAY);
    for (int i = 0; i < LINK_CMD_QUEUE_LEN; i++) {
        if (!s_pending[i].used) { idx = i; break; }
    }
    if (idx >= 0) {
        gw_pending_t *p = &s_pending[idx];
        memset(p, 0, sizeof(*p));
        p->used = true;
        p->acked = false;
        p->seq = next_tx_seq();
        p->ch = ch;
        snprintf(p->action, sizeof(p->action), "%s", action);
        sanitize_id(cmd_id, p->cmd_id, sizeof(p->cmd_id));
        sanitize_id(cloud_cmdid ? cloud_cmdid : "", p->cloud_cmdid, sizeof(p->cloud_cmdid));
        p->duration_ms = duration_ms;
        p->source = source;
        p->sent_ms = millis();
        p->retries = 0;
        copy = *p;
    }
    xSemaphoreGive(s_cmd_mutex);

    if (idx < 0) {
        LOG_W("cmd queue full, drop id=%s", cmd_id ? cmd_id : "?");
        return -1;
    }
    if (!send_cmd_frame(&copy)) {
        xSemaphoreTake(s_cmd_mutex, portMAX_DELAY);
        s_pending[idx].used = false;
        xSemaphoreGive(s_cmd_mutex);
        return -1;
    }
    LOG_I("0x81 -> STM32 id=%s seq=%u ch=%u action=%s duration=%lu src=%u",
          copy.cmd_id, (unsigned)copy.seq, (unsigned)ch, copy.action,
          (unsigned long)duration_ms, (unsigned)source);
    return idx;
}

bool gw_link_send_config(uint32_t report_ms, uint32_t heartbeat_ms)
{
    char payload[96];
    int n;
    if (report_ms > 0 && heartbeat_ms > 0) {
        n = snprintf(payload, sizeof(payload), "{\"report_ms\":%lu,\"heartbeat_ms\":%lu}",
                     (unsigned long)report_ms, (unsigned long)heartbeat_ms);
    } else if (report_ms > 0) {
        n = snprintf(payload, sizeof(payload), "{\"report_ms\":%lu}", (unsigned long)report_ms);
    } else if (heartbeat_ms > 0) {
        n = snprintf(payload, sizeof(payload), "{\"heartbeat_ms\":%lu}", (unsigned long)heartbeat_ms);
    } else {
        return false;
    }
    if (n <= 0 || (size_t)n >= sizeof(payload)) return false;
    LOG_I("0x83 config -> STM32 %s", payload);
    return send_frame(GW_MSG_CONFIG, next_tx_seq(), payload) > 0;
}

bool gw_link_send_time_sync(uint32_t ts)
{
    if (ts == 0) return false;
    char payload[48];
    snprintf(payload, sizeof(payload), "{\"ts\":%lu}", (unsigned long)ts);
    if (send_frame(GW_MSG_TIME_SYNC, next_tx_seq(), payload) == 0) return false;
    s_last_time_sync_ms = millis();
    s_time_synced_once = true;
    LOG_I("0x82 time sync -> STM32 ts=%lu", (unsigned long)ts);
    return true;
}
