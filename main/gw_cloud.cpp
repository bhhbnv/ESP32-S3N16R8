/*
 * gw_cloud.cpp —— 新大陆物联网云平台 TCP 接入（《设备接入协议-TCP.doc》）
 *
 * 职责：连平台（t=1 连接 / t=2 响应）、上报传感器数据（t=3 / t=4）、
 *       收平台命令并转 0x81 下发 STM32（t=5 → t=6）、心跳 $#AT#/$OK##、
 *       断网缓存 200 条（PSRAM）重连补传、cmdid 去重。
 *
 * 状态机（s_state）：
 *   CLOUD_ST_DISCONNECTED --sock_open+发送 t=1--> CLOUD_ST_AUTH_WAIT
 *   CLOUD_ST_AUTH_WAIT    --收到 t=2 status=0-->  CLOUD_ST_ONLINE
 *   任何一步失败/超时/断网 → cloud_disconnect() 回到 DISCONNECTED，按指数退避重连。
 *
 * 数据流：
 *   STM32 0x01 帧 → gw_link 回调 on_sensor() → cache_push() 进环形缓存
 *   主循环 gw_cloud_poll() → ONLINE 时从缓存最旧一条发 t=3 → 有变化再进缓存
 *   平台 t=5 命令 → handle_cmd_req() → gw_link_send_cmd() 下发 0x81
 *   gw_link 完成回调 on_cmd_done() → send_cmd_resp() 回 t=6
 *
 * 本文件的静态状态（只有主循环任务访问，不加锁）：
 *   s_sock/s_state/s_backoff_ms/s_next_retry_ms/s_conn_ms/s_last_ping_ms/s_last_push_ms/s_msgid
 *   s_cache*（断网缓存）、s_dedup_ids/s_dedup_head（cmdid 去重环）、s_rx/s_rx_len（收包缓冲）
 */
#include "gw_cloud.h"
#include "config.h"
#include "gw_log.h"
#include "gw_protocol.h"
#include "gw_link.h"
#include "gw_ai.h"
#include "gw_mode.h"
#include "gw_wifi.h"
#include "gw_sha256.h"

#include <time.h>
#include <string.h>
#include <strings.h>
#include <stdlib.h>
#include <stdio.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <netdb.h>
#include <cJSON.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_heap_caps.h"

/* ---------------- 状态 ---------------- */
#define CLOUD_ST_DISCONNECTED 0
#define CLOUD_ST_AUTH_WAIT    1
#define CLOUD_ST_ONLINE       2

static int      s_sock = -1;          /* TCP socket（非阻塞） */
static uint8_t  s_state = CLOUD_ST_DISCONNECTED;
static uint32_t s_backoff_ms = CLOUD_RECONNECT_MIN_MS;
static uint32_t s_next_retry_ms = 0;
static uint32_t s_conn_ms = 0;
static uint32_t s_last_ping_ms = 0;
static uint32_t s_last_push_ms = 0;
static uint32_t s_msgid = 0;

static void cloud_disconnect(const char *why);

/* ---------------- TCP 收发（lwIP BSD sockets，非阻塞） ---------------- */
static void sock_close(void)
{
    if (s_sock >= 0) {
        close(s_sock);
        s_sock = -1;
    }
}

/* 带超时的连接（非阻塞 connect + select），成功返回 true */
static bool sock_open(void)
{
    char port[8];
    snprintf(port, sizeof(port), "%d", CLOUD_PORT);

    struct addrinfo hints;
    memset(&hints, 0, sizeof(hints));
    hints.ai_family = AF_INET;
    hints.ai_socktype = SOCK_STREAM;
    struct addrinfo *res = NULL;
    int gai = getaddrinfo(CLOUD_HOST, port, &hints, &res);
    if (gai != 0 || res == NULL) {
        LOG_W("cloud dns failed (%s): %d", CLOUD_HOST, gai);
        if (res) freeaddrinfo(res);
        return false;
    }

    int fd = socket(res->ai_family, res->ai_socktype, res->ai_protocol);
    if (fd < 0) {
        freeaddrinfo(res);
        LOG_W("cloud socket() failed errno=%d", errno);
        return false;
    }

    int flags = fcntl(fd, F_GETFL, 0);
    fcntl(fd, F_SETFL, flags | O_NONBLOCK);

    int rc = connect(fd, res->ai_addr, res->ai_addrlen);
    freeaddrinfo(res);
    if (rc < 0 && errno != EINPROGRESS) {
        LOG_W("cloud connect() failed errno=%d", errno);
        close(fd);
        return false;
    }
    if (rc < 0) {
        fd_set wfds;
        FD_ZERO(&wfds);
        FD_SET(fd, &wfds);
        struct timeval tv;
        tv.tv_sec = 3;
        tv.tv_usec = 0;
        int sel = select(fd + 1, NULL, &wfds, NULL, &tv);
        if (sel <= 0) {
            LOG_W("cloud tcp connect timeout");
            close(fd);
            return false;
        }
        int soerr = 0;
        socklen_t sl = sizeof(soerr);
        getsockopt(fd, SOL_SOCKET, SO_ERROR, &soerr, &sl);
        if (soerr != 0) {
            LOG_W("cloud connect failed errno=%d", soerr);
            close(fd);
            return false;
        }
    }

    int one = 1;
    setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof(one));
    s_sock = fd;
    return true;
}

/* 发送整段数据：成功返回发送字节数，失败返回 -1 */
static int sock_send(const char *data, size_t len)
{
    if (s_sock < 0) return -1;
    size_t sent = 0;
    uint32_t start = millis();
    while (sent < len) {
        int n = send(s_sock, data + sent, len - sent, 0);
        if (n > 0) { sent += (size_t)n; continue; }
        if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
            if ((uint32_t)(millis() - start) > 2000) return -1;
            vTaskDelay(pdMS_TO_TICKS(2));
            continue;
        }
        return -1;
    }
    return (int)sent;
}

/* ---------------- 断网缓存（环形缓冲，优先放 PSRAM） ---------------- */
static char *s_cache = NULL;
static int   s_cache_head = 0;    /* 下一个写入位置 */
static int   s_cache_count = 0;

static bool psram_ok(void)
{
    return heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0;
}

static void cache_init(void)
{
    size_t bytes = (size_t)OFFLINE_CACHE_MAX * OFFLINE_CACHE_ITEM_LEN;
    s_cache = psram_ok() ? (char *)heap_caps_malloc(bytes, MALLOC_CAP_SPIRAM) : (char *)malloc(bytes);
    if (s_cache == NULL) LOG_E("offline cache alloc failed (%u bytes)", (unsigned)bytes);
    else LOG_I("offline cache ready: %d x %d bytes in %s", OFFLINE_CACHE_MAX,
               OFFLINE_CACHE_ITEM_LEN, psram_ok() ? "PSRAM" : "heap");
    s_cache_head = 0;
    s_cache_count = 0;
}

static void cache_push(const char *datas)
{
    if (s_cache == NULL) return;
    char *slot = s_cache + (size_t)s_cache_head * OFFLINE_CACHE_ITEM_LEN;
    strncpy(slot, datas, OFFLINE_CACHE_ITEM_LEN - 1);
    slot[OFFLINE_CACHE_ITEM_LEN - 1] = '\0';
    s_cache_head = (s_cache_head + 1) % OFFLINE_CACHE_MAX;
    if (s_cache_count < OFFLINE_CACHE_MAX) {
        s_cache_count++;
    } else {
        LOG_W("offline cache full, oldest entry dropped");
    }
}

static const char *cache_peek(void)
{
    if (s_cache == NULL || s_cache_count <= 0) return NULL;
    int idx = (s_cache_head - s_cache_count + OFFLINE_CACHE_MAX) % OFFLINE_CACHE_MAX;
    return s_cache + (size_t)idx * OFFLINE_CACHE_ITEM_LEN;
}

static void cache_pop(void)
{
    if (s_cache_count > 0) s_cache_count--;
}

/* ---------------- 工具 ---------------- */
static void json_escape(const char *in, char *out, size_t out_size)
{
    if (out_size == 0) return;
    if (in == NULL) in = "";
    size_t o = 0;
    for (size_t i = 0; in[i] != '\0' && o + 2 < out_size; i++) {
        char c = in[i];
        if (c == '"' || c == '\\') { out[o++] = '\\'; out[o++] = c; }
        else if (c == '\n') { out[o++] = '\\'; out[o++] = 'n'; }
        else if (c == '\r') { out[o++] = '\\'; out[o++] = 'r'; }
        else if ((unsigned char)c < 0x20) { out[o++] = '_'; }
        else out[o++] = c;
    }
    out[o] = '\0';
}

/* 自带 SHA-256 已移到 gw_sha256.cpp/.h（安全鉴权用，仅 CLOUD_AUTH_MODE=1 时编译） */

static void build_cloud_key(char *out, size_t sz)
{
#if CLOUD_AUTH_MODE == 1
    time_t now = time(NULL);
    if (CLOUD_PROJECT_ID[0] != '\0' && now > 1700000000) {
        char ts[24];
        snprintf(ts, sizeof(ts), "%lu", (unsigned long)((uint32_t)now + CLOUD_TOKEN_TTL_S));
        char raw[320];
        snprintf(raw, sizeof(raw), "%s%s%s%s%s", CLOUD_DEVICE, CLOUD_PROJECT_ID, "sha256",
                 ts, CLOUD_KEY);
        char sign[65];
        gw_sha256_hex(raw, sign, sizeof(sign));
        snprintf(out, sz, "%s&%s&sha256&%s&%s", CLOUD_DEVICE, CLOUD_PROJECT_ID, ts, sign);
        return;
    }
    LOG_W("secure auth needs NTP time + CLOUD_PROJECT_ID, fallback to plain key");
#endif
    snprintf(out, sz, "%s", CLOUD_KEY);
}

/* ---------------- 指令去重（FR-E-07） ---------------- */
#define DEDUP_RING 16
static char s_dedup_ids[DEDUP_RING][64];
static int  s_dedup_head = 0;

static bool dedup_seen(const char *id)
{
    if (id == NULL || id[0] == '\0') return false;
    for (int i = 0; i < DEDUP_RING; i++) {
        if (s_dedup_ids[i][0] != '\0' && strcmp(s_dedup_ids[i], id) == 0) return true;
    }
    return false;
}

static void dedup_add(const char *id)
{
    if (id == NULL || id[0] == '\0') return;
    strncpy(s_dedup_ids[s_dedup_head], id, sizeof(s_dedup_ids[0]) - 1);
    s_dedup_ids[s_dedup_head][sizeof(s_dedup_ids[0]) - 1] = '\0';
    s_dedup_head = (s_dedup_head + 1) % DEDUP_RING;
}

/* ---------------- 数据上报 ---------------- */
/* 把传感器快照拼成平台 t=3 的 datas JSON：只发平台设备上存在的 12 个数据点
 * （7 个传感器 + 5 个继电器状态点，标识见 config.h 的 DP_* 映射；
 *  平台当前把它们都当传感器存值，不能当执行器下发）。 */
static void sensor_to_datas(const gw_sensor_t *s, char *out, size_t size)
{
    snprintf(out, size,
             "{\"%s\":%.1f,\"%s\":%.1f,\"%s\":%d,\"%s\":%d,\"%s\":%d,"
             "\"%s\":%d,\"%s\":%d,"
             "\"%s\":%d,\"%s\":%d,\"%s\":%d,\"%s\":%d,\"%s\":%d}",
             DP_TEMP, s->temp, DP_HUMI, s->humi,
             DP_SOIL1, s->soil1, DP_SOIL2, s->soil2, DP_SOIL3, s->soil3,
             DP_HUMAN1, s->human1, DP_HUMAN2, s->human2,
             DP_RELAY_CH1, s->relay[0], DP_RELAY_CH2, s->relay[1],
             DP_RELAY_CH3, s->relay[2], DP_RELAY_CH4, s->relay[3],
             DP_RELAY_CH5, s->relay[4]);
}

/* 每收到一帧 STM32 0x01 传感器数据：进缓存，联网时由 poll 按顺序发出。
 * AI 模式不连云、缓存没人消费，就不必进缓存（否则满 200 条后每帧都打警告刷屏日志）。 */
static void on_sensor(const gw_sensor_t *s)
{
    if (!gw_mode_is_cloud()) return;
    char datas[OFFLINE_CACHE_ITEM_LEN];
    sensor_to_datas(s, datas, sizeof(datas));
    cache_push(datas);
}

static bool send_push(const char *datas)
{
    char msg[OFFLINE_CACHE_ITEM_LEN + 96];
    s_msgid++;
    int n = snprintf(msg, sizeof(msg),
                     "{\"t\":3,\"datatype\":1,\"datas\":%s,\"msgid\":%lu}",
                     datas, (unsigned long)s_msgid);
    if (n <= 0 || (size_t)n >= sizeof(msg)) {
        LOG_W("push msg too long (%d)", n);
        s_msgid--;
        return true;    /* 丢弃该条，不算连接失败 */
    }
    int w = sock_send(msg, (size_t)n);
    if (w != n) {
        LOG_W("push write failed (%d/%d)", w, n);
        return false;
    }
    LOG_I("cloud PUSH msgid=%lu %s", (unsigned long)s_msgid, datas);
    return true;
}

/* ---------------- 命令响应 t=6 ---------------- */
static void send_cmd_resp(const char *cmdid, int status, const char *data_json)
{
    if (s_state != CLOUD_ST_ONLINE) return;
    char esc[128];
    json_escape(cmdid, esc, sizeof(esc));
    char buf[384];
    int n;
    if (data_json && data_json[0]) {
        n = snprintf(buf, sizeof(buf),
                     "{\"t\":6,\"cmdid\":\"%s\",\"status\":%d,\"data\":%s}", esc, status, data_json);
    } else {
        n = snprintf(buf, sizeof(buf), "{\"t\":6,\"cmdid\":\"%s\",\"status\":%d}", esc, status);
    }
    if (n > 0 && (size_t)n < sizeof(buf)) {
        sock_send(buf, (size_t)n);
        LOG_I("cloud CMD_RESP cmdid=%s status=%d %s", esc, status, data_json ? data_json : "");
    }
}

/* gw_link 在指令真正执行完（ACK/超时）后回调：给云命令回 t=6，AI 指令只写日志。
 * t=6 的 status 映射：STM32 执行成功（ok）→ 0，失败或超时 → 1；
 * data 里带链路层原始 result 码（0 成功 / 1 通道非法 / 2 失败 / 3 未知 / 4 超时）。 */
static void on_cmd_done(uint8_t source, const char *cmd_id, const char *cloud_cmdid,
                        bool ok, int result, uint8_t ch, const char *action, int state)
{
    if (source != GW_CMD_SRC_CLOUD || cloud_cmdid == NULL || cloud_cmdid[0] == '\0') {
        if (source == GW_CMD_SRC_AI) {
            LOG_I("AI cmd %s -> ok=%d result=%d ch=%u state=%d", cmd_id, ok ? 1 : 0,
                  result, (unsigned)ch, state);
        }
        return;
    }
    char data[192];
    snprintf(data, sizeof(data),
             "{\"result\":%d,\"ch\":%u,\"action\":\"%s\",\"state\":%d}",
             result, (unsigned)ch, action, state);
    send_cmd_resp(cloud_cmdid, ok ? 0 : 1, data);
}

/* ---------------- 云端命令 t=5 ---------------- */
static const char *const k_relay_tags[GW_RELAY_COUNT] = {
    DP_RELAY_CH1, DP_RELAY_CH2, DP_RELAY_CH3, DP_RELAY_CH4, DP_RELAY_CH5
};

/* apitag 是否 AI 触发标记（ai / ai_ask / ai_trigger） */
static bool tag_is_ai(const char *tag)
{
    return tag && (strcasecmp(tag, CLOUD_TAG_AI) == 0 || strcasecmp(tag, "ai_ask") == 0 ||
                   strcasecmp(tag, "ai_trigger") == 0);
}

/* apitag = ai：请求 AI 立即分析一次，回成功 */
static void handle_ai_cmd(const char *cmdid)
{
    gw_ai_request_now();
    send_cmd_resp(cmdid, 0, "{\"ai\":1}");
}

/* apitag = config：data 里取 report_ms / heartbeat_ms，转 0x83 下发 STM32。
 * data 可以是 JSON 对象，也可以是 JSON 文本字符串（平台字符型执行器下发的是字符串）。 */
static void handle_config_cmd(const char *cmdid, const cJSON *data)
{
    long r = 0, h = 0;
    cJSON *parsed = NULL;
    const cJSON *obj = data;
    if (cJSON_IsString(data) && data->valuestring) {
        parsed = cJSON_Parse(data->valuestring);
        obj = parsed;
    }
    if (cJSON_IsObject(obj)) {
        gw_get_int(obj, "report_ms", &r);
        gw_get_int(obj, "heartbeat_ms", &h);
    }
    if (parsed) cJSON_Delete(parsed);
    if (r > 0 || h > 0) {
        gw_link_send_config(r > 0 ? (uint32_t)r : 0, h > 0 ? (uint32_t)h : 0);
        send_cmd_resp(cmdid, 0, "{\"config\":1}");
    } else {
        send_cmd_resp(cmdid, 1, "{\"error\":\"bad config\"}");
    }
}

/* apitag = relay_state（data 为位图数字）：逐路与当前状态比较，只对变化的通道下发 0x81 */
static void handle_relay_state_cmd(const char *cmdid, const cJSON *data)
{
    int bm = (int)data->valuedouble;
    int queued = 0;
    for (int i = 0; i < GW_RELAY_COUNT; i++) {
        int want = (bm >> i) & 1;
        if ((int)gw_link_relay_state((uint8_t)i) == want) continue;
        char subid[80];
        snprintf(subid, sizeof(subid), "%s-ch%d", cmdid, i + 1);
        if (gw_link_send_cmd(subid, (uint8_t)(i + 1), want ? "on" : "off", 0,
                             GW_CMD_SRC_LOCAL, NULL) >= 0) queued++;
    }
    dedup_add(cmdid);
    char resp[48];
    snprintf(resp, sizeof(resp), "{\"queued\":%d}", queued);
    send_cmd_resp(cmdid, 0, resp);
}

/* 解析单路/全部继电器命令：apitag = relay1~5 或 relay_all/relay，或 data 对象里带 ch/channel。
 * 返回 true 表示 ch / action 合法；duration_ms 超出范围时按 GW_CMD_DURATION_MAX_MS 限幅。 */
static bool parse_relay_cmd(const char *tag, const cJSON *data,
                            int *ch, const char **action, uint32_t *duration)
{
    *ch = -1;
    *action = NULL;
    *duration = 0;

    if (tag) {
        for (int i = 0; i < GW_RELAY_COUNT; i++) {
            if (strcasecmp(tag, k_relay_tags[i]) == 0) { *ch = i + 1; break; }
        }
        if (*ch < 0 && (strcasecmp(tag, DP_RELAY_ALL) == 0 || strcasecmp(tag, "relay") == 0)) *ch = 0;
    }
    if (*ch >= 0) {
        *action = gw_action_from_json(data);
    } else if (cJSON_IsObject(data)) {
        long v = 0;
        if (gw_get_int(data, "ch", &v) || gw_get_int(data, "channel", &v)) *ch = (int)v;
        *action = gw_action_from_json(data);
    }

    if (cJSON_IsObject(data)) {
        long d = 0;
        if (gw_get_int(data, "duration_ms", &d) || gw_get_int(data, "duration", &d)) {
            if (d < 0) d = 0;
            if (d > GW_CMD_DURATION_MAX_MS) d = GW_CMD_DURATION_MAX_MS;
            *duration = (uint32_t)d;
        }
    }
    return (*ch >= 0 && *ch <= GW_RELAY_COUNT && *action != NULL);
}

/* 平台命令 t=5 入口：去重 → 按 apitag 分派 → 继电器指令走 0x81 队列 */
static void handle_cmd_req(cJSON *root)
{
    char cmdid[64] = {0};
    const cJSON *jc = cJSON_GetObjectItem(root, "cmdid");
    if (cJSON_IsString(jc) && jc->valuestring) {
        snprintf(cmdid, sizeof(cmdid), "%s", jc->valuestring);
    } else if (cJSON_IsNumber(jc)) {
        snprintf(cmdid, sizeof(cmdid), "%.0f", jc->valuedouble);
    }
    if (cmdid[0] == '\0') snprintf(cmdid, sizeof(cmdid), "cloud-%lu", (unsigned long)millis());

    const cJSON *jtag = cJSON_GetObjectItem(root, "apitag");
    const char *tag = (cJSON_IsString(jtag) && jtag->valuestring) ? jtag->valuestring : NULL;
    const cJSON *data = cJSON_GetObjectItem(root, "data");

    LOG_I("cloud CMD_REQ cmdid=%s apitag=%s", cmdid, tag ? tag : "(none)");

    /* FR-E-07：同一条指令只执行一次 */
    if (dedup_seen(cmdid)) {
        LOG_W("duplicate cloud cmd cmdid=%s ignored", cmdid);
        send_cmd_resp(cmdid, 0, "{\"duplicated\":1}");
        return;
    }

    if (tag_is_ai(tag)) { handle_ai_cmd(cmdid); return; }
    if (tag && strcasecmp(tag, CLOUD_TAG_CONFIG) == 0) { handle_config_cmd(cmdid, data); return; }
    if (tag && strcasecmp(tag, DP_RELAY_STATE) == 0 && cJSON_IsNumber(data)) {
        handle_relay_state_cmd(cmdid, data);
        return;
    }

    int ch = -1;
    const char *action = NULL;
    uint32_t duration = 0;
    if (!parse_relay_cmd(tag, data, &ch, &action, &duration)) {
        LOG_W("cloud cmd invalid: ch=%d action=%s", ch, action ? action : "null");
        send_cmd_resp(cmdid, 1, "{\"error\":\"bad command\"}");
        return;
    }

    if (gw_link_send_cmd(cmdid, (uint8_t)ch, action, duration, GW_CMD_SRC_CLOUD, cmdid) < 0) {
        send_cmd_resp(cmdid, 1, "{\"error\":\"busy\"}");
        return;
    }
    dedup_add(cmdid);
}

/* ---------------- 收包解析 ---------------- */
static char   s_rx[2048];
static size_t s_rx_len = 0;

static void rx_drop(size_t n)
{
    if (n >= s_rx_len) { s_rx_len = 0; return; }
    memmove(s_rx, s_rx + n, s_rx_len - n);
    s_rx_len -= n;
}

static void handle_cloud_json(const char *json)
{
    cJSON *root = cJSON_Parse(json);
    if (root == NULL) { LOG_W("cloud bad json: %.80s", json); return; }

    long t = -1, status = 0, msgid = 0;
    gw_get_int(root, "t", &t);

    switch (t) {
    case 2: /* CONN_RESP */
        gw_get_int(root, "status", &status);
        if (status == 0) {
            s_state = CLOUD_ST_ONLINE;
            s_backoff_ms = CLOUD_RECONNECT_MIN_MS;
            s_last_ping_ms = millis();
            LOG_I("cloud ONLINE (auth ok, device=%s)", CLOUD_DEVICE);
        } else {
            LOG_E("cloud auth failed status=%ld", status);
            cloud_disconnect("auth failed");
        }
        break;

    case 4: /* PUSH_ACK */
        gw_get_int(root, "status", &status);
        gw_get_int(root, "msgid", &msgid);
        if (status == 0) LOG_D("cloud push ack msgid=%ld", msgid);
        else LOG_W("cloud push FAILED msgid=%ld status=%ld", msgid, status);
        break;

    case 5: /* CMD_REQ */
        handle_cmd_req(root);
        break;

    case 8: /* PING_RESP */
        LOG_D("cloud ping resp");
        break;

    default:
        LOG_D("cloud rx t=%ld: %.80s", t, json);
        break;
    }
    cJSON_Delete(root);
}

/* parse_rx：从 s_rx 缓冲里切出平台报文（$...$OK## 心跳响应 / 完整的 {...} JSON 对象）并分派。
 * 缓冲边界（s_rx[2048]）：
 *   - 数据不够切出一条完整报文就 return，等 cloud_read 再读；不完整的数据留在缓冲里。
 *   - 缓冲快满（剩 <8 B）还切不出完整报文，丢弃最旧 1 字节重新找起点（防止死等卡死）。
 *   - 无法识别的字节同样逐字节丢弃。 */
static void parse_rx(void)
{
    while (s_rx_len > 0) {
        /* 跳过空白 */
        size_t skip = 0;
        while (skip < s_rx_len && (s_rx[skip] == '\r' || s_rx[skip] == '\n' ||
                                   s_rx[skip] == ' ' || s_rx[skip] == '\t')) skip++;
        if (skip > 0) { rx_drop(skip); continue; }

        if (s_rx[0] == '$') {
            /* 心跳响应 "$OK##" */
            char *pos = NULL;
            for (size_t i = 0; i + 5 <= s_rx_len; i++) {
                if (memcmp(s_rx + i, "$OK##", 5) == 0) { pos = s_rx + i; break; }
            }
            if (pos == NULL) {
                if (s_rx_len >= sizeof(s_rx) - 8) rx_drop(1);
                return;
            }
            size_t consumed = (size_t)(pos - s_rx) + 5;
            LOG_D("cloud ping resp $OK##");
            rx_drop(consumed);
            continue;
        }

        if (s_rx[0] == '{') {
            int depth = 0;
            bool in_str = false, esc = false, complete = false;
            size_t i = 0;
            for (; i < s_rx_len; i++) {
                char c = s_rx[i];
                if (in_str) {
                    if (esc) esc = false;
                    else if (c == '\\') esc = true;
                    else if (c == '"') in_str = false;
                } else {
                    if (c == '"') in_str = true;
                    else if (c == '{') depth++;
                    else if (c == '}') { depth--; if (depth == 0) { complete = true; break; } }
                }
            }
            if (!complete) {
                if (s_rx_len >= sizeof(s_rx) - 8) rx_drop(1);
                return;
            }
            size_t obj_len = i + 1;
            char *tmp = (char *)malloc(obj_len + 1);
            if (tmp) {
                memcpy(tmp, s_rx, obj_len);
                tmp[obj_len] = '\0';
                handle_cloud_json(tmp);
                free(tmp);
            }
            rx_drop(obj_len);
            continue;
        }

        rx_drop(1);   /* 无法识别的字节 */
    }
}

/* cloud_read：把 socket 里可读的数据全读进 s_rx 并交给 parse_rx；每次 recv 最多 512 B。
 * 错误处理：recv=0（对端关闭）或非 EAGAIN 错误 → cloud_disconnect()；EAGAIN/EINTR → 本轮读完返回。
 * 注：parse_rx 里可能触发 cloud_disconnect()（鉴权失败等），所以每轮都要检查 s_sock。 */
static void cloud_read(void)
{
    while (s_sock >= 0) {
        size_t room = sizeof(s_rx) - 1 - s_rx_len;
        if (room == 0) { rx_drop(1); room = sizeof(s_rx) - 1 - s_rx_len; }
        int want = (room > 512) ? 512 : (int)room;
        int n = recv(s_sock, s_rx + s_rx_len, (size_t)want, 0);
        if (n > 0) {
            s_rx_len += (size_t)n;
            parse_rx();
            if (s_sock < 0) return;     /* parse 里可能已断开 */
            continue;
        }
        if (n == 0) {
            cloud_disconnect("tcp closed");
            return;
        }
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) return;
        cloud_disconnect("tcp recv failed");
        return;
    }
}

/* ---------------- 连接管理 ---------------- */

/* 安排下一次重连：按当前退避时间排期，并把退避翻倍（上限 CLOUD_RECONNECT_MAX_MS） */
static void schedule_retry(void)
{
    s_next_retry_ms = millis() + s_backoff_ms;
    if (s_backoff_ms * 2 > CLOUD_RECONNECT_MAX_MS) s_backoff_ms = CLOUD_RECONNECT_MAX_MS;
    else s_backoff_ms *= 2;
}

static void cloud_disconnect(const char *why)
{
    if (s_state != CLOUD_ST_DISCONNECTED) LOG_W("cloud offline: %s", why);
    sock_close();
    s_state = CLOUD_ST_DISCONNECTED;
    s_rx_len = 0;
    s_conn_ms = 0;
    schedule_retry();
}

static void cloud_try_connect(void)
{
    LOG_I("cloud connecting %s:%d ...", CLOUD_HOST, CLOUD_PORT);
    if (!sock_open()) {
        LOG_W("cloud tcp connect failed, retry in %lu ms", (unsigned long)s_backoff_ms);
        schedule_retry();
        return;
    }

    char key[320];
    build_cloud_key(key, sizeof(key));

    cJSON *root = cJSON_CreateObject();
    cJSON_AddNumberToObject(root, "t", 1);
    cJSON_AddStringToObject(root, "device", CLOUD_DEVICE);
    cJSON_AddStringToObject(root, "key", key);
    cJSON_AddStringToObject(root, "ver", CLOUD_VER);
    char *s = cJSON_PrintUnformatted(root);
    cJSON_Delete(root);
    /* 不打印 key（需求 3.2：日志不得出现明文秘钥） */
    if (s) {
        if (sock_send(s, strlen(s)) < 0) {
            cJSON_free(s);
            sock_close();
            schedule_retry();
            return;
        }
        cJSON_free(s);
    }
    s_state = CLOUD_ST_AUTH_WAIT;
    s_conn_ms = millis();
    s_rx_len = 0;
    LOG_I("cloud CONN_REQ sent (device=%s)", CLOUD_DEVICE);
}

/* ---------------- 对外接口 ---------------- */
void gw_cloud_init(void)
{
    s_state = CLOUD_ST_DISCONNECTED;
    s_backoff_ms = CLOUD_RECONNECT_MIN_MS;
    s_next_retry_ms = 0;
    s_conn_ms = 0;
    s_last_ping_ms = 0;
    s_last_push_ms = 0;
    s_msgid = 0;
    s_rx_len = 0;
    memset(s_dedup_ids, 0, sizeof(s_dedup_ids));
    s_dedup_head = 0;
    cache_init();
    gw_link_set_sensor_cb(on_sensor);
    gw_link_set_cmd_done_cb(on_cmd_done);
}

bool gw_cloud_is_online(void)
{
    return s_state == CLOUD_ST_ONLINE;
}

const char *gw_cloud_state_str(void)
{
    switch (s_state) {
    case CLOUD_ST_DISCONNECTED: return "disconnected";
    case CLOUD_ST_AUTH_WAIT:    return "auth_wait";
    case CLOUD_ST_ONLINE:       return "online";
    default:                    return "?";
    }
}

void gw_cloud_on_enable(void)
{
    if (s_state == CLOUD_ST_DISCONNECTED) {
        s_backoff_ms = CLOUD_RECONNECT_MIN_MS;
        s_next_retry_ms = 0;        /* 下一次 poll 立即连接 */
    }
}

void gw_cloud_on_disable(void)
{
    if (s_state != CLOUD_ST_DISCONNECTED) LOG_W("cloud disabled (mode=ai)");
    sock_close();
    s_state = CLOUD_ST_DISCONNECTED;
    s_rx_len = 0;
    s_conn_ms = 0;
    /* 切到 AI 模式后不再上报；清空断网缓存，切回 cloud 时不会把旧传感器值当当前值补传 */
    s_cache_head = 0;
    s_cache_count = 0;
}

void gw_cloud_poll(void)
{
    /* AI 模式：不连新大陆云平台（断开已有连接、不再重连） */
    if (!gw_mode_is_cloud()) {
        gw_cloud_on_disable();
        return;
    }

    if (!gw_wifi_is_connected()) {
        if (s_state != CLOUD_ST_DISCONNECTED) cloud_disconnect("wifi lost");
        return;
    }

    uint32_t ms = millis();
    switch (s_state) {
    case CLOUD_ST_DISCONNECTED:
        if ((int32_t)(ms - s_next_retry_ms) >= 0) cloud_try_connect();
        break;

    case CLOUD_ST_AUTH_WAIT:
        cloud_read();
        if (s_state == CLOUD_ST_AUTH_WAIT &&
            (uint32_t)(ms - s_conn_ms) >= CLOUD_AUTH_TIMEOUT_MS) {
            cloud_disconnect("auth timeout");
        }
        break;

    case CLOUD_ST_ONLINE:
        cloud_read();
        if (s_state != CLOUD_ST_ONLINE) break;

        if ((uint32_t)(ms - s_last_ping_ms) >= CLOUD_PING_INTERVAL_MS) {
            if (sock_send("$#AT#", 5) < 0) { cloud_disconnect("ping write failed"); break; }
            s_last_ping_ms = ms;
            LOG_D("cloud ping $#AT#");
        }

        if (s_cache_count > 0 && (uint32_t)(ms - s_last_push_ms) >= CLOUD_PUSH_MIN_INTERVAL_MS) {
            const char *item = cache_peek();
            if (item) {
                if (send_push(item)) {
                    cache_pop();
                    s_last_push_ms = ms;
                } else {
                    cloud_disconnect("push write failed");
                }
            }
        }
        break;
    }
}
