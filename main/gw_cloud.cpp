#include "gw_cloud.h"
#include "config.h"
#include "gw_log.h"
#include "gw_protocol.h"
#include "gw_link.h"
#include "gw_ai.h"
#include "gw_mode.h"
#include "gw_wifi.h"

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

/* 自带 SHA-256（安全鉴权用，仅 CLOUD_AUTH_MODE=1 时编译） */
#if CLOUD_AUTH_MODE == 1
typedef struct {
    uint32_t h[8];
    uint64_t total;
    uint8_t  buf[64];
    size_t   n;
} sha256_ctx_t;

static uint32_t sha_rotr(uint32_t x, uint32_t n) { return (x >> n) | (x << (32 - n)); }

static void sha256_block(sha256_ctx_t *c, const uint8_t *p)
{
    static const uint32_t K[64] = {
        0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
        0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
        0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
        0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
        0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
        0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
        0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
        0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2
    };
    uint32_t w[64];
    for (int i = 0; i < 16; i++) {
        w[i] = ((uint32_t)p[i * 4] << 24) | ((uint32_t)p[i * 4 + 1] << 16) |
               ((uint32_t)p[i * 4 + 2] << 8) | (uint32_t)p[i * 4 + 3];
    }
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = sha_rotr(w[i - 15], 7) ^ sha_rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
        uint32_t s1 = sha_rotr(w[i - 2], 17) ^ sha_rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
        w[i] = w[i - 16] + s0 + w[i - 7] + s1;
    }
    uint32_t a = c->h[0], b = c->h[1], cc = c->h[2], d = c->h[3];
    uint32_t e = c->h[4], f = c->h[5], g = c->h[6], h = c->h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t S1 = sha_rotr(e, 6) ^ sha_rotr(e, 11) ^ sha_rotr(e, 25);
        uint32_t ch = (e & f) ^ (~e & g);
        uint32_t t1 = h + S1 + ch + K[i] + w[i];
        uint32_t S0 = sha_rotr(a, 2) ^ sha_rotr(a, 13) ^ sha_rotr(a, 22);
        uint32_t maj = (a & b) ^ (a & cc) ^ (b & cc);
        uint32_t t2 = S0 + maj;
        h = g; g = f; f = e; e = d + t1;
        d = cc; cc = b; b = a; a = t1 + t2;
    }
    c->h[0] += a; c->h[1] += b; c->h[2] += cc; c->h[3] += d;
    c->h[4] += e; c->h[5] += f; c->h[6] += g; c->h[7] += h;
}

static void sha256_update(sha256_ctx_t *c, const uint8_t *data, size_t len)
{
    c->total += len;
    while (len > 0) {
        size_t take = 64 - c->n;
        if (take > len) take = len;
        memcpy(c->buf + c->n, data, take);
        c->n += take;
        data += take;
        len -= take;
        if (c->n == 64) { sha256_block(c, c->buf); c->n = 0; }
    }
}

static void sha256_final(sha256_ctx_t *c, uint8_t out[32])
{
    uint64_t bits = c->total * 8;
    uint8_t pad = 0x80;
    sha256_update(c, &pad, 1);
    uint8_t zero = 0;
    while (c->n != 56) sha256_update(c, &zero, 1);
    uint8_t len_be[8];
    for (int i = 0; i < 8; i++) len_be[i] = (uint8_t)(bits >> (56 - i * 8));
    sha256_update(c, len_be, 8);
    for (int i = 0; i < 8; i++) {
        out[i * 4]     = (uint8_t)(c->h[i] >> 24);
        out[i * 4 + 1] = (uint8_t)(c->h[i] >> 16);
        out[i * 4 + 2] = (uint8_t)(c->h[i] >> 8);
        out[i * 4 + 3] = (uint8_t)(c->h[i]);
    }
}

static void sha256_hex(const char *in, char *out, size_t out_size)
{
    sha256_ctx_t ctx;
    ctx.h[0] = 0x6a09e667; ctx.h[1] = 0xbb67ae85; ctx.h[2] = 0x3c6ef372; ctx.h[3] = 0xa54ff53a;
    ctx.h[4] = 0x510e527f; ctx.h[5] = 0x9b05688c; ctx.h[6] = 0x1f83d9ab; ctx.h[7] = 0x5be0cd19;
    ctx.total = 0;
    ctx.n = 0;
    sha256_update(&ctx, (const uint8_t *)in, strlen(in));
    uint8_t digest[32];
    sha256_final(&ctx, digest);
    static const char hex[] = "0123456789abcdef";
    size_t o = 0;
    for (int i = 0; i < 32 && o + 2 < out_size; i++) {
        out[o++] = hex[digest[i] >> 4];
        out[o++] = hex[digest[i] & 0x0F];
    }
    out[o] = '\0';
}
#endif /* CLOUD_AUTH_MODE == 1 */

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
        sha256_hex(raw, sign, sizeof(sign));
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
static void sensor_to_datas(const gw_sensor_t *s, char *out, size_t size)
{
    uint8_t rb = 0;
    for (int i = 0; i < GW_RELAY_COUNT; i++) if (s->relay[i]) rb |= (uint8_t)(1u << i);

    snprintf(out, size,
             "{\"%s\":%.1f,\"%s\":%.1f,\"%s\":%d,\"%s\":%d,\"%s\":%d,"
             "\"%s\":%d,\"%s\":%d,\"%s\":%d,"
             "\"%s\":%d,\"%s\":%d,\"%s\":%d,\"%s\":%d,\"%s\":%d,"
             "\"%s\":%d,\"%s\":%d}",
             DP_TEMP, s->temp, DP_HUMI, s->humi,
             DP_SOIL1, s->soil1, DP_SOIL2, s->soil2, DP_SOIL3, s->soil3,
             DP_HUMAN, s->human, DP_HUMAN1, s->human1, DP_HUMAN2, s->human2,
             DP_RELAY_CH1, s->relay[0], DP_RELAY_CH2, s->relay[1],
             DP_RELAY_CH3, s->relay[2], DP_RELAY_CH4, s->relay[3],
             DP_RELAY_CH5, s->relay[4],
             DP_RELAY_STATE, (int)rb, DP_ONLINE, gw_cloud_is_online() ? 1 : 0);
}

/* 每收到一帧 STM32 0x01 传感器数据：进缓存，联网时由 poll 按顺序发出 */
static void on_sensor(const gw_sensor_t *s)
{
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

/* gw_link 在指令真正执行完（ACK/超时）后回调 */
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

    /* 触发一次 AI 分析 */
    if (tag && (strcasecmp(tag, CLOUD_TAG_AI) == 0 || strcasecmp(tag, "ai_ask") == 0 ||
                strcasecmp(tag, "ai_trigger") == 0)) {
        gw_ai_request_now();
        send_cmd_resp(cmdid, 0, "{\"ai\":1}");
        return;
    }

    /* 配置下发 → 0x83 */
    if (tag && strcasecmp(tag, CLOUD_TAG_CONFIG) == 0) {
        long r = 0, h = 0;
        if (cJSON_IsObject(data)) {
            gw_get_int(data, "report_ms", &r);
            gw_get_int(data, "heartbeat_ms", &h);
        }
        if (r > 0 || h > 0) {
            gw_link_send_config(r > 0 ? (uint32_t)r : 0, h > 0 ? (uint32_t)h : 0);
            send_cmd_resp(cmdid, 0, "{\"config\":1}");
        } else {
            send_cmd_resp(cmdid, 1, "{\"error\":\"bad config\"}");
        }
        return;
    }

    /* relay_state 位图：逐路比较，只下发有变化的通道 */
    if (tag && strcasecmp(tag, DP_RELAY_STATE) == 0 && cJSON_IsNumber(data)) {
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
        return;
    }

    int ch = -1;
    const char *action = NULL;

    if (tag) {
        for (int i = 0; i < GW_RELAY_COUNT; i++) {
            if (strcasecmp(tag, k_relay_tags[i]) == 0) { ch = i + 1; break; }
        }
        if (ch < 0 && (strcasecmp(tag, DP_RELAY_ALL) == 0 || strcasecmp(tag, "relay") == 0)) ch = 0;
    }
    if (ch >= 0) {
        action = gw_action_from_json(data);
    } else if (cJSON_IsObject(data)) {
        long v = 0;
        if (gw_get_int(data, "ch", &v) || gw_get_int(data, "channel", &v)) ch = (int)v;
        action = gw_action_from_json(data);
    }

    uint32_t duration = 0;
    if (cJSON_IsObject(data)) {
        long d = 0;
        if (gw_get_int(data, "duration_ms", &d) || gw_get_int(data, "duration", &d)) {
            if (d < 0) d = 0;
            if (d > 86400000L) d = 86400000L;
            duration = (uint32_t)d;
        }
    }

    if (ch < 0 || ch > GW_RELAY_COUNT || action == NULL) {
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
static void schedule_retry(uint32_t ms)
{
    (void)ms;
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
    schedule_retry(0);
}

static void cloud_try_connect(void)
{
    LOG_I("cloud connecting %s:%d ...", CLOUD_HOST, CLOUD_PORT);
    if (!sock_open()) {
        LOG_W("cloud tcp connect failed, retry in %lu ms", (unsigned long)s_backoff_ms);
        schedule_retry(0);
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
            schedule_retry(0);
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
}

void gw_cloud_poll(void)
{
    /* AI 模式：不连新大陆云平台 */
    if (!gw_mode_is_cloud()) {
        if (s_state != CLOUD_ST_DISCONNECTED) {
            sock_close();
            s_state = CLOUD_ST_DISCONNECTED;
            s_rx_len = 0;
        }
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
