#include "gw_ai.h"
#include "config.h"
#include "gw_log.h"
#include "gw_protocol.h"
#include "gw_link.h"
#include "gw_mode.h"
#include "gw_wifi.h"

#include <cJSON.h>
#include <time.h>
#include <string.h>
#include <stdio.h>
#include <stdlib.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"

#define AI_RESP_BUF_SIZE 8192

static TaskHandle_t s_task_handle = NULL;
static volatile bool s_force = false;
static volatile bool s_busy = false;
static bool     s_has_run = false;
static uint32_t s_last_run_ms = 0;
static uint32_t s_ai_cmd_seq = 0;

static char s_last_result[160] = "never run";

/* config.h 里的占位符按“未配置”处理（空串同样未配置） */
static bool ai_configured(void)
{
    return AI_API_KEY[0] != '\0' && strcmp(AI_API_KEY, "AI_API_KEY") != 0 &&
           AI_API_URL[0] != '\0' && strcmp(AI_API_URL, "AI_API_URL") != 0;
}

/* 同一 AI 指令短时间窗口内不重复执行 */
#define AI_SIG_RING 8
static char     s_sig[AI_SIG_RING][24];
static uint32_t s_sig_ms[AI_SIG_RING];
static int      s_sig_head = 0;

static bool sig_seen_recently(const char *sig, uint32_t now)
{
    for (int i = 0; i < AI_SIG_RING; i++) {
        if (s_sig[i][0] != '\0' && strcmp(s_sig[i], sig) == 0 &&
            (uint32_t)(now - s_sig_ms[i]) < AI_DUP_WINDOW_MS) {
            return true;
        }
    }
    return false;
}

static void sig_add(const char *sig, uint32_t now)
{
    snprintf(s_sig[s_sig_head], sizeof(s_sig[0]), "%s", sig);
    s_sig_ms[s_sig_head] = now;
    s_sig_head = (s_sig_head + 1) % AI_SIG_RING;
}

/* 从 AI 返回的文本里抠出第一个平衡的 JSON 对象（去掉 ```json 围栏/前后废话） */
static bool extract_json_object(const char *text, char *out, size_t out_size)
{
    if (text == NULL) return false;
    const char *p = strchr(text, '{');
    if (p == NULL) return false;
    int depth = 0;
    bool in_str = false, esc = false;
    size_t o = 0;
    for (const char *q = p; *q != '\0'; q++) {
        char c = *q;
        if (o + 1 >= out_size) return false;
        out[o++] = c;
        if (in_str) {
            if (esc) esc = false;
            else if (c == '\\') esc = true;
            else if (c == '"') in_str = false;
        } else {
            if (c == '"') in_str = true;
            else if (c == '{') depth++;
            else if (c == '}') {
                depth--;
                if (depth == 0) { out[o] = '\0'; return true; }
            }
        }
    }
    return false;
}

static void build_user_content(const gw_sensor_t *s, char *out, size_t size)
{
    snprintf(out, size,
             "{\"ts\":%lu,\"temp\":%.1f,\"humi\":%.1f,\"soil1\":%d,\"soil2\":%d,\"soil3\":%d,"
             "\"human\":%d,\"human1\":%d,\"human2\":%d,"
             "\"relay\":[%d,%d,%d,%d,%d],\"relay_state\":%d}",
             (unsigned long)s->ts, s->temp, s->humi,
             s->soil1, s->soil2, s->soil3,
             s->human, s->human1, s->human2,
             s->relay[0], s->relay[1], s->relay[2], s->relay[3], s->relay[4],
             gw_link_relay_bitmap());
}

/* 校验并下发一条 AI 指令，成功返回 true。
 * 安全护栏（逐项检查，防止 AI 乱动继电器）：
 *   1. ch 必须是 0~5（0=全部），action 必须是 on/off/toggle；
 *   2. duration_ms 限幅在 0 ~ GW_CMD_DURATION_MAX_MS（24h）；
 *   3. 当前已经是目标状态的（单路/全部都一样）直接跳过；
 *   4. 同一个 "ch:action" 在 AI_DUP_WINDOW_MS（30s）内不重复执行；
 *   5. 走 gw_link_send_cmd 正常 0x81 队列（ACK/重发/执行结果全由链路层负责）。 */
static bool apply_ai_cmd(const cJSON *c, time_t now, uint32_t ms)
{
    if (!cJSON_IsObject(c)) return false;

    long ch = -1;
    if (!gw_get_int(c, "ch", &ch)) {
        if (!gw_get_int(c, "channel", &ch)) return false;
    }
    const char *action = gw_action_from_json(c);
    if (ch < 0 || ch > GW_RELAY_COUNT || action == NULL) return false;

    long dur = 0;
    if (!gw_get_int(c, "duration_ms", &dur)) {
        if (!gw_get_int(c, "duration", &dur)) dur = 0;
    }
    if (dur < 0) dur = 0;
    if (dur > GW_CMD_DURATION_MAX_MS) dur = GW_CMD_DURATION_MAX_MS;

    /* 当前已经是目标状态就不重复下发 */
    if (ch == 0) {
        uint8_t bm = gw_link_relay_bitmap();
        if (strcmp(action, "on") == 0 && bm == 0x1F) return false;
        if (strcmp(action, "off") == 0 && bm == 0x00) return false;
    } else if (strcmp(action, "on") == 0 || strcmp(action, "off") == 0) {
        bool have = gw_link_relay_state((uint8_t)(ch - 1));
        bool want = (strcmp(action, "on") == 0);
        if (have == want) return false;
    }

    char sig[24];
    snprintf(sig, sizeof(sig), "%ld:%s", ch, action);
    if (sig_seen_recently(sig, ms)) {
        LOG_D("AI cmd duplicate in window, skip %s", sig);
        return false;
    }

    char cmd_id[48];
    s_ai_cmd_seq++;
    if (now > 1700000000) snprintf(cmd_id, sizeof(cmd_id), "ai-%lu-%lu", (unsigned long)now,
                                   (unsigned long)s_ai_cmd_seq);
    else snprintf(cmd_id, sizeof(cmd_id), "ai-%lu-%lu", (unsigned long)millis(),
                  (unsigned long)s_ai_cmd_seq);

    if (gw_link_send_cmd(cmd_id, (uint8_t)ch, action, (uint32_t)dur, GW_CMD_SRC_AI, NULL) < 0) {
        LOG_W("AI cmd queue full, dropped");
        return false;
    }
    sig_add(sig, ms);
    LOG_I("AI cmd queued: %s ch=%ld action=%s duration=%ld", cmd_id, ch, action, dur);
    return true;
}

static int apply_ai_commands(cJSON *root, time_t now, uint32_t ms)
{
    const cJSON *cmds = NULL;
    if (cJSON_IsArray(root)) {
        cmds = root;
    } else if (cJSON_IsObject(root)) {
        cmds = cJSON_GetObjectItem(root, "commands");
        if (cmds == NULL) cmds = cJSON_GetObjectItem(root, "command");
    }

    const cJSON *reason = cJSON_IsObject(root) ? cJSON_GetObjectItem(root, "reason") : NULL;
    if (cJSON_IsString(reason) && reason->valuestring) {
        LOG_I("AI reason: %s", reason->valuestring);
    }

    int sent = 0;
    if (cJSON_IsArray(cmds)) {
        int n = cJSON_GetArraySize(cmds);
        for (int i = 0; i < n && sent < AI_MAX_CMDS_PER_CALL; i++) {
            const cJSON *c = cJSON_GetArrayItem(cmds, i);
            if (apply_ai_cmd(c, now, ms)) sent++;
        }
    } else if (cJSON_IsObject(cmds)) {
        if (apply_ai_cmd(cmds, now, ms)) sent = 1;
    }
    return sent;
}

/* ---------------- HTTPS（esp_http_client + 证书包） ---------------- */
typedef struct {
    char  *buf;
    size_t cap;
    size_t len;
} ai_resp_t;

static esp_err_t ai_http_event(esp_http_client_event_t *evt)
{
    if (evt->event_id == HTTP_EVENT_ON_DATA && evt->user_data != NULL && evt->data != NULL) {
        ai_resp_t *r = (ai_resp_t *)evt->user_data;
        size_t copy = (size_t)evt->data_len;
        if (r->len + copy > r->cap - 1) copy = (r->cap - 1 > r->len) ? (r->cap - 1 - r->len) : 0;
        if (copy > 0) {
            memcpy(r->buf + r->len, evt->data, copy);
            r->len += copy;
            r->buf[r->len] = '\0';
        }
    }
    return ESP_OK;
}

/* 一次完整 AI 分析：
 *   1) 组请求：把传感器快照拼成 user content，加上 AI_SYSTEM_PROMPT，组 OpenAI 兼容请求体
 *   2) HTTPS：esp_http_client POST，响应在 HTTP_EVENT_ON_DATA 回调里攒进 8KB 缓冲
 *   3) 解析 choices[0].message.content
 *   4) extract_json_object：从 content 里抠出第一个平衡的 {...}（去掉 ```json 围栏/前后废话）
 *   5) apply_ai_commands：校验并下发每条指令（走 0x81 → STM32）
 * 结果摘要写进 s_last_result 供 status 命令显示。 */
static void run_analysis(const gw_sensor_t *snap)
{
    char user_content[256];
    build_user_content(snap, user_content, sizeof(user_content));

    /* 1) 组请求体 */
    cJSON *req = cJSON_CreateObject();
    cJSON_AddStringToObject(req, "model", AI_MODEL);
    cJSON *msgs = cJSON_AddArrayToObject(req, "messages");
    cJSON *m_sys = cJSON_CreateObject();
    cJSON_AddStringToObject(m_sys, "role", "system");
    cJSON_AddStringToObject(m_sys, "content", AI_SYSTEM_PROMPT);
    cJSON_AddItemToArray(msgs, m_sys);
    cJSON *m_usr = cJSON_CreateObject();
    cJSON_AddStringToObject(m_usr, "role", "user");
    cJSON_AddStringToObject(m_usr, "content", user_content);
    cJSON_AddItemToArray(msgs, m_usr);
    cJSON_AddNumberToObject(req, "temperature", AI_TEMPERATURE);
    cJSON_AddNumberToObject(req, "max_tokens", AI_MAX_TOKENS);
    cJSON_AddBoolToObject(req, "stream", false);

    char *body = cJSON_PrintUnformatted(req);
    cJSON_Delete(req);
    if (body == NULL) { LOG_E("AI request oom"); return; }

    LOG_I("AI request: %s", user_content);

    /* 2) HTTPS 请求：响应数据由 ai_http_event 追加到 resp.buf */
    ai_resp_t resp;
    resp.cap = AI_RESP_BUF_SIZE;
    resp.len = 0;
    resp.buf = (char *)malloc(resp.cap);
    if (resp.buf == NULL) {
        LOG_E("AI response buffer oom");
        cJSON_free(body);
        return;
    }
    resp.buf[0] = '\0';

    esp_http_client_config_t http_cfg = {};
    http_cfg.url = AI_API_URL;
    http_cfg.method = HTTP_METHOD_POST;
    http_cfg.timeout_ms = AI_HTTP_TIMEOUT_MS;
    http_cfg.crt_bundle_attach = esp_crt_bundle_attach;   /* 用 IDF 内置证书包校验 HTTPS */
    http_cfg.event_handler = ai_http_event;
    http_cfg.user_data = &resp;
    http_cfg.buffer_size = 1024;
    http_cfg.buffer_size_tx = 1024;

    esp_http_client_handle_t client = esp_http_client_init(&http_cfg);
    if (client == NULL) {
        LOG_E("AI http client init failed: %s", AI_API_URL);
        free(resp.buf);
        cJSON_free(body);
        return;
    }

    char auth[256];
    snprintf(auth, sizeof(auth), "Bearer %s", AI_API_KEY);
    esp_http_client_set_header(client, "Content-Type", "application/json");
    esp_http_client_set_header(client, "Authorization", auth);
    esp_http_client_set_post_field(client, body, (int)strlen(body));

    esp_err_t err = esp_http_client_perform(client);
    int code = esp_http_client_get_status_code(client);
    esp_http_client_cleanup(client);
    cJSON_free(body);

    if (err != ESP_OK) {
        LOG_E("AI HTTP request failed: %s", esp_err_to_name(err));
        snprintf(s_last_result, sizeof(s_last_result), "HTTP err");
        free(resp.buf);
        return;
    }

    if (code != 200) {
        LOG_E("AI HTTP %d: %.120s", code, resp.buf);
        snprintf(s_last_result, sizeof(s_last_result), "HTTP %d", code);
        free(resp.buf);
        return;
    }

    LOG_D("AI raw resp (%u bytes)", (unsigned)resp.len);

    /* 3) 解析 OpenAI 兼容响应：choices[0].message.content */
    cJSON *resp_root = cJSON_Parse(resp.buf);
    if (resp_root == NULL) {
        LOG_E("AI response not json: %.100s", resp.buf);
        snprintf(s_last_result, sizeof(s_last_result), "bad response");
        free(resp.buf);
        return;
    }

    int sent = 0;
    const char *content = NULL;
    const cJSON *choices = cJSON_GetObjectItem(resp_root, "choices");
    const cJSON *c0 = cJSON_GetArrayItem(choices, 0);
    const cJSON *msg = cJSON_GetObjectItem(c0, "message");
    const cJSON *jcontent = cJSON_GetObjectItem(msg, "content");
    if (cJSON_IsString(jcontent) && jcontent->valuestring) content = jcontent->valuestring;

    if (content == NULL) {
        LOG_E("AI response has no choices[0].message.content");
        snprintf(s_last_result, sizeof(s_last_result), "no content");
        cJSON_Delete(resp_root);
        free(resp.buf);
        return;
    }

    LOG_I("AI content: %.300s", content);

    /* 4) 抠出 JSON 对象，5) 解析并下发 commands */
    char json_part[640];
    if (!extract_json_object(content, json_part, sizeof(json_part))) {
        LOG_W("AI content has no JSON object");
        snprintf(s_last_result, sizeof(s_last_result), "no json in content");
    } else {
        cJSON *cmd_root = cJSON_Parse(json_part);
        if (cmd_root == NULL) {
            LOG_W("AI JSON parse failed: %.100s", json_part);
            snprintf(s_last_result, sizeof(s_last_result), "bad AI json");
        } else {
            time_t now = time(NULL);
            sent = apply_ai_commands(cmd_root, now, millis());
            snprintf(s_last_result, sizeof(s_last_result), "commands=%d", sent);
            cJSON_Delete(cmd_root);
        }
    }
    snprintf(s_last_result + strlen(s_last_result),
             sizeof(s_last_result) - strlen(s_last_result), " @%lu", (unsigned long)millis());
    cJSON_Delete(resp_root);
    free(resp.buf);
    LOG_I("AI analysis done, %d command(s) queued", sent);
}

static void ai_task(void *arg)
{
    (void)arg;
    for (;;) {
        vTaskDelay(pdMS_TO_TICKS(200));

        if (!ai_configured()) continue;

        bool force = s_force;
        /* 周期自动分析只在 AI 模式跑；force（串口 ai / 云命令 ai）在任何模式都有效，属手动一次性 */
        bool due = gw_mode_is_ai() && (AI_ANALYZE_PERIOD_MS > 0) &&
                   (!s_has_run || (uint32_t)(millis() - s_last_run_ms) >= AI_ANALYZE_PERIOD_MS);
        if (!due && !force) continue;

        if (!gw_wifi_is_connected()) continue;

        gw_sensor_t snap;
        if (!gw_link_get_sensor(&snap) || !snap.valid) continue;
        if ((uint32_t)(millis() - snap.rx_ms) > AI_SENSOR_MAX_AGE_MS) continue;

        s_force = false;
        s_last_run_ms = millis();
        s_has_run = true;
        s_busy = true;
        run_analysis(&snap);
        s_busy = false;
    }
}

void gw_ai_init(void)
{
    memset(s_sig, 0, sizeof(s_sig));
    memset(s_sig_ms, 0, sizeof(s_sig_ms));
    s_sig_head = 0;
    s_last_result[0] = '\0';
    snprintf(s_last_result, sizeof(s_last_result), "never run");
    xTaskCreatePinnedToCore(ai_task, "gw_ai", 16384, NULL, 1, &s_task_handle, 0);
    LOG_I("AI task started (%s)", ai_configured() ? "configured" : "AI_API_KEY/AI_API_URL not configured, disabled");
}

void gw_ai_request_now(void)
{
    s_force = true;
    LOG_I("AI analysis requested");
}

bool gw_ai_busy(void) { return s_busy; }
bool gw_ai_configured(void) { return ai_configured(); }
const char *gw_ai_last_result(void) { return s_last_result; }
