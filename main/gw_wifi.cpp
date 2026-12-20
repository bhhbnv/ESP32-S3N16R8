#include "gw_wifi.h"
#include "config.h"
#include "gw_log.h"

#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_err.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_sntp.h"

static bool s_wifi_ready = false;           /* gw_wifi_init() 是否完整初始化成功（SSID 未配时为 false） */
static volatile bool s_sta_started = false; /* WiFi 事件回调置位：STA 已启动，可以发起连接 */
static volatile bool s_connected = false;   /* WiFi 事件回调置位：已拿到 IP */
static volatile bool s_trying = false;      /* poll 置位：正在等一次 esp_wifi_connect 的结果 */
static volatile bool s_attempt_failed = false; /* 事件回调置位：本次连接失败（断开事件），poll 据此提前判失败 */
static bool s_was_connected = false;        /* poll 里跟踪上一次连接状态，用于打"已连接/掉线"日志 */
static bool s_ntp_started = false;          /* SNTP 是否已启动（首次连上后启动一次） */
static uint32_t s_try_ms = 0;               /* 本次连接尝试的开始时间（算单次超时） */
static uint32_t s_next_attempt_ms = 0;      /* 下一次允许发起连接的时间（指数退避排期） */
static uint32_t s_backoff_ms = WIFI_BACKOFF_MIN_MS; /* 当前重连退避间隔（失败一次翻倍，上限 WIFI_BACKOFF_MAX_MS） */
static char s_ip[16] = "0.0.0.0";           /* 当前 IP 字符串（状态显示用） */

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    if (base == WIFI_EVENT) {
        if (id == WIFI_EVENT_STA_START) {
            s_sta_started = true;
        } else if (id == WIFI_EVENT_STA_DISCONNECTED) {
            wifi_event_sta_disconnected_t *ev = (wifi_event_sta_disconnected_t *)data;
            s_connected = false;
            if (s_trying) s_attempt_failed = true;
            LOG_D("WiFi event: disconnected reason=%d", ev ? (int)ev->reason : -1);
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *ev = (ip_event_got_ip_t *)data;
        snprintf(s_ip, sizeof(s_ip), IPSTR, IP2STR(&ev->ip_info.ip));
        s_connected = true;
    }
}

static void start_ntp(void)
{
    esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, NTP_SERVER1);
    esp_sntp_setservername(1, NTP_SERVER2);
    esp_sntp_setservername(2, NTP_SERVER3);
    esp_sntp_init();
    LOG_I("NTP sync started (%s)", NTP_SERVER1);
}

void gw_wifi_init(void)
{
    if (strlen(WIFI_SSID) == 0 || strcmp(WIFI_SSID, "your-wifi-ssid") == 0) {
        LOG_W("WIFI_SSID not configured in config.h");
        return;
    }

    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                        wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                        wifi_event_handler, NULL, NULL));

    wifi_config_t wcfg = {};
    snprintf((char *)wcfg.sta.ssid, sizeof(wcfg.sta.ssid), "%s", WIFI_SSID);
    snprintf((char *)wcfg.sta.password, sizeof(wcfg.sta.password), "%s", WIFI_PASS);

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wcfg));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));   /* 关闭 WiFi 省电模式，STA 不休眠 */
    ESP_ERROR_CHECK(esp_wifi_start());
    s_wifi_ready = true;
}

void gw_wifi_poll(void)
{
    if (!s_wifi_ready) return;

    uint32_t now = millis();

    if (s_connected) {
        if (!s_was_connected) {
            s_was_connected = true;
            s_trying = false;
            s_attempt_failed = false;
            s_backoff_ms = WIFI_BACKOFF_MIN_MS;
            LOG_I("WiFi connected: IP=%s RSSI=%d dBm", s_ip, gw_wifi_rssi());
        }
        if (!s_ntp_started) {
            s_ntp_started = true;
            start_ntp();
        }
        return;
    }

    if (s_was_connected) {
        s_was_connected = false;
        LOG_W("WiFi lost");
    }

    if (!s_sta_started) return;

    if (s_trying) {
        if (s_attempt_failed || (uint32_t)(now - s_try_ms) >= WIFI_CONNECT_TIMEOUT_MS) {
            if (!s_attempt_failed) esp_wifi_disconnect();
            s_trying = false;
            s_attempt_failed = false;
            s_next_attempt_ms = now + s_backoff_ms;
            LOG_W("WiFi connect timeout, retry in %lu ms", (unsigned long)s_backoff_ms);
            if (s_backoff_ms * 2 > WIFI_BACKOFF_MAX_MS) s_backoff_ms = WIFI_BACKOFF_MAX_MS;
            else s_backoff_ms *= 2;
        }
        return;
    }

    if ((int32_t)(now - s_next_attempt_ms) < 0) return;

    LOG_I("WiFi connecting to %s ...", WIFI_SSID);
    esp_wifi_connect();
    s_trying = true;
    s_attempt_failed = false;
    s_try_ms = now;
}

bool gw_wifi_is_connected(void) { return s_connected; }

const char *gw_wifi_ip_str(void) { return s_ip; }

int gw_wifi_rssi(void)
{
    if (!s_connected) return 0;
    wifi_ap_record_t ap;
    if (esp_wifi_sta_get_ap_info(&ap) == ESP_OK) return ap.rssi;
    return 0;
}
