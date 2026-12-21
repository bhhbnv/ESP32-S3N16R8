/*
 * ESP32-S3-N16R8 网关（ESP-IDF 版）
 *   STM32F407 (UART5) <--二进制帧--> ESP32-S3 <--TCP--> 新大陆物联网云平台 (ndp.nlecloud.com:8600)
 *                                           \--HTTPS--> AI (OpenAI 兼容接口) 分析数据并下发继电器指令
 *
 * 编译环境：VS Code + ESP-IDF 扩展（ESP-IDF v5.3.6，target esp32s3）
 * 板型配置见 sdkconfig.defaults（16MB Flash / OPI 8MB PSRAM / 3MB app 分区 / 240MHz）
 *
 * 详细配置见 config.h，接线与使用说明见 README.md
 */
#include <stdio.h>
#include <stdarg.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <time.h>
#include <unistd.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include "esp_err.h"
#include "esp_task_wdt.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"

#include "config.h"
#include "gw_log.h"
#include "gw_link.h"
#include "gw_cloud.h"
#include "gw_ai.h"
#include "gw_mode.h"
#include "gw_wifi.h"

static bool s_time_reported = false;

static void time_poll(void)
{
    if (s_time_reported) return;
    time_t t = time(NULL);
    if (t > 1700000000) {
        s_time_reported = true;
        LOG_I("NTP time synced: %lu", (unsigned long)t);
    }
}

static bool psram_found(void)
{
    return heap_caps_get_total_size(MALLOC_CAP_SPIRAM) > 0;
}

/* ---------------- 串口控制台（调试用） ---------------- */
static char s_cmd_line[96];
static size_t s_cmd_len = 0;

/* 回一行并立即刷出（带 \r\n），保证串口监视器马上看到 */
static void reply(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    printf("\r\n");
    fflush(stdout);
}

/* status 命令：打印模式 / WiFi / 云平台 / STM32 链路 / 传感器 / AI / 堆 的摘要 */
static void print_status(void)
{
    gw_sensor_t s;
    bool have = gw_link_get_sensor(&s);
    printf("\r\n===== STATUS =====\r\n");
    printf("fw          : %s\r\n", GW_VERSION);
    printf("mode        : %s  (cloud=新大陆云平台 / ai=AI)\r\n", gw_mode_name());
    printf("wifi        : %s  ip=%s  rssi=%d\r\n",
           gw_wifi_is_connected() ? "connected" : "disconnected",
           gw_wifi_ip_str(), gw_wifi_rssi());
    printf("cloud       : %s%s\r\n", gw_cloud_state_str(),
           gw_mode_is_cloud() ? "" : " (disabled in ai mode)");
    printf("stm32 link  : %s  last_rx=%lu ms ago  frames_ok=%lu crc_err=%lu\r\n",
           gw_link_stm32_alive() ? "alive" : "offline",
           (unsigned long)(millis() - gw_link_last_rx_ms()),
           (unsigned long)gw_link_frames_ok(), (unsigned long)gw_link_crc_errors());
    if (have) {
        printf("sensor      : temp=%.1f humi=%.1f soil=%d/%d/%d human=%d/%d relay=[%d,%d,%d,%d,%d] ts=%lu\r\n",
               s.temp, s.humi, s.soil1, s.soil2, s.soil3, s.human1, s.human2,
               s.relay[0], s.relay[1], s.relay[2], s.relay[3], s.relay[4],
               (unsigned long)s.ts);
        printf("stm32 fw    : %s  uptime=%lu s\r\n", s.fw[0] ? s.fw : "?", (unsigned long)s.hb_uptime);
    } else {
        printf("sensor      : no data from STM32 yet\r\n");
    }
    printf("ai          : key=%s busy=%d last=%s\r\n",
           gw_ai_configured() ? "set" : "EMPTY", gw_ai_busy() ? 1 : 0, gw_ai_last_result());
    printf("heap        : free=%lu  psram=%s\r\n", (unsigned long)esp_get_free_heap_size(),
           psram_found() ? "yes" : "no");
    printf("==================\r\n");
    fflush(stdout);
}

/* 非阻塞按行读控制台（UART0 → 板载 CH343 → PC 串口，当前 COM5，115200）：回车触发一条命令，
 * 支持 ai / mode [cloud|ai] / cmd / cfg / ts / status / help。 */
static void serial_poll(void)
{
    uint8_t c;
    while (read(STDIN_FILENO, &c, 1) == 1) {
        if (c == '\r') continue;
        if (c != '\n') {
            if (s_cmd_len + 1 < sizeof(s_cmd_line)) s_cmd_line[s_cmd_len++] = (char)c;
            continue;
        }
        s_cmd_line[s_cmd_len] = '\0';
        s_cmd_len = 0;
        if (s_cmd_line[0] == '\0') continue;

        if (strcmp(s_cmd_line, "ai") == 0) {
            gw_ai_request_now();
        } else if (strcmp(s_cmd_line, "mode") == 0) {
            reply("mode: %s  (use: mode cloud | mode ai)", gw_mode_name());
        } else if (strncmp(s_cmd_line, "mode ", 5) == 0) {
            const char *arg = s_cmd_line + 5;
            while (*arg == ' ') arg++;
            if (strcasecmp(arg, "cloud") == 0) {
                gw_mode_set(GW_MODE_CLOUD);
                reply("mode -> %s", gw_mode_name());
            } else if (strcasecmp(arg, "ai") == 0) {
                gw_mode_set(GW_MODE_AI);
                reply("mode -> %s", gw_mode_name());
            } else {
                reply("usage: mode | mode cloud | mode ai");
            }
        } else if (strncmp(s_cmd_line, "cmd ", 4) == 0) {
            /* 串口手动下发 0x81：cmd <ch 0~5, 0=全部> <on|off|toggle> [duration_ms] */
            int ch = -1;
            char action[16] = {0};
            unsigned long dur = 0;
            int n = sscanf(s_cmd_line + 4, "%d %15s %lu", &ch, action, &dur);
            if (n < 2) {
                reply("usage: cmd <ch 0-5> <on|off|toggle> [duration_ms]");
            } else {
                static uint32_t local_cmd_no = 0;
                char id[32];
                snprintf(id, sizeof(id), "local-%lu", (unsigned long)(++local_cmd_no));
                int slot = gw_link_send_cmd(id, (uint8_t)ch, action, (uint32_t)dur,
                                            GW_CMD_SRC_LOCAL, NULL);
                if (slot >= 0) {
                    reply("0x81 queued: id=%s ch=%d action=%s duration=%lu ms", id, ch, action, dur);
                } else {
                    reply("0x81 send failed (bad ch/action or queue full)");
                }
            }
        } else if (strncmp(s_cmd_line, "cfg ", 4) == 0) {
            /* 串口手动下发 0x83：cfg <report_ms> <heartbeat_ms>，0 = 不改该字段 */
            unsigned long r = 0, h = 0;
            int n = sscanf(s_cmd_line + 4, "%lu %lu", &r, &h);
            if (n < 1 || (r == 0 && h == 0)) {
                reply("usage: cfg <report_ms> <heartbeat_ms>  (0 = keep)");
            } else if (gw_link_send_config((uint32_t)r, (uint32_t)h)) {
                reply("0x83 config sent: report_ms=%lu heartbeat_ms=%lu", r, h);
            } else {
                reply("0x83 send failed");
            }
        } else if (strncmp(s_cmd_line, "ts ", 3) == 0) {
            /* 串口手动下发 0x82 时间同步：ts <unix_ts>（不等 NTP） */
            unsigned long t = strtoul(s_cmd_line + 3, NULL, 10);
            if (t == 0) {
                reply("usage: ts <unix_ts>");
            } else if (gw_link_send_time_sync((uint32_t)t)) {
                reply("0x82 time sync sent: ts=%lu", t);
            } else {
                reply("0x82 send failed");
            }
        } else if (strcmp(s_cmd_line, "status") == 0) {
            print_status();
        } else if (strcmp(s_cmd_line, "help") == 0) {
            reply("commands: ai | mode [cloud|ai] | cmd <ch> on|off|toggle [ms] | "
                  "cfg <rep_ms> <hb_ms> | ts <unix_ts> | status | help");
        } else {
            reply("unknown command: %s (try: ai / status / help)", s_cmd_line);
        }
    }
}

static const char *reset_reason_str(esp_reset_reason_t r)
{
    switch (r) {
    case ESP_RST_POWERON:   return "poweron";
    case ESP_RST_SW:        return "sw";
    case ESP_RST_PANIC:     return "panic";
    case ESP_RST_INT_WDT:   return "int_wdt";
    case ESP_RST_TASK_WDT:  return "task_wdt";
    case ESP_RST_WDT:       return "wdt";
    case ESP_RST_DEEPSLEEP: return "deepsleep";
    case ESP_RST_BROWNOUT:  return "brownout";
    default:                return "other";
    }
}

extern "C" void app_main(void)
{
    printf("\r\n");
    LOG_I("====================================================");
    LOG_I("ESP32-S3 N16R8 gateway (ESP-IDF)  fw=%s", GW_VERSION);
    LOG_I("reset reason: %s  psram: %s  heap free: %lu",
          reset_reason_str(esp_reset_reason()), psram_found() ? "yes" : "no",
          (unsigned long)esp_get_free_heap_size());
    LOG_I("====================================================");

    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    gw_wifi_init();
    gw_link_init();
    gw_cloud_init();
    gw_ai_init();
    gw_mode_init();     /* 读取 NVS 保存的模式（默认 GW_DEFAULT_MODE） */

    /* 任务看门狗（FR-E-14）：主循环每到一轮喂一次狗，5s 不喂狗 → TWDT panic 复位 */
    esp_task_wdt_add(NULL);

    for (;;) {
        esp_task_wdt_reset();
        gw_wifi_poll();
        time_poll();
        gw_link_poll();     /* STM32 串口帧收发、指令超时重发、0x82 时间同步 */
        gw_cloud_poll();    /* 新大陆云平台连接、上报、命令、断网缓存补传 */
        serial_poll();      /* 调试串口：ai / status / help */
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}
