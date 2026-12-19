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
    printf("stm32 link  : %s  last_rx=%lu ms ago\r\n",
           gw_link_stm32_alive() ? "alive" : "offline",
           (unsigned long)(millis() - gw_link_last_rx_ms()));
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
           AI_API_KEY[0] ? "set" : "EMPTY", gw_ai_busy() ? 1 : 0, gw_ai_last_result());
    printf("heap        : free=%lu  psram=%s\r\n", (unsigned long)esp_get_free_heap_size(),
           psram_found() ? "yes" : "no");
    printf("==================\r\n");
    fflush(stdout);
}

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
            printf("mode: %s  (use: mode cloud | mode ai)\r\n", gw_mode_name());
            fflush(stdout);
        } else if (strncmp(s_cmd_line, "mode ", 5) == 0) {
            const char *arg = s_cmd_line + 5;
            while (*arg == ' ') arg++;
            if (strcasecmp(arg, "cloud") == 0) {
                gw_mode_set(GW_MODE_CLOUD);
                printf("mode -> %s\r\n", gw_mode_name());
                fflush(stdout);
            } else if (strcasecmp(arg, "ai") == 0) {
                gw_mode_set(GW_MODE_AI);
                printf("mode -> %s\r\n", gw_mode_name());
                fflush(stdout);
            } else {
                printf("usage: mode | mode cloud | mode ai\r\n");
                fflush(stdout);
            }
        } else if (strcmp(s_cmd_line, "status") == 0) {
            print_status();
        } else if (strcmp(s_cmd_line, "help") == 0) {
            printf("commands: ai | mode [cloud|ai] | status | help\r\n");
            fflush(stdout);
        } else {
            printf("unknown command: %s (try: ai / status / help)\r\n", s_cmd_line);
            fflush(stdout);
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

    /* 任务看门狗（FR-E-14）：主循环 5s 不喂狗 → panic 复位（同 Arduino 版 enableLoopWDT） */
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
