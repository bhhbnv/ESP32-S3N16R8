/*
 * gw_log.h —— 串口分级日志（ERROR / WARN / INFO / DEBUG）
 * 通过 config.h 里的 GW_LOG_LEVEL 控制输出级别。
 * ESP-IDF 版：日志走 stdout（默认控制台 UART0 → CH343，115200）。
 */
#ifndef GW_LOG_H
#define GW_LOG_H

#include <stdio.h>
#include <stdint.h>
#include "esp_timer.h"
#include "config.h"

/* 与 Arduino 的 millis() 同语义：开机以来的毫秒数（32 位，约 49.7 天回绕） */
static inline uint32_t millis(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

#define LOG_E(fmt, ...) do { if (GW_LOG_LEVEL >= GW_LOG_LVL_E) { printf("[%8lu][E] " fmt "\r\n", (unsigned long)millis(), ##__VA_ARGS__); fflush(stdout); } } while (0)
#define LOG_W(fmt, ...) do { if (GW_LOG_LEVEL >= GW_LOG_LVL_W) { printf("[%8lu][W] " fmt "\r\n", (unsigned long)millis(), ##__VA_ARGS__); fflush(stdout); } } while (0)
#define LOG_I(fmt, ...) do { if (GW_LOG_LEVEL >= GW_LOG_LVL_I) { printf("[%8lu][I] " fmt "\r\n", (unsigned long)millis(), ##__VA_ARGS__); fflush(stdout); } } while (0)
#define LOG_D(fmt, ...) do { if (GW_LOG_LEVEL >= GW_LOG_LVL_D) { printf("[%8lu][D] " fmt "\r\n", (unsigned long)millis(), ##__VA_ARGS__); fflush(stdout); } } while (0)

#endif /* GW_LOG_H */
