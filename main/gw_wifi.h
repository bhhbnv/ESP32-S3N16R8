/*
 * gw_wifi.h —— WiFi STA 连接管理（指数退避重连）+ NTP 对时
 * ESP-IDF 版：esp_wifi/esp_event/esp_netif/esp_sntp
 */
#ifndef GW_WIFI_H
#define GW_WIFI_H

#include <stdbool.h>
#include <stdint.h>

void gw_wifi_init(void);
void gw_wifi_poll(void);

bool        gw_wifi_is_connected(void);
const char *gw_wifi_ip_str(void);
int         gw_wifi_rssi(void);

#endif /* GW_WIFI_H */
