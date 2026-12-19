#include "gw_mode.h"
#include "config.h"
#include "gw_log.h"
#include "gw_cloud.h"
#include "gw_ai.h"

#include "nvs.h"
#include "nvs_flash.h"

static int s_mode = GW_MODE_CLOUD;

void gw_mode_init(void)
{
    s_mode = GW_DEFAULT_MODE;
    nvs_handle_t h;
    if (nvs_open("gw", NVS_READONLY, &h) == ESP_OK) {
        int32_t v = GW_DEFAULT_MODE;
        if (nvs_get_i32(h, "mode", &v) == ESP_OK) {
            if (v == GW_MODE_CLOUD || v == GW_MODE_AI) s_mode = (int)v;
        }
        nvs_close(h);
    }
    LOG_I("mode: %s (default=%d)", gw_mode_name(), GW_DEFAULT_MODE);
    if (s_mode == GW_MODE_AI) {
        gw_cloud_on_disable();
        gw_ai_request_now();                  /* 进 AI 模式先分析一次 */
    } else {
        gw_cloud_on_enable();
    }
}

int gw_mode_get(void) { return s_mode; }

bool gw_mode_set(int mode)
{
    if (mode != GW_MODE_CLOUD && mode != GW_MODE_AI) return false;
    if (mode != s_mode) {
        s_mode = mode;
        nvs_handle_t h;
        if (nvs_open("gw", NVS_READWRITE, &h) == ESP_OK) {
            nvs_set_i32(h, "mode", (int32_t)mode);
            nvs_commit(h);
            nvs_close(h);
        }
        LOG_I("mode switched -> %s (saved to NVS)", gw_mode_name());
        if (mode == GW_MODE_AI) {
            gw_cloud_on_disable();
            gw_ai_request_now();
        } else {
            gw_cloud_on_enable();
        }
    }
    return true;
}

bool gw_mode_is_cloud(void) { return s_mode == GW_MODE_CLOUD; }
bool gw_mode_is_ai(void)    { return s_mode == GW_MODE_AI; }

const char *gw_mode_name(void)
{
    return (s_mode == GW_MODE_AI) ? "ai" : "cloud";
}
