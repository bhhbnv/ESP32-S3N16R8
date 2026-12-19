/*
 * gw_mode.h —— 运行模式（新大陆云平台 / AI）切换与 NVS 持久化
 *   串口命令：mode          → 查询当前模式
 *             mode cloud    → 切到新大陆云平台模式
 *             mode ai       → 切到 AI 模式
 *   切换结果写入 NVS（命名空间 "gw"，键 "mode"），重启保持；
 *   首次上电（NVS 无记录）用 config.h 的 GW_DEFAULT_MODE。
 */
#ifndef GW_MODE_H
#define GW_MODE_H

#include <stdbool.h>

#define GW_MODE_CLOUD 0   /* 新大陆云平台模式 */
#define GW_MODE_AI    1   /* AI 模式 */

void        gw_mode_init(void);
int         gw_mode_get(void);
bool        gw_mode_set(int mode);   /* 切换并保存，返回是否成功 */
bool        gw_mode_is_cloud(void);
bool        gw_mode_is_ai(void);
const char *gw_mode_name(void);      /* "cloud" / "ai" */

#endif /* GW_MODE_H */
