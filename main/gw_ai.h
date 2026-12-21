/*
 * gw_ai.h —— 把传感器数据上传给 AI 分析，解析 AI 下发的继电器指令并回传 STM32
 *  - 独立任务（core 0）里做 HTTPS 请求，不阻塞串口/云平台主循环
 *  - 周期自动分析（AI_ANALYZE_PERIOD_MS）+ 手动触发（云端 apitag=ai / 串口输入 ai）
 */
#ifndef GW_AI_H
#define GW_AI_H

#include <stdbool.h>

void gw_ai_init(void);
void gw_ai_request_now(void);      /* 请求立即分析一次（线程安全，置标志即可） */
bool gw_ai_configured(void);       /* AI_API_KEY / AI_API_URL 已填（非空且非占位符） */
bool gw_ai_busy(void);
const char *gw_ai_last_result(void);

#endif /* GW_AI_H */
