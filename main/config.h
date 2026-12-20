/*
 * config.h —— ESP32-S3 网关全部可调配置（对应需求文档 FR-E-11）
 *
 * 所有凭据/地址/引脚/周期都集中在这里，业务代码里不要再出现硬编码常量。
 * 凭据请勿提交到版本库（需求文档 3.2）。
 */
#ifndef GW_CONFIG_H
#define GW_CONFIG_H

/* ===================== 0. 版本 ===================== */
#define GW_VERSION "1.0.0"

/* 运行模式默认值（'mode'可以查看当前的运行模式，可在串口用 `mode cloud` / `mode ai` 运行中切换，切换结果存 NVS，重启保持）：
 *   0 = 新大陆云平台模式：ESP32 连新大陆云平台，周期上报 + 接收平台命令；AI 不自动跑
 *   1 = AI 模式：ESP32 不连新大陆云平台，周期把数据发给 AI 分析并下发继电器指令
 * 两种模式下与 STM32 的串口链路、心跳应答、时间同步都一样工作；
 * 串口输入 `ai`（或云命令 apitag=ai）可随时手动触发一次 AI 分析，不分模式。
 */
#define GW_DEFAULT_MODE           0

/* ===================== 1. WiFi ===================== */
#define WIFI_SSID                 "xixi"     /* 2.4GHz WiFi 名称 */
#define WIFI_PASS                 "zhrmghgws1949" /* WiFi 密码 */
#define WIFI_CONNECT_TIMEOUT_MS   15000u               /* 单次连接尝试最长等待 */
#define WIFI_BACKOFF_MIN_MS       2000u                /* 重连指数退避下限 */
#define WIFI_BACKOFF_MAX_MS       60000u               /* 重连指数退避上限（需求 FR-E-02） */

/* ===================== 2. 新大陆物联网云平台（TCP 8600） =====================
 * 协议见《设备接入协议-TCP.doc》：平台 ndp.nlecloud.com:8600，JSON 报文。
 * 在平台上添加设备（通讯协议选 TCP）后，记下 设备标识(device) 与 传输密钥(SecretKey)。
 */
#define CLOUD_HOST                "ndp.nlecloud.com"
#define CLOUD_PORT                8600
#define CLOUD_DEVICE              "WTC_1145"            /* 平台上的设备标识 device（项目 127993 设备 100008249） */
#define CLOUD_KEY                 "abbc6f1dd2d5498f9a8e28cf663ef994" /* 设备传输密钥 SecretKey */
#define CLOUD_VER                 "v1.1"                /* 连接请求里的 ver */

/* 鉴权方式（协议第 4 章）：
 *   0 = 方式1 普通鉴权：key 直接填 SecretKey
 *   1 = 方式2 安全鉴权：key = device&projectId&sha256&timestamp&sha256(device+projectId+sha256+timestamp+SecretKey)
 *       需要 NTP 对时成功，并填 CLOUD_PROJECT_ID
 */
#define CLOUD_AUTH_MODE           0
#define CLOUD_PROJECT_ID          ""                    /* 安全鉴权时填平台项目 ID */
#define CLOUD_TOKEN_TTL_S         3600                  /* 安全鉴权 token 有效期（秒） */

#define CLOUD_PING_INTERVAL_MS    25000u                /* 心跳 "$#AT#" 间隔（平台 60s 无交互会断） */
#define CLOUD_RECONNECT_MIN_MS    2000u                 /* TCP 断线重连退避下限 */
#define CLOUD_RECONNECT_MAX_MS    60000u                /* TCP 断线重连退避上限 */
#define CLOUD_AUTH_TIMEOUT_MS     10000u                /* 等待 CONN_RESP 超时 */
#define CLOUD_PUSH_MIN_INTERVAL_MS 20u                  /* 两次上报之间最小间隔（防止刷爆平台） */

/* 平台数据点（apitag）标识：与平台上设备 WTC_1145 的“智慧农业_12”模板 12 个点一致
 * （平台 API 里这 12 个都列在 Sensors，Actuators 为空）。
 *   传感器（只上报）：DHT11_temp / DHT11_hum / SR501_1 / SR501_2 / Land_1~3
 *   继电器状态点    ：Key_LED / Key_Buzzer / Key_water1 / Key_water2 / Key_5
 *                     （模板标“上报和下发”，但平台目前只把它们当上报点存值；
 *                      如果平台以后把它们建成执行器，t=5 以这些 apitag 下发也能工作）
 * 平台没有“人体红外位图 / relay_state / online”这几个点，上报 datas 里不发它们。 */
#define DP_TEMP                   "DHT11_temp"   /* 温度（DHT11模块1，浮点） */
#define DP_HUMI                   "DHT11_hum"    /* 湿度（DHT11模块2，浮点） */
#define DP_SOIL1                  "Land_1"       /* 土壤湿度1（浮点） */
#define DP_SOIL2                  "Land_2"       /* 土壤湿度2（整数） */
#define DP_SOIL3                  "Land_3"       /* 土壤湿度3（浮点） */
#define DP_HUMAN1                 "SR501_1"      /* 人体红外1（布尔） */
#define DP_HUMAN2                 "SR501_2"      /* 人体红外2（布尔） */
#define DP_RELAY_CH1              "Key_LED"      /* 继电器1（布尔，平台当前仅上报） */
#define DP_RELAY_CH2              "Key_Buzzer"   /* 继电器2 */
#define DP_RELAY_CH3              "Key_water1"   /* 继电器3 */
#define DP_RELAY_CH4              "Key_water2"   /* 继电器4 */
#define DP_RELAY_CH5              "Key_5"        /* 继电器5 */

/* 平台命令 apitag 约定（t=5 命令请求）：
 *   Key_LED / Key_Buzzer / Key_water1 / Key_water2 / Key_5（即 DP_RELAY_CH1..5）
 *                        data = 1/0/"on"/"off"/true/false/{"action":"on","duration_ms":0}
 *   以下扩展命令名平台没建执行器，可用调试工具/API 直接下发：
 *   relay_all / relay    data 同上，ch=0 全部通道
 *   relay_state          data = 位图数字 0~31（逐路比较后只下发有变化的通道）
 *   config               data = {"report_ms":5000,"heartbeat_ms":10000} → 转 0x83 下发 STM32
 *   ai / ai_ask          data 任意 → 立即触发一次 AI 分析
 */
#define CLOUD_TAG_AI              "ai"                  /* 触发 AI 的 apitag（ai / ai_ask / ai_trigger 均可） */
#define CLOUD_TAG_CONFIG          "config"
#define DP_RELAY_ALL              "relay_all"           /* 扩展命令名：全部继电器 on/off */
#define DP_RELAY_STATE            "relay_state"         /* 扩展命令名：位图 0~31 */

/* 断网缓存（需求 FR-E-08）：缓存最近 N 条上报数据，重连后按时间顺序补传 */
#define OFFLINE_CACHE_MAX         200
#define OFFLINE_CACHE_ITEM_LEN    240                   /* 每条 datas JSON 最大长度（超长截断） */

/* ===================== 3. AI 分析（OpenAI 兼容 Chat Completions 接口） =====================
 * 只需填 AI_API_KEY；如果换服务商，改 AI_API_URL / AI_MODEL 即可。常用预设：
 *   DeepSeek : "https://api.deepseek.com/chat/completions"                          "deepseek-chat"
 *   OpenAI   : "https://api.openai.com/v1/chat/completions"                         "gpt-4o-mini"
 *   通义千问 : "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions" "qwen-plus"
 *   豆包     : "https://ark.cn-beijing.volces.com/api/v3/chat/completions"          "（方舟推理接入点 ID）"
 *   智谱     : "https://open.bigmodel.cn/api/paas/v4/chat/completions"              "glm-4-flash"
 */
#define AI_API_URL                "https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions"       /* 填你的服务商 URL（兼容 OpenAI Chat Completions） */       /* 填你的服务商 URL */
#define AI_API_KEY                "sk-ws-H.XLIRDRL.UDVf.MEUCIHE902Gnzn2wiyPljn60jYoo1tLk9eBzMP2kstoWBe3YAiEAgGUidsaGIpj7dP0tkE_8KmK_TW1MxA865u5CDzgRtTo"                    /* 填你的 API 密钥（sk-...） */
#define AI_API_URL                "AI_API_URL"                 /* 填你的 AI 接口 URL（DeepSeek/OpenAI/通义千问/豆包/智谱 等） */
#define AI_API_KEY                "AI_API_KEY"                    /* 填你的 API 密钥（sk-...） */
#define AI_MODEL                  "deepseek-v4.1-flash-1214"
#define AI_ANALYZE_PERIOD_MS      60000u                /* 周期自动分析间隔；0 = 只手动触发 */
#define AI_HTTP_TIMEOUT_MS        20000u                /* HTTPS 请求超时 */
#define AI_MAX_TOKENS             400
#define AI_TEMPERATURE            0.2f
#define AI_MAX_CMDS_PER_CALL      5                     /* 单次 AI 返回最多执行几条指令 */
#define AI_DUP_WINDOW_MS          30000u                /* 同一 AI 指令在窗口内不重复执行 */
#define AI_SENSOR_MAX_AGE_MS      30000u                /* 传感器数据超过该时间不再发给 AI */

/* AI 系统提示词：告诉 AI 输入数据的含义、可以下发什么指令、输出格式 */
#define AI_SYSTEM_PROMPT \
    "你是一个物联网网关的自动决策助手。输入是 STM32 采集的一帧环境数据 JSON：" \
    "\"temp\" 温度(℃)，\"humi\" 湿度(%)，\"soil1\"~\"soil3\" 三路土壤湿度(0~100)，" \
    "\"human1\"/\"human2\" 两路人体红外(1=检测到人)，" \
    "\"relay\" 是 5 路继电器当前状态数组(1=吸合)，\"relay_state\" 是位图。\n" \
    "你可以控制 5 路继电器：ch=1~5 表示单路，ch=0 表示全部；" \
    "action 取 \"on\"/\"off\"/\"toggle\"；duration_ms 为多少毫秒后自动断开，0 表示保持。\n" \
    "请根据数据判断是否需要操作继电器（例如土壤过干可开启对应浇水继电器并设置 duration_ms，" \
    "检测到人可开灯/报警继电器等；如果没有必要操作，就返回空数组，不要乱动）。\n" \
    "只输出一个 JSON 对象，不要输出任何解释文字、不要用 markdown 代码块，格式如下：\n" \
    "{\"commands\":[{\"ch\":1,\"action\":\"on\",\"duration_ms\":0}],\"reason\":\"一句话说明原因\"}"

/* ===================== 4. STM32 <-> ESP32 串口 =====================
 * STM32 UART5：PC12(TX) / PD2(RX)，115200 8N1，3.3V TTL，必须共地。
 * 交叉接线：ESP32 的 RX 接 STM32 PC12(TX)；ESP32 的 TX 接 STM32 PD2(RX)。
 */
#define STM32_UART_RX_PIN         18                    /* ESP32-S3 GPIO18 <- STM32 PC12(TX) */
#define STM32_UART_TX_PIN         17                    /* ESP32-S3 GPIO17 -> STM32 PD2(RX)  */
#define STM32_UART_BAUD           115200
#define STM32_UART_RX_BUF         2048                  /* 软件接收缓冲（避免 loop 忙时丢帧） */

/* ===================== 5. 网关协议参数 ===================== */
#define LINK_CMD_ACK_TIMEOUT_MS   1000u                 /* 0x81 发出后等 0x03 ACK 的超时 */
#define LINK_CMD_MAX_RETRIES      3                     /* 超时重发次数（需求 R-7.1.4） */
#define LINK_CMD_EXEC_TIMEOUT_MS  2000u                 /* 收到 ACK 后等 0x04 执行结果的超时 */
#define LINK_TIME_SYNC_PERIOD_MS  60000u                /* 0x82 时间同步周期 */
#define LINK_STM32_TIMEOUT_MS     30000u                /* 超过该时间没收到 STM32 帧视为离线 */
#define LINK_CMD_QUEUE_LEN        8                     /* 待执行指令队列长度 */
#define LINK_TX_SEQ_START         0x0001u               /* 下行帧 seq 起始值 */
#define GW_CMD_DURATION_MAX_MS    86400000L             /* 继电器定时断开上限：24h（0x81 duration_ms 限幅，云端/AI 共用） */

/* ===================== 6. NTP 对时（为 0x82 时间同步提供可信时间戳） ===================== */
#define NTP_SERVER1               "ntp.aliyun.com"
#define NTP_SERVER2               "cn.pool.ntp.org"
#define NTP_SERVER3               "pool.ntp.org"

/* ===================== 7. 日志分级（需求 FR-E-13） ===================== */
#define GW_LOG_LVL_E              0
#define GW_LOG_LVL_W              1
#define GW_LOG_LVL_I              2
#define GW_LOG_LVL_D              3
#ifndef GW_LOG_LEVEL
#define GW_LOG_LEVEL              GW_LOG_LVL_I         /* 发布时可改成 GW_LOG_LVL_W 关闭 INFO/DEBUG */
#endif

#endif /* GW_CONFIG_H */
