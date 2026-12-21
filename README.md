# ESP32-S3-N16R8 网关（STM32 ↔ 新大陆云平台 ↔ AI）— ESP-IDF 版

本工程是《新大陆云平台网关接入需求文档》的 **ESP32 侧** 实现：
ESP32-S3 通过串口接 STM32F407 的预留 WiFi 端口（UART5），把 STM32 的传感器数据上报到新大陆物联网云平台，
接收云平台下发的继电器指令并转成 0x81 帧交给 STM32 执行，同时支持把数据发给 AI 分析、由 AI 下发继电器指令回传 STM32。

- 开发框架：**ESP-IDF v5.3.6**（2026-12-19 晚从 Arduino 版迁移，Arduino 版文件已删），用 **VS Code + ESP-IDF 扩展**开发
- 只用 IDF 自带组件（esp_wifi / esp_event / esp_netif / esp_sntp / lwip / esp_http_client + mbedtls 证书包 / json(cJSON) / nvs_flash / esp_driver_uart / esp_timer / esp_task_wdt），无额外组件依赖
- 代码结构（全在 `main/`）：

| 文件 | 作用 |
| --- | --- |
| `main/main.cpp` | 入口 `app_main`：NVS 初始化、各模块 init、主循环、调试串口命令、任务看门狗 |
| `main/config.h` | **所有配置集中在这里**（WiFi、新大陆设备凭据、AI 密钥、引脚、周期、数据点标识） |
| `main/gw_protocol.h/.cpp` | 二进制帧格式（0xAA 0x55…CRC16/MODBUS）+ 字节流解析状态机 + cJSON 工具 |
| `main/gw_link.h/.cpp` | 与 STM32 的串口链路（UART1 driver）：0x01/0x02/0x03/0x04 接收，0x81/0x82/0x83/0x84 发送，ACK 超时重发、命令队列 |
| `main/gw_cloud.h/.cpp` | 新大陆云平台 TCP 客户端（lwIP socket，t=1/2/3/4/5/6、`$#AT#`/`$OK##`）、断网缓存 200 条、cmdid 去重 |
| `main/gw_ai.h/.cpp` | AI 分析任务（esp_http_client HTTPS，OpenAI 兼容接口），解析 AI 返回的 `commands` 并下发 STM32 |
| `main/gw_mode.h/.cpp` | 运行模式切换（cloud / ai），NVS 持久化 |
| `main/gw_wifi.h/.cpp` | WiFi STA 连接管理（指数退避重连）+ SNTP 对时 |
| `main/gw_sha256.h/.cpp` | 自带 SHA-256（云平台安全鉴权用，仅 `CLOUD_AUTH_MODE=1` 时编译） |
| `main/gw_log.h` | LOG_E/W/I/D 分级日志（printf → UART0 控制台）+ `millis()` |
| `sdkconfig.defaults` | 板型默认配置（16MB Flash / OPI PSRAM / 240MHz / 1000Hz / WDT panic 等） |
| `partitions.csv` | 分区表：nvs 0x9000/24K、phy 0xF000/4K、factory 0x10000/**3MB** |
| `ESP32-S3N16R8配置使用情况.xlsx` | 端口映射表（Sheet1 端口分配 / Sheet2 接口与串口，版式同 STM32 的配置使用情况表） |

---

## 1. 接线

| STM32F407（UART5） | 方向 | ESP32-S3-N16R8 | 说明 |
| --- | --- | --- | --- |
| PC12（UART5_TX） | → | GPIO18（RX） | 交叉接 |
| PD2（UART5_RX） | ← | GPIO17（TX） | 交叉接 |
| GND | — | GND | **必须共地** |
| 3V3 | — | — | 建议 ESP32 用 USB 独立供电，只共地，避免 WiFi 发射时拉低电源 |

- 串口参数：**115200 8N1**，3.3V TTL（ESP32-S3 引脚不耐 5V）
- 引脚可在 `main/config.h` 的 `STM32_UART_RX_PIN` / `STM32_UART_TX_PIN` 修改
- 调试日志/命令走 UART0 控制台（GPIO43/44 → 板载 CH343 → **COM5**，115200；串口号随插拔可能变，以设备管理器为准）
- 继电器不需要 ESP32 接，全部由 STM32 控制

## 2. 编译 / 烧录（VS Code + ESP-IDF）

- 环境：ESP-IDF 扩展 2.3.0；IDF v5.3.6 在 `E:\esp\v5.3.6\esp-idf`；工具链 `C:\Espressif\tools`；target `esp32s3`
- VS Code：打开本目录（`ESP32-S3N16R8\`）→ 状态栏选目标 `esp32s3`、端口 `COM5` → Build 🔨 / Flash ⚡ / Monitor

命令行（PowerShell 7，本机实测 0 error 0 warning；串口号以设备管理器为准，当前是 COM5，随插拔可能变）：

```powershell
Set-Location 'C:\Users\PaleYonder\Desktop\FreeRTOS_LVGL_v11.3.0\ESP32-S3N16R8'
. 'C:\Espressif\tools\Microsoft.v5.3.6.PowerShell_profile.ps1'   # 激活 IDF 环境变量
idf.py build
idf.py -p COM5 flash
idf.py -p COM5 monitor        # 115200 日志/命令，Ctrl+] 退出
```

板型选项不用点 menuconfig，都在 `sdkconfig.defaults`（16MB Flash、8MB OPI PSRAM、`partitions.csv` 3MB app、240MHz、FreeRTOS 1000Hz、主任务栈 8KB、TWDT panic、SNTP 3 服务器）。改了 `sdkconfig.defaults` 后删掉 `sdkconfig` 重新 build 即可生效。

构建结果（2026-12-21，`main` 分支审计整改后重建）：`ESP32-S3N16R8.bin` 1,031,120 B（0xfbbd0，3MB 分区剩 67%）。烧录布局：0x0 bootloader / 0x8000 partition-table / 0x10000 app（dio 80m 16MB）。

## 3. 配置（全部在 `main/config.h`）

必须修改的几项：

| 宏 | 填什么 |
| --- | --- |
| `WIFI_SSID` / `WIFI_PASS` | 2.4GHz WiFi 名称/密码（已填） |
| `CLOUD_DEVICE` | 新大陆云平台上的**设备标识**（已填：`WTC_1145`，项目 127993 设备 100008249） |
| `CLOUD_KEY` | 平台添加设备时生成的**传输密钥 SecretKey**（普通鉴权方式，已填） |
| `AI_API_KEY` | AI 服务商的 API 密钥（`main`/HEAD 为占位符 `AI_API_KEY`，是有意脱敏；要跑 AI 模式需本地填 URL/KEY 且**勿提交**，12-20 实测用的是本地填了真值的树。`AI_API_URL` 用阿里云百炼兼容模式 `https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions`，`AI_MODEL`=`deepseek-v4.1-flash-1214`）；空串或占位符按未配置处理 |

可选：

- AI 服务商当前是阿里云百炼兼容模式（`AI_API_URL` = `https://dashscope.aliyuncs.com/compatible-mode/v1/chat/completions`，`AI_MODEL` = `deepseek-v4.1-flash-1214`）。换别家只改这两个宏，预设见 `config.h` 注释（DeepSeek / OpenAI / 通义千问 / 豆包 / 智谱）。
- `AI_ANALYZE_PERIOD_MS`：AI 自动分析周期，默认 60000ms（60s）；设 0 关闭周期分析，仅手动触发。
- `CLOUD_AUTH_MODE`：0=普通鉴权（默认）；1=安全鉴权（需同时填 `CLOUD_PROJECT_ID`，依赖 NTP 对时）。
- 数据点标识 `DP_*` 映射到平台设备 WTC_1145 原有的“智慧农业_12”模板点：`DHT11_temp`/`DHT11_hum`/`Land_1~3`/`SR501_1~2`、`Key_LED`/`Key_Buzzer`/`Key_water1`/`Key_water2`/`Key_5`；必须与平台上的标识**完全一致**。

## 4. 新大陆云平台侧

按《设备接入协议-TCP.doc》（V1.4）：

- 地址：`ndp.nlecloud.com:8600`（TCP，明文），项目内设备「通讯协议」选 **TCP**
- 连接：`{"t":1,"device":"<设备标识>","key":"<SecretKey>","ver":"v1.1"}` → 平台回 `{"t":2,"status":0}` 算上线
- 上报：`{"t":3,"datatype":1,"datas":{...},"msgid":N}` → 平台回 `t=4` 确认
- 命令：平台下发 `{"t":5,"cmdid":"...","apitag":"...","data":...}` → ESP32 转 0x81 给 STM32，执行完回 `{"t":6,"cmdid":"...","status":0/1,"data":{...}}`
- 心跳：ESP32 每 25s 发 `$#AT#`，平台回 `$OK##`（平台 60s 无交互会断连接）

**平台设备 WTC_1145 上现有的数据点（“智慧农业_12”模板，12 个）**：

- 传感器（只上报）：`DHT11_temp`（温度）、`DHT11_hum`（湿度）、`SR501_1`/`SR501_2`（人体红外1/2）、`Land_1~3`（土壤湿度1~3）
- 继电器状态点：`Key_LED`、`Key_Buzzer`、`Key_water1`、`Key_water2`、`Key_5`（继电器1~5；模板里标“上报和下发”，但平台 API 里它们列在 Sensors、Actuators 为空，目前只能当上报点）

代码 `DP_*` 已映射到以上 12 个标识，`sensor_to_datas()` 只上报这 12 个点。

**命令 apitag 约定**：

| apitag | data 示例 | 作用 |
| --- | --- | --- |
| `Key_LED` ~ `Key_5`（`DP_RELAY_CH1~5`） | `true`/`false` / `1`/`0` / `"on"`/`"off"` / `{"action":"on","duration_ms":0}` | 单路继电器 1~5 |
| `relay_all` 或 `relay` | 同上 | 全部通道（ch=0，扩展名，平台未建执行器） |
| `relay_state` | 位图数字 `0~31` | 逐路比较，只下发有变化的通道（扩展名） |
| `config` | `{"report_ms":5000,"heartbeat_ms":10000}` | 转 0x83 配置下发 STM32（扩展名） |
| `ai` / `ai_ask` / `ai_trigger` | 任意 | 立即触发一次 AI 分析（扩展名） |

> 如果平台把上传的某个 apitag 判为未定义导致 `t=4 status=1`，把 `config.h` 里对应的 `DP_*` 改成平台上实际的名字。

### 4.1 两种运行模式与切换（新大陆云平台 / AI）

ESP32 网关有**两种互斥的运行模式**，串口（115200）直接切换，无需重新编译：

| 命令 | 说明 |
| --- | --- |
| `mode` | 查询当前模式 |
| `mode cloud` | 切到**新大陆云平台模式**：连新大陆平台，周期上报、接收平台命令 |
| `mode ai` | 切到 **AI 模式**：不连新大陆平台，周期把数据发给 AI 分析并下发继电器指令 |

- 切换结果写入 NVS（命名空间 `gw`，键 `mode`），**重启后保持**；首次上电用 `config.h` 的 `GW_DEFAULT_MODE`（默认 0 = 云平台模式；改成 1 = AI 模式）。
- 两种模式下与 STM32 的串口链路、0x84 心跳应答、0x82 时间同步都一样工作。
- 云平台模式下 AI 不自动跑，但仍可在串口输入 `ai`（或云平台下发 apitag=`ai`）手动触发一次 AI 分析。
- AI 模式下云平台连接被断开且不再重连，`0x84` 的 `online` 为 0；状态行显示 `cloud : disconnected (disabled in ai mode)`。

## 5. AI 分析功能

- 运行在独立 FreeRTOS 任务 `gw_ai`（core 0，优先级 1，栈 16KB），HTTPS 请求不阻塞串口/云平台主循环
- 触发方式：
  1. **周期自动**：每 `AI_ANALYZE_PERIOD_MS`（默认 60s）把最新一帧传感器数据发给 AI（仅 AI 模式）
  2. **云端触发**：平台下发 `apitag = ai`（或 `ai_ask`）的命令
  3. **串口手动**：串口终端输入 `ai` 回车
- 发给 AI 的内容（JSON）：`temp/humi/soil1~3/human/human1/human2/relay[5]/relay_state`
- 系统提示词（`AI_SYSTEM_PROMPT`）要求 AI **只输出**：
  ```json
  {"commands":[{"ch":1,"action":"on","duration_ms":0}],"reason":"原因"}
  ```
- ESP32 解析 `commands`：校验 ch(0~5)、action(on/off/toggle)、duration_ms，已处于目标状态的不重复下发，同一指令 30s 内不重复执行；
  然后生成 `cmd_id = ai-<unix秒>-<序号>`，按 0x81 下发 STM32 → 等 0x03 ACK → 收 0x04 执行结果并打印日志
- HTTPS 用 `esp_http_client` + `esp_crt_bundle_attach`（IDF 内置根证书包校验服务器证书）
- 没配 `AI_API_KEY` 时 AI 功能自动禁用，不影响网关功能

## 6. 与 STM32 的帧协议（与 STM32 侧 `bsp_wifi_uart` 一致）

```
| 0xAA 0x55 | ver=0x01 | type 1B | seq 2B 大端 | len 2B 大端 | payload JSON (≤1024) | CRC16 2B 小端 |
CRC-16/MODBUS（初值 0xFFFF，多项式 0xA001），覆盖 ver ~ payload
```

| type | 方向 | 说明 |
| --- | --- | --- |
| 0x01 | STM32→ESP32 | 传感器数据（约 5s + 变化立即），进上报缓存 |
| 0x02 | STM32→ESP32 | 心跳（10s），收到必回 0x84 `{"online":0/1,"mode":0/1}` |
| 0x03 | STM32→ESP32 | ACK/NACK，**seq 沿用 0x81 的 seq**，按 seq 匹配 |
| 0x04 | STM32→ESP32 | 执行结果（含 state），按 cmd_id 匹配 |
| 0x05 | STM32→ESP32 | 运行模式切换 `{"mode":0/1}`（0=cloud 1=ai），等价串口 `mode cloud`/`mode ai`；切换成功后立即主动回一条 0x84 `{"online":N,"mode":N}`（STM32 侧据此确认并停止重发；mode 非法只告警不回包） |
| 0x81 | ESP32→STM32 | 指令 `{"cmd_id","ts","ch","action","duration_ms"}`，1s 无 ACK 重发，最多 3 次 |
| 0x82 | ESP32→STM32 | 时间同步 `{"ts":unix秒}`，NTP 对时成功后每 60s 发一次 |
| 0x83 | ESP32→STM32 | 配置 `{"report_ms","heartbeat_ms"}` |
| 0x84 | ESP32→STM32 | 心跳应答 `{"online":0/1,"mode":0/1}` |

## 7. 调试

串口终端（115200）输入：

- `status`：打印 模式 / WiFi / 云平台 / STM32 链路（含 last_rx、frames_ok、crc_err）/ 传感器 / STM32 固件 / AI / 堆内存 状态
- `mode` / `mode cloud` / `mode ai`：查询 / 切换运行模式（见 4.1）
- `ai`：立即触发一次 AI 分析
- `cmd <ch 0-5> <on|off|toggle> [duration_ms]`：手动下发 0x81 继电器指令（ch=0 全部；WiFi/云没配时联调 STM32 用）
- `cfg <report_ms> <heartbeat_ms>`：手动下发 0x83 配置（0=不改该字段）
- `ts <unix_ts>`：手动下发 0x82 时间同步（不等 NTP）
- `help`：命令列表

日志级别由 `config.h` 的 `GW_LOG_LEVEL` 控制（`GW_LOG_LVL_I`=默认，`GW_LOG_LVL_W`=只看警告/错误，`GW_LOG_LVL_D`=最详细）。

上电后预期日志顺序：IDF 启动日志（PSRAM 8192K、240MHz）→ `ESP32-S3 N16R8 gateway (ESP-IDF) fw=1.0.0` → `STM32 UART1 ready` → `offline cache ready ... in PSRAM` → `AI task started` → `mode: cloud (default=0)` → `WiFi connecting ...` → `WiFi connected` → `NTP sync started` → `cloud connecting ...` → `cloud ONLINE` → `cloud PUSH ...`；
看到 `STM32 link UP: frames_ok=N crc_err=0`、`first 0x01 from STM32: ...`、`first 0x02 heartbeat from STM32: ...` 说明和 STM32 串口已通。

## 8. 已实现的需求条目（ESP32 侧）

| 需求 | 实现位置 |
| --- | --- |
| FR-E-02 WiFi STA + 指数退避重连（2s~60s） | `gw_wifi.cpp: gw_wifi_poll()` |
| FR-E-03 串口双向、校验、超时重发、去重 | `gw_link.cpp`、`gw_protocol.cpp` |
| FR-E-04/05/06 云平台鉴权/上报/命令 | `gw_cloud.cpp` |
| FR-E-07 指令按 cmdid 去重 | `gw_cloud.cpp: dedup_*` |
| FR-E-08 断网缓存 200 条、重连按序补传（PSRAM） | `gw_cloud.cpp: cache_*` |
| FR-E-09 NTP 对时 + 0x82 下发 STM32 | `gw_wifi.cpp: start_ntp` / `gw_link.cpp: poll_time_sync` |
| FR-E-10 状态上报（心跳应答） | `gw_link.cpp`（0x84 带 online/mode；datas 里不发 online 点，平台无此点） |
| FR-E-11 参数集中在 `config.h` | `main/config.h` |
| FR-E-13 日志分级 | `gw_log.h` |
| FR-E-14 看门狗 + 复位原因日志 | `main.cpp`（`esp_task_wdt_*` + `CONFIG_ESP_TASK_WDT_PANIC`） |
| 额外：AI 分析并下发指令 | `gw_ai.cpp` |
