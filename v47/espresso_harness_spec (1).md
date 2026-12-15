# 咖啡机双芯控制系统（STM32F103 + ESP32-C3）本地 Harness 开发总规范

> **适用对象**：本地 AI 编程 Harness（如 Claude Code / Cursor / Codex 等）。
> **使用方式**：将本文件置于代码仓库根目录作为主规范（如 `AGENTS.md` 或 `CLAUDE.md`），指导 STM32 固件迁移/迭代、ESP32-C3 网关固件编写、串口通信协议对接及 GitHub Actions 自动化构建。

## 1. 系统总架构与开发流水线

本系统采用 **“双脑解耦 + 零云服务器自动化构建”** 架构：

1. **STM32（硬实时控制小脑）**：负责 20 ms 硬实时水压/转速双闭环控制、DAC 调速、安全保护与本地兜底交互，**绝不受 Wi-Fi 波动影响**。

2. **ESP32-C3（联网与交互大脑）**：负责局域网 Wi-Fi、自身无线 OTA（A/B 双分区自愈）、通过同一路串口给 STM32 无线烧录（UART ISP）、接收 20 Hz 萃取数据上传本地 NAS，并通过 WebSocket 实时推流给浏览器绘图（未来扩展类 Decent 网页可视化调曲线）。

3. **CI/CD 闭环**：`本地 Harness 开发（STM32 纯 C + ESP32 固件）` → `GitHub 备份` → `GitHub Actions 免费自动编译并发布 STM32 .hex/.bin 与 ESP32 .bin + SHA256 至 Releases` → `本地 NAS 主动拉取托管` → `ESP32 局域网拉取完成自升级与 STM32 烧录`。

## 2. 硬件拓扑与物理接线规范（严禁偏离）

### 2.1 双控硬件规格

| 项目 | STM32 主控板 | ESP32 联网板 | 
| ----- | ----- | ----- | 
| **具体型号** | 正点原子 F103 精英版（`STM32F103ZET6`） | `ESP32-C3 SuperMini`（16 脚） | 
| **内核与存储** | ARM Cortex-M3 @ 72 MHz，**无硬件 FPU**，512 KB Flash / 64 KB RAM | RISC-V 单核 @ 160 MHz，4 MB Flash / 400 KB RAM | 
| **晶振 / 逻辑电平** | 8 MHz HSE / 3.3 V 逻辑 | 内置原生 USB-C / 3.3 V 逻辑 | 
| **关键硬件约束** | `PA4`（DAC1）< 0.50 V 停转死区；`PA1` 为 3.3 V 比例型压力传感器 | **陶瓷天线存在阻抗问题，严禁满功率 Wi-Fi** | 

### 2.2 ESP32-C3 SuperMini ↔ 正点原子 F103 精英版接线表

**核心布线原则**：所有接线必须集中在 ESP32-C3 上半段（靠近 USB-C 一侧的 `GPIO4~7`），**底部靠近陶瓷天线的 `GPIO0`、`GPIO1`、`GPIO20`、`GPIO21` 全部悬空不焊排针**；避开 Strapping 启动脚 `GPIO2`、`GPIO8`（板载 LED）、`GPIO9`（BOOT 键）。

| ESP32-C3 SuperMini 引脚 | 方向 | 正点原子 F103 精英版引脚 | 硬件与软件要求 | 
| ----- | ----- | ----- | ----- | 
| **GPIO6**（映射 `UART1_TX`） | $\longrightarrow$ | **PA10**（`P3 / USART1` 右上针） | 串口指令下发 & UART ISP 烧录发送 | 
| **GPIO7**（映射 `UART1_RX`） | $\longleftarrow$ | **PA9**（`P3 / USART1` 左上针） | 接收 20 Hz 萃取数据 & 烧录应答 | 
| **GPIO4** | $\longrightarrow$ | **B0**（右下角 `BOOT` 排针下排中针） | 启动模式控制（推荐串联 1 kΩ 限流电阻，或确认接线无误后直连） | 
| **GPIO5** | $\longrightarrow$ | **NRST**（左侧 `JTAG` 20 针座第 15 脚） | 复位控制（**软件强制配置为开漏输出，或平时设为高阻输入 `INPUT`，仅复位时拉低 50–100 ms**） | 
| **GND** | $\longleftrightarrow$ | **GND** | **必须可靠共地**（可接主排针顶端或右上角 `VOUT1/2` 的 `GND`） | 
| **5V / USB-C** | $\longleftarrow$ | 独立 5 V 电源 | 使用独立「USB-A 转 USB-C 线 + 普通 5 V 充电头」或独立 24 V→5 V DC-DC 供电；**严禁与 STM32 互连 `3V3`** | 

### 2.3 上电前必做的 3 处板级硬件处理

1. **断开正点原子板载 CH340（`P3` 排针）**：在板子左侧 `JTAG` 座右下方找到丝印标为 **`P3 / USART1`** 的 2×2 排针（注意不是上方的 `P6 USB/CAN`），拔掉它的两个黄色跳线帽，消除串口总线冲突。

2. **设置 `BOOT` 排针**：在右下角红色 `RST` 按键上方找到 **`BOOT`** 排针，保持上排 `B1 ↔ GND` 跳线帽不动；**拔掉下排 `B0 ↔ GND` 的跳线帽**，将 ESP32 `GPIO4` 接至下排中间露出的 `B0` 针脚。

3. **防烧录期间水泵误转（高危红线）**：在 STM32 `PA4`（右侧双排针中段）与 `GND` 之间可靠连接一颗 **10 kΩ 下拉电阻**（确保 STM32 复位或进入 Bootloader、`PA4` 变为浮空态时，驱动板调速端被钳位在 0.0 V 停转死区）。电阻必须焊接套热缩管或用免焊接线端子固定，**严禁裸引线直接缠绕排针**。

## 3. STM32 固件开发与构建迁移规范

### 3.1 仓库精简规则（基于现有 Keil 工程盘点）

清理现有目录并配置 `.gitignore` 屏蔽 `OBJ/`、`build/`、`*.map`、`*.uvguix.*`、`*.uvoptx`、`*.o`、`*.d`：

* **必须删除的冗余**：`OBJ/` 整个目录、`USER/*.map`、`USER/*.uvguix.*`、`USER/LCD.uvoptx`、`USER/JLinkSettings.ini`、`USER/startup_stm32f10x_hd.lst`、`zhong.txt`，以及 `STM32F10x_FWLib/src/` 中未参与编译的 14 个外设 `.c` 文件（`can, spi, flash, iwdg, bkp, i2c, crc, wwdg, dbgmcu, pwr, sdio, dma, rtc, cec`）。

* **核心参与编译文件（共 20 个）**：

  * `USER/`: `main.c`, `stm32f10x_it.c`, `system_stm32f10x.c`

  * `HARDWARE/`: `LED/led.c`, `KEY/key.c`, `LCD/lcd.c`

  * `SYSTEM/`: `delay/delay.c`, `sys/sys.c`, `usart/usart.c`

  * `CORE/`: `core_cm3.c` + **替换为 GCC 语法的 `startup_stm32f10x_hd.s`**

  * `STM32F10x_FWLib/src/`（9 个）：`misc.c`, `stm32f10x_fsmc.c`, `stm32f10x_gpio.c`, `stm32f10x_rcc.c`, `stm32f10x_usart.c`, `stm32f10x_dac.c`, `stm32f10x_adc.c`, `stm32f10x_exti.c`, `stm32f10x_tim.c`

### 3.2 Keil → ARM GCC + CMake 迁移铁律

* **严禁更改编程语言**：保持纯 C，**严格遵循 C89 标准**（`-std=gnu89` 或 `-std=c89`，局部变量块首声明）。

* **编译与链接参数**：

  * 宏定义：`STM32F10X_HD`, `USE_STDPERIPH_DRIVER`

  * 架构参数：`-mcpu=cortex-m3 -mthumb -mfloat-abi=soft`（编译与链接保持一致）

  * 优化等级：Debug 用 `-Og -g3`，Release 用 `-O2`（**禁止 `-O3` / `-Ofast`**）

  * 链接参数：`--specs=nano.specs -Wl,--gc-sections -u _printf_float`（**必须加 `-u _printf_float`，否则串口浮点打印为空白**）

* **启动文件与链接脚本**：必须使用 ST 官方标准库对应 `STM32F103ZET6`（512 KB Flash `0x08000000`，64 KB RAM `0x20000000`）的 GNU 语法 `.s` 和 `.ld` 文件，**严禁手工编造中断向量表**。

* **`printf` 重定向适配**：将 `SYSTEM/usart/usart.c` 中 Keil 专属的 `fputc()` / `struct __FILE` / `#pragma import(__use_no_semihosting)` 用条件编译隔离，在 GCC 下实现 `_write(int file, char *ptr, int len)`。

* **编译器扩展与 `volatile`**：检查并适配 `__packed`、`__weak`、内联汇编；核查所有 ISR（`TIM4`、`TIM3`、`USART1`）与主循环共享变量的 `volatile` 修饰符。

### 3.3 咖啡机控制与安全红线（绝对不可破坏）

* **保留原有动力学核心**：严禁擅自更改 `TABLE_2_0`、`TABLE_2_5`、20 ms 控制节拍、双向无扰 Min-Max 仲裁、`VOLT_PER_BAR = 0.085f`、`SLEW_RATE_20MS = 8.0f` 及禁用微分项（`Kd = 0`）的设计。

* **保留全部安全保护**：严禁削弱 9.4 Bar 瞬时硬保护、9.0 Bar 持续 2000 ms 超时保护、8.1 Bar 软件 OPV、热桶保护及测速故障保护。

* **上电与复位安全态**：初始化 `PA4` DAC 时确保输出 0 V；禁止在 `TIM4` 20 ms 中断中执行串口 `printf`。

## 4. STM32 ↔ ESP32 统一串口通信协议规范

底层参数：**`115200` 波特率、`8N1`、无流控**（仅在 UART ISP 烧录期间临时切换为 `115200, 8E1`）。

### 4.1 STM32 → ESP32（20 Hz 遥测与事件流）

将 `USER/main.c` 第 312 行原有的 5 列 VOFA+ 裸 CSV 升级为**带前缀的紧凑 CSV**（每 50 ms 一帧，`\n` 结尾，供 ESP32 解析并转 JSON 推 WebSocket 与 NAS）：

```text
D,<brew_ms>,<press>,<target_flow>,<rpm>,<target_rpm>,<volt>,<is_brewing>,<step>,<trip>\n
```

| 字段序号 | 变量名 | 格式 | 含义 | 
| ----- | ----- | ----- | ----- | 
| 0 | 前缀 `D` | 字符 | 固定表示实时动力学数据帧（区分 `ST:` 状态行与 `[VER_` 开机行） | 
| 1 | `g_TotalBrewTimeMs` | `%lu` | 本次萃取累计毫秒数（浏览器绘图 X 轴基准） | 
| 2 | `g_CurrentPress` | `%.2f` | 实时水压（Bar） | 
| 3 | `g_TargetFlow` | `%.2f` | 目标流速（ml/s） | 
| 4 | `g_CurrentRPM` | `%.0f` | 当前实际转速（RPM） | 
| 5 | `g_FinalTargetRPM` | `%.0f` | 仲裁后目标转速（RPM） | 
| 6 | `g_OutputVolt` | `%.2f` | DAC 输出电压（V） | 
| 7 | `g_IsBrewing` | `%d` | 萃取状态：`0`=待机，`1`=萃取中（ESP32 自动切分录制依据） | 
| 8 | `g_CurrentStep` | `%d` | 当前配方步骤索引（网页曲线分段高亮依据） | 
| 9 | `g_TripReason` | `%d` | 故障/保护触发原因码（`0`=正常） | 

*(可选加固：行尾追加 `*XX` 两位十六进制异或校验，ESP32 校验失败则丢弃该帧，防止水泵干扰导致曲线飞点。)*

### 4.2 ESP32 → STM32（下行指令规范）

* **帧尾铁律**：STM32 `USART1_IRQHandler` 强制要求所有下行指令以 **`\r\n`（`0x0D 0x0A`）** 结尾。

* **高危防误触警告**：当前 `Parse_Serial_Command()` 的 `else` 分支收到**任何未识别字符 + `\r\n` 都会触发紧急停机**。因此 **ESP32 严禁向 `UART1` 输出任何启动日志或未定义字符**。

* **保留与扩展指令**：

  * `S\r\n`：查询状态，STM32 返回 `ST:VER=... BREW=0/1 ...`（ESP32 烧录前必须调用此指令确认 `BREW=0`）。

  * `M<text>\r\n` / `P1`/`P0` / `O1`/`O0` / `H1`/`H0`：保留原有备注与保护开关指令。

  * **预留未来扩展（Phase 3 类 Decent 网页调曲线）**：后续在 `Parse_Serial_Command()` 中新增 `R,<profile_id>,<step_idx>,<startFlow>,<durationMs>,<exitThreshold>\r\n` 分支，仅在待机态允许直接修改 `g_RecipeDatabase`，实现毫秒级调曲线无需重新刷机。

## 5. ESP32-C3 SuperMini 固件开发规范

推荐使用 **PlatformIO（Arduino 框架或 ESP-IDF）**，开发板选择 `esp32-c3-devkitm-1`（开启 USB-CDC 串口日志：`ARDUINO_USB_MODE=1`, `ARDUINO_USB_CDC_ON_BOOT=1`）。

### 5.1 天线与射频稳定性强制配置（必写）

1. **限制 Wi-Fi 发射功率**：在 `WiFi.begin()` 之后**立即**执行 `WiFi.setTxPower(WIFI_POWER_8_5dBm);`，严禁使用默认 19.5 dBm。

2. **关闭蓝牙**：固件不启用 BLE，显式禁用蓝牙控制器以降低电流尖峰与内存占用。

3. **引脚硬绑定**：仅使用 `GPIO6 (UART1_TX)`、`GPIO7 (UART1_RX)`、`GPIO4 (STM32_BOOT0)`、`GPIO5 (STM32_NRST)`，严禁初始化 `GPIO2/8/9/20/21`。

### 5.2 核心功能模块划分

1. **自身无线 OTA 与 A/B 分区自动回滚（优先实现，防变砖核心）**：

   * **自定义 4 MB 分区表（`partitions.csv`）**：必须划出 **`ota_0`（~1.5 MB）、`ota_1`（~1.5 MB）双应用分区** + `otadata` + `spiffs/littlefs`（剩余空间用于断网萃取缓存与 STM32 固件暂存）。

   * **正式版自升级（NAS HTTP 拉取）**：ESP32 通过 `HTTPUpdate`（Arduino）或 `esp_http_ota`（ESP-IDF）请求本地 NAS 的版本接口（如 `version.json`），发现新版本号时拉取 `esp32_firmware.bin` 写入备用 OTA 分区并重启切换。

   * **本地高频调试通道**：同时集成 `ArduinoOTA`（PlatformIO 一键无线推送）与 `ElegantOTA`（局域网网页拖拽 `.bin` 升级），方便装机后免插线迭代。

   * **启动自检与自动回滚（Rollback）**：启用 Bootloader 回滚机制（`CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE`）；新固件重启后，必须在成功连上 Wi-Fi（`8.5 dBm`）并稳定运行数秒后调用确认接口（`esp_ota_mark_app_valid_cancel_rollback()`）标记版本有效。若新固件因 bug 崩溃或断网超时，下次重启自动滚回上一个可用版本。

   * **萃取安全锁**：执行自升级前同样校验 `g_IsBrewing == 0`（待机态），禁止在萃取过程中重启。

2. **20 Hz 串口监听与 WebSocket 广播**：

   * 监听 `UART1`（`115200, 8N1`），按 `\n` 切行解析 `D,...` 数据帧。

   * 拼装紧凑 JSON（`{"t":...,"p":...,"f":...,"rpm":...,"trpm":...,"v":...,"b":...,"s":...,"e":...}`）通过 WebSocket 广播给局域网浏览器，前端用 `uPlot`/`Chart.js` 绘制实时曲线（不要在 ESP32 内渲染图片）。

3. **单次萃取自动归档至 NAS**：

   * 检测 `b` 字段从 `0 → 1` 开启单次萃取缓存，从 `1 → 0` 结束录制，通过 **HTTP POST** 将整次萃取 CSV/JSON 上传至本地 NAS 接口（**严禁在 ESP32 上挂载 SMB/NFS**）。

   * 若上传时 Wi-Fi 暂时中断，先写入 ESP32 本地 `LittleFS` 暂存，连网后自动补传。

4. **STM32 局域网 UART ISP 烧录器（ST AN3155 协议）**：

   * **前置安全锁（强制）**：收到 NAS/网页触发的 STM32 升级指令后，必须先验证最新数据帧或发送 `S\r\n` 确认 **`BREW == 0`、`P < 0.5 Bar`、`RPM == 0`**，否则拒绝烧录并返回错误。

   * **下载与校验**：通过 HTTP GET 从本地 NAS 拉取 `.bin`（或 `.hex` 解析为地址+二进制块）并核验 SHA256/长度无误，暂存至 LittleFS。

   * **标准刷写时序**：

     1. 暂停萃取数据采集与 WebSocket 遥测；

     2. 拉高 `GPIO4 (BOOT0 = HIGH)`；

     3. 将 `GPIO5 (NRST)` 设为输出低电平保持 80 ms，随后切回 `INPUT`（高阻释放）；

     4. 延时 50 ms，将 `UART1` 切换为 **`115200, 8E1`（偶校验）**；

     5. 发送 `0x7F`，等待收到 `0x79 (ACK)`；

     6. 按 AN3155 协议执行全片/按页擦除 → 分块（每块 ≤ 256 字节）写入 `0x08000000` → 读回校验；

     7. 拉低 `GPIO4 (BOOT0 = LOW)`，再次用 `GPIO5 (NRST)` 输出 80 ms 低脉冲并切回高阻态复位；

     8. 将 `UART1` 切回 **`115200, 8N1`**，恢复萃取监控并向 NAS/网页回报烧录结果。

## 6. GitHub Actions 自动编译与发布规范

建议将 `stm32/` 与 `esp32/` 置于同一仓库，在 `.github/workflows/build.yml` 中配置两个并行 Job：

* **`build-stm32` Job**：`ubuntu-latest` 安装 `gcc-arm-none-eabi`、`cmake`、`ninja-build`，执行构建生成 `stm32_firmware.elf`、`.hex`、`.bin`、`.map`，打印 `arm-none-eabi-size`。

* **`build-esp32` Job**：`ubuntu-latest` 安装 Python 与 PlatformIO CLI（`pio run`），自动编译生成 `esp32_firmware.bin`（含分区表与版本信息）。

* **校验与触发策略**：

  * 普通 `push` / `pull_request`：双 Job 仅执行编译检查，确保代码可编过。

  * 推送版本标签 `v*`（如 `v48.0.0`）：合并打包 STM32（`.hex`/`.bin`/`.elf`）、ESP32（`.bin`）及统一 `SHA256SUMS.txt`，自动发布至 GitHub Release；本地 NAS 定时或手动拉取该 Release 后生成局域网 `version.json` 供 ESP32 消费。

## 7. 本地 Harness 分阶段执行与验收 Checklist

请按以下顺序推进，**每个阶段均需实测通过后再进入下一阶段**：

1. **阶段 1（STM32 清理与 GCC 迁移）**：按第 3 节精简工程、搭建 CMake + GCC + GitHub Actions，实现本地 0 Error 编译，核对 Flash/RAM 体积合理；**断强电/假负载条件下上板实测**串口浮点打印、按键、LCD 与 20 ms 节拍。

2. **阶段 2（STM32 协议升级）**：按第 4.1 节更新 20 Hz 串口输出为 `D,...` 格式，保持原有 `S\r\n` 与急停逻辑正常。

3. **阶段 3（ESP32 基础底座与双分区 OTA）**：实现 `8.5 dBm` 稳连 Wi-Fi、A/B 双分区与回滚自检、`ElegantOTA`/`ArduinoOTA` 无线升级、监听 `GPIO6/7` 解析 `D,...` 并自动切分单次萃取 POST 存 NAS。

4. **阶段 4（打通双芯无线更新闭环）**：配置 GitHub Actions 双端编译与 NAS 托管；实测 ESP32 从 NAS 拉取自身 `.bin` 完成 OTA 自升级，并实测 ESP32 从 NAS 拉取 STM32 固件通过 `GPIO4/5` + `8E1` 成功刷入正点原子精英版。

5. **阶段 5（WebSocket 实时副屏与类 Decent 曲线编辑）**：在网页/NAS 前端接入 WebSocket 实时绘曲线，并扩展 `R,...\r\n` 串口配方下发指令。