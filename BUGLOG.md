# Known Bugs & Deferred Fixes

每次测试或排查中发现的小问题在此记录，下次同步/发版前统一修复并标记状态。

## [OPEN] 待下次同步前修复
- **邮票中继端 `nas_relay_main.cpp` 默认 `19.5 dBm` 难以连接 / 缺自动降功率回退**：
  - 现象：OTA 刷入 `esp32_nas_relay.bin`（默认 `19.5 dBm`）后难以连上路由器/打不开网页；手动调至 `15.0 dBm` 后恢复正常。
  - 建议：
    1. 将默认发射功率由 `19.5 dBm` 下调至 `15.0 dBm`（或 `11.0 dBm`）；
    2. 加入 **TX 功率阶梯自动回退机制**：当配置的高功率（如 `19.5 dBm`）在 `12 s` 内无法连上 Wi-Fi 时，按 `19.5 → 15.0 → 11.0 → 8.5 dBm` 自动逐档降功率并写回 NVS 重试，全部失败后再拉起 `Espresso-Relay-Setup` 兜底热点。

## [FIXED] `v48.4.0`
- **ESP32 `sendStm32CmdWaitAck()` 并发事件帧防丢失** (`esp32/src/main.cpp`):
  - 修复：等待 `OK:R` / `OK:L` 期间对非 ACK 且非 `ERR:` 行调用 `handleEventLine(rxLine)`，行缓冲上限放宽至 `220`，防止同步期间漏掉 `E,` 故障录波或 `SOE,` 事件。
- **NAS 重复上传同一份 CSV** (`esp32/src/main.cpp`, `scripts/nas_receiver.py`):
  - 修复：ESP32 `uploadFileToNas()` 超时由 `3000ms` 放宽至 `8000ms`，新增 `X-Espresso-Size` 头，并在收到 `HTTP 409`（重复已存档）时同样清理 LittleFS；新增零依赖 `scripts/nas_receiver.py` 基于 SHA-256 去重。
- **`espresso-nas` 未区分 `X-Espresso-Type: fault`** (`scripts/nas_receiver.py`):
  - 修复：`scripts/nas_receiver.py` 按 `X-Espresso-Type` 自动分流至 `shots/*.csv`、`faults/*.json`、`profiles/*.json`。
- **`scripts/release_and_flash.ps1` 错误处理与代理** (`scripts/release_and_flash.ps1`):
  - 修复：在每次 `git push` / `git tag` 后显式检查 `$LASTEXITCODE` 并抛错；新增可选 `-Proxy` 参数支持代理访问 GitHub API 与下载。
- **Web UI 体验优化** (`esp32/web/ui.html`):
  - 「10 套 × 15 步配方库」改为「配方库」，摘要简化为 `第 X 套 · 共 Y 步 · 总时长 Z.Z s`；
  - 重排「连接与射频配置」为标签对齐的双子卡片网格布局；
  - 配方虚线跳变处以同色竖向虚线连接保持连续；
  - 主图新增鼠标/触控悬停十字准星 Tooltip，仅显示当前允许显示的曲线数值。

## [FIXED] `v48.3.0`
- **ESP32 `syncProfilesToStm32()` 串口丢步** (`esp32/src/main.cpp`):
  - 现象：`shot_1797918193.csv` 中 `04: SLAYER (TRUE)` 的 `S1 (SLAYER_PI)` 变为 `f=0.00` 且 `40ms` 跳过。
  - 根因：每条 `R,...` / `L,...` 后仅 `delay(15)`，未等待 STM32 的 `OK:R` / `OK:L` 应答；STM32 画一行 24×24 LCD 约 `25–40ms`，单缓冲 `USART_RX_BUF` 丢弃了并发到达的命令。
  - 修复：新增 `sendStm32CmdWaitAck()`，等待 `OK:R,<p>,<s>` / `OK:L,<p>,<scnt>`（超时 `120ms`，自动重试 1 次），并统计 `ackFail`（非 0 时 `g_profilesSynced` 保持 `false`）。
