# Known Bugs & Deferred Fixes

每次测试或排查中发现的小问题在此记录，下次同步/发版前统一修复并标记状态。

## [FIXED] `v48.3.0`
- **ESP32 `syncProfilesToStm32()` 串口丢步** (`esp32/src/main.cpp`):
  - 现象：`shot_1797918193.csv` 中 `04: SLAYER (TRUE)` 的 `S1 (SLAYER_PI)` 变为 `f=0.00` 且 `40ms` 跳过。
  - 根因：每条 `R,...` / `L,...` 后仅 `delay(15)`，未等待 STM32 的 `OK:R` / `OK:L` 应答；STM32 画一行 24×24 LCD 约 `25–40ms`，单缓冲 `USART_RX_BUF` 丢弃了并发到达的命令。
  - 修复：新增 `sendStm32CmdWaitAck()`，等待 `OK:R,<p>,<s>` / `OK:L,<p>,<scnt>`（超时 `120ms`，自动重试 1 次），并统计 `ackFail`（非 0 时 `g_profilesSynced` 保持 `false`）。

## [OPEN] 待下次同步前修复
- **NAS 重复上传同一份 CSV**:
  - 现象：`shot_1797917976.csv` 与 `shot_1797918006.csv` 相隔 `30s`，SHA256 完全一致。
  - 怀疑：`uploadFileToNas()` HTTP 超时（`3000ms`）但 NAS 已落盘，ESP32 未收到 `200` 保留文件，30s 后 `retryPendingShots()` 再次上传。
  - 建议：在 ESP32 `POST /upload` 或 NAS 端基于文件大小/SHA256 去重，或适当放宽上传读超时。
- **`espresso-nas` 未区分 `X-Espresso-Type: fault`**:
  - 现象：NAS 端将所有 POST body 存为 `/data/shots/shot_<ts>.csv`，故障快照也会被存成 `.csv`。
  - 建议：更新 CasaOS 容器命令，当 `X-Espresso-Type == fault` 时存为 `fault_<ts>.json`。
- **`scripts/release_and_flash.ps1` 错误处理与代理**:
  - 现象：`$ErrorActionPreference = "Stop"` 不会拦截 `git push` 非零 `$LASTEXITCODE`，且不自动携带 `127.0.0.1:10808` 代理。
  - 建议：在每次 `git` 调用后检查 `$LASTEXITCODE`，并支持可选 `-Proxy` 参数。
- **ESP32 `syncProfilesToStm32()` 同步后触发一次重同步验证**:
  - 现象：此前 `sendStm32CmdWaitAck()` 未过滤并发的 `D,` 遥测帧，虽不会误判 ACK，但同步期间若有 `E,` 故障帧需避免被吞掉。
  - 建议：在下次改动 ESP32 时把 `handleEventLine` 对 `E,` 帧的处理也保留在等待循环中。
