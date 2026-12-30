# ESP32-C6 Wi-Fi 信号检测仪

独立的本地小工具固件：借用 GitHub Actions 手动云编译，不改动原有咖啡机固件。

## 功能
- DHCP 接入家庭 Wi-Fi，串口和网页显眼展示 **STA MAC 地址**（方便在路由器做 ARP / 静态 DHCP 绑定到 `xxx.xxx.xxx.24`）
- 启用 mDNS：`http://wifi-probe.local`
- 实时监测：RSSI、信号质量、信道、BSSID、在线时长、重连次数、默认网关 ICMP Ping 延迟与丢包率
- 最近约 10 分钟趋势折线图（内存环形缓冲区，纯原生 Canvas，离线可用）
- 一键扫描附近 2.4GHz AP（SSID、BSSID、信道、RSSI、加密方式）
- 导出历史数据 CSV（`/api/export.csv`）
- 网页 OTA 升级（`/update`）

## 1. 配置 GitHub Secrets
在仓库页面进入 **Settings → Secrets and variables → Actions → New repository secret**，添加：
- `WIFI_SSID`：家庭 Wi-Fi 名称
- `WIFI_PASSWORD`：家庭 Wi-Fi 密码

（真实凭据仅在云编译时注入 `include/config.h`，不会被提交到仓库。）

## 2. 触发云编译
1. 在 GitHub 仓库进入 **Actions → Build ESP32-C6 Wi-Fi Probe**
2. 点击 **Run workflow**（可按需修改 mDNS 主机名，默认 `wifi-probe`）
3. 编译完成后下载 Artifact `esp32c6-wifi-probe-firmware`，解压得到：
   - `esp32c6_wifi_probe_merged.bin`：**首次 USB 烧录**整包（烧录起始地址 `0x0`）
   - `esp32c6_wifi_probe.bin`：后续在网页 `/update` 做 **OTA 升级**用

## 3. 首次烧录与固定 IP（ARP 绑定）
- 使用 `esptool`、ESP Web Tool 或乐鑫 Flash Download Tool 将 `esp32c6_wifi_probe_merged.bin` 从地址 `0x0` 烧录到 ESP32-C6
- 上电后查看串口（115200）日志，或在路由器已连接设备列表中找到 `wifi-probe`，拿到它的 **STA MAC** 和当前 IP
- 在路由器中为该 MAC 添加静态 DHCP / ARP 绑定到 `xxx.xxx.xxx.24`
- 重启 ESP32-C6 后即可通过 `http://xxx.xxx.xxx.24/` 或 `http://wifi-probe.local/` 访问仪表盘
