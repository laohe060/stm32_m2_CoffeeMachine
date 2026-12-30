#pragma once
#include <Arduino.h>

static const char WEB_UI_INDEX_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>ESP32-C6 Wi-Fi 信号检测仪</title>
<style>
  :root {
    --bg: #0f172a;
    --card: #1e293b;
    --border: #334155;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --ok: #22c55e;
    --warn: #f59e0b;
    --bad: #ef4444;
  }
  * { box-sizing: border-box; margin: 0; padding: 0; }
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    line-height: 1.5;
    padding: 16px;
    max-width: 1100px;
    margin: 0 auto;
  }
  header {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    margin-bottom: 16px;
    padding-bottom: 12px;
    border-bottom: 1px solid var(--border);
  }
  .title { display: flex; align-items: center; gap: 10px; }
  .dot { width: 10px; height: 10px; border-radius: 50%; background: var(--bad); display: inline-block; }
  .dot.ok { background: var(--ok); box-shadow: 0 0 8px var(--ok); }
  h1 { font-size: 1.25rem; font-weight: 600; }
  .sub { font-size: 0.85rem; color: var(--muted); }
  .actions { display: flex; gap: 8px; flex-wrap: wrap; }
  button, a.btn {
    background: var(--card);
    color: var(--text);
    border: 1px solid var(--border);
    padding: 7px 14px;
    border-radius: 8px;
    font-size: 0.85rem;
    cursor: pointer;
    text-decoration: none;
    transition: border-color .15s, background .15s;
  }
  button:hover, a.btn:hover { border-color: var(--accent); background: #263449; }
  button.primary { background: #0284c7; border-color: #0284c7; color: #fff; }
  button.primary:hover { background: #0369a1; }
  button:disabled { opacity: 0.6; cursor: not-allowed; }
  .mac-bar {
    background: rgba(56, 189, 248, 0.08);
    border: 1px solid rgba(56, 189, 248, 0.35);
    border-radius: 10px;
    padding: 10px 14px;
    margin-bottom: 16px;
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    font-size: 0.9rem;
  }
  .mono { font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace; }
  .grid {
    display: grid;
    grid-template-columns: repeat(auto-fit, minmax(170px, 1fr));
    gap: 12px;
    margin-bottom: 16px;
  }
  .card {
    background: var(--card);
    border: 1px solid var(--border);
    border-radius: 10px;
    padding: 14px;
  }
  .label { font-size: 0.78rem; color: var(--muted); margin-bottom: 4px; }
  .value { font-size: 1.45rem; font-weight: 600; }
  .unit { font-size: 0.85rem; color: var(--muted); font-weight: 400; margin-left: 3px; }
  .detail { font-size: 0.78rem; color: var(--muted); margin-top: 4px; }
  .chart-card { margin-bottom: 16px; }
  .chart-head {
    display: flex;
    justify-content: space-between;
    align-items: center;
    flex-wrap: wrap;
    gap: 8px;
    margin-bottom: 10px;
  }
  .legend { display: flex; gap: 14px; font-size: 0.8rem; color: var(--muted); }
  .legend span::before {
    content: "";
    display: inline-block;
    width: 10px;
    height: 3px;
    margin-right: 6px;
    vertical-align: middle;
    border-radius: 2px;
  }
  .legend .l-rssi::before { background: #38bdf8; }
  .legend .l-ping::before { background: #f59e0b; }
  canvas { width: 100%; height: 260px; display: block; border-radius: 6px; background: #0b1220; }
  table { width: 100%; border-collapse: collapse; font-size: 0.85rem; }
  th, td { text-align: left; padding: 9px 10px; border-bottom: 1px solid var(--border); }
  th { color: var(--muted); font-weight: 500; font-size: 0.8rem; }
  tr:last-child td { border-bottom: none; }
  .badge {
    display: inline-block;
    padding: 2px 7px;
    border-radius: 999px;
    font-size: 0.75rem;
    font-weight: 600;
  }
  .b-ok { background: rgba(34, 197, 94, 0.16); color: var(--ok); }
  .b-warn { background: rgba(245, 158, 11, 0.16); color: var(--warn); }
  .b-bad { background: rgba(239, 68, 68, 0.16); color: var(--bad); }
  .table-wrap { overflow-x: auto; }
  footer { margin-top: 14px; text-align: center; font-size: 0.78rem; color: var(--muted); }
</style>
</head>
<body>
  <header>
    <div>
      <div class="title">
        <span id="statusDot" class="dot"></span>
        <h1>ESP32-C6 Wi-Fi 信号检测仪</h1>
      </div>
      <div id="subInfo" class="sub">连接中...</div>
    </div>
    <div class="actions">
      <a class="btn" href="/api/export.csv" download="wifi_probe_history.csv">导出 CSV</a>
      <a class="btn" href="/update">OTA 升级</a>
    </div>
  </header>

  <div class="mac-bar">
    <div>
      路由器 ARP / 静态 DHCP 绑定 MAC：<strong id="macAddr" class="mono">--:--:--:--:--:--</strong>
      &nbsp;|&nbsp; 当前 IP：<strong id="ipAddr" class="mono">-</strong>
      &nbsp;|&nbsp; mDNS：<span id="mdnsUrl" class="mono">-</span>
    </div>
    <button onclick="copyMac()">复制 MAC</button>
  </div>

  <div class="grid">
    <div class="card">
      <div class="label">信号强度 (RSSI)</div>
      <div class="value"><span id="rssi">--</span><span class="unit">dBm</span></div>
      <div id="quality" class="detail">质量: --</div>
    </div>
    <div class="card">
      <div class="label">网关延迟 (Ping)</div>
      <div class="value"><span id="pingLast">--</span><span class="unit">ms</span></div>
      <div id="pingStats" class="detail">最小/平均/最大: --</div>
    </div>
    <div class="card">
      <div class="label">丢包率</div>
      <div class="value"><span id="lossPct">--</span><span class="unit">%</span></div>
      <div id="pktStats" class="detail">发送: 0 / 丢失: 0</div>
    </div>
    <div class="card">
      <div class="label">信道 / BSSID</div>
      <div class="value">CH <span id="channel">--</span></div>
      <div id="bssid" class="detail mono">--</div>
    </div>
    <div class="card">
      <div class="label">在线时长 / 重连</div>
      <div class="value"><span id="uptime">--</span></div>
      <div id="reconnects" class="detail">重连次数: 0</div>
    </div>
  </div>

  <div class="card chart-card">
    <div class="chart-head">
      <strong>最近 10 分钟趋势</strong>
      <div class="legend">
        <span class="l-rssi">RSSI (dBm, 左轴)</span>
        <span class="l-ping">网关 Ping (ms, 右轴)</span>
      </div>
    </div>
    <canvas id="trendCanvas" width="1020" height="260"></canvas>
  </div>

  <div class="card">
    <div class="chart-head">
      <strong>附近 Wi-Fi AP 扫描</strong>
      <button id="scanBtn" class="primary" onclick="scanAP()">扫描附近 AP</button>
    </div>
    <div id="scanStatus" class="sub" style="margin-bottom:8px;">点击右上角按钮开始扫描（扫描期间连接监测可能短暂延迟 1-2 秒）</div>
    <div class="table-wrap">
      <table>
        <thead>
          <tr>
            <th>#</th>
            <th>SSID</th>
            <th>BSSID</th>
            <th>信道</th>
            <th>RSSI</th>
            <th>加密方式</th>
          </tr>
        </thead>
        <tbody id="apTable">
          <tr><td colspan="6" style="color:var(--muted)">暂无扫描数据</td></tr>
        </tbody>
      </table>
    </div>
  </div>

  <footer id="footInfo">FW: -- | Free Heap: --</footer>

<script>
const $ = id => document.getElementById(id);
let lastMac = '';

function fmtUptime(s) {
  const d = Math.floor(s / 86400);
  const h = Math.floor((s % 86400) / 3600);
  const m = Math.floor((s % 3600) / 60);
  const sec = s % 60;
  if (d > 0) return `${d}d ${h}h`;
  if (h > 0) return `${h}h ${m}m`;
  return `${m}m ${sec}s`;
}

function esc(str) {
  return String(str).replace(/[&<>"']/g, c => ({
    '&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'
  }[c]));
}

function copyMac() {
  if (!lastMac) return;
  navigator.clipboard?.writeText(lastMac).then(() => {
    alert('已复制 MAC: ' + lastMac);
  }).catch(() => {
    prompt('请手动复制 MAC 地址:', lastMac);
  });
}

function rssiBadge(rssi) {
  const cls = rssi >= -60 ? 'b-ok' : (rssi >= -75 ? 'b-warn' : 'b-bad');
  return `<span class="badge ${cls}">${rssi} dBm</span>`;
}

async function fetchStatus() {
  try {
    const r = await fetch('/api/status', { cache: 'no-store' });
    const d = await r.json();
    lastMac = d.mac;
    $('statusDot').className = d.connected ? 'dot ok' : 'dot';
    $('subInfo').textContent = d.connected
      ? `已连接 ${d.ssid} (网关 ${d.gateway})`
      : 'Wi-Fi 未连接';
    $('macAddr').textContent = d.mac;
    $('ipAddr').textContent = d.ip;
    $('mdnsUrl').textContent = d.mdns ? `http://${d.mdns}.local` : '-';
    $('rssi').textContent = d.connected ? d.rssi : '--';
    $('quality').textContent = d.connected ? `信号质量: ${d.quality}%` : '未连接';
    $('pingLast').textContent = d.ping_last >= 0 ? d.ping_last : '--';
    $('pingStats').textContent = d.ping_recv > 0
      ? `最小 ${d.ping_min} / 平均 ${d.ping_avg} / 最大 ${d.ping_max} ms`
      : '等待 Ping 响应...';
    $('lossPct').textContent = d.ping_sent > 0 ? d.loss_pct.toFixed(1) : '0.0';
    $('pktStats').textContent = `发送: ${d.ping_sent} / 丢失: ${d.ping_lost}`;
    $('channel').textContent = d.connected ? d.channel : '--';
    $('bssid').textContent = d.connected ? d.bssid : '--';
    $('uptime').textContent = fmtUptime(d.uptime_s);
    $('reconnects').textContent = `重连次数: ${d.reconnects}`;
    $('footInfo').textContent = `${d.chip} | FW ${d.fw} | Free Heap: ${(d.free_heap / 1024).toFixed(1)} KB`;
  } catch (e) {
    $('statusDot').className = 'dot';
    $('subInfo').textContent = '请求设备失败，正在重试...';
  }
}

function drawChart(samples) {
  const canvas = $('trendCanvas');
  const ctx = canvas.getContext('2d');
  const W = canvas.width, H = canvas.height;
  ctx.clearRect(0, 0, W, H);

  const padL = 52, padR = 52, padT = 18, padB = 28;
  const cw = W - padL - padR, ch = H - padT - padB;

  // Grid & RSSI axis (-100 to -20 dBm)
  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 1;
  ctx.font = '11px ui-monospace, monospace';

  const rssiMin = -100, rssiMax = -20;
  for (let i = 0; i <= 4; i++) {
    const y = padT + (ch * i / 4);
    ctx.beginPath();
    ctx.moveTo(padL, y);
    ctx.lineTo(W - padR, y);
    ctx.stroke();

    const rssiVal = Math.round(rssiMax - (rssiMax - rssiMin) * i / 4);
    ctx.fillStyle = '#38bdf8';
    ctx.textAlign = 'right';
    ctx.fillText(rssiVal + '', padL - 6, y + 4);
  }

  // Ping dynamic max (min 50ms)
  let pingMax = 50;
  for (const s of samples) {
    if (s[2] > pingMax) pingMax = s[2];
  }
  pingMax = Math.ceil(pingMax / 10) * 10;

  for (let i = 0; i <= 4; i++) {
    const y = padT + (ch * i / 4);
    const pVal = Math.round(pingMax - pingMax * i / 4);
    ctx.fillStyle = '#f59e0b';
    ctx.textAlign = 'left';
    ctx.fillText(pVal + 'ms', W - padR + 6, y + 4);
  }

  if (!samples.length) {
    ctx.fillStyle = '#64748b';
    ctx.textAlign = 'center';
    ctx.fillText('正在采集数据...', W / 2, H / 2);
    return;
  }

  const n = samples.length;
  const xAt = i => n === 1 ? padL + cw / 2 : padL + (i / (n - 1)) * cw;

  // Time labels
  ctx.fillStyle = '#94a3b8';
  ctx.textAlign = 'center';
  const tStart = samples[0][0], tEnd = samples[n - 1][0];
  ctx.fillText(fmtUptime(tStart), padL, H - 8);
  ctx.fillText(fmtUptime(Math.round((tStart + tEnd) / 2)), padL + cw / 2, H - 8);
  ctx.fillText(fmtUptime(tEnd), W - padR, H - 8);

  // RSSI line
  ctx.strokeStyle = '#38bdf8';
  ctx.lineWidth = 2;
  ctx.beginPath();
  let started = false;
  for (let i = 0; i < n; i++) {
    if (!samples[i][3]) { started = false; continue; }
    const val = Math.max(rssiMin, Math.min(rssiMax, samples[i][1]));
    const y = padT + ((rssiMax - val) / (rssiMax - rssiMin)) * ch;
    if (!started) { ctx.moveTo(xAt(i), y); started = true; }
    else ctx.lineTo(xAt(i), y);
  }
  ctx.stroke();

  // Ping line
  ctx.strokeStyle = '#f59e0b';
  ctx.lineWidth = 1.6;
  ctx.beginPath();
  started = false;
  for (let i = 0; i < n; i++) {
    const p = samples[i][2];
    if (p < 0) { started = false; continue; }
    const val = Math.max(0, Math.min(pingMax, p));
    const y = padT + ((pingMax - val) / pingMax) * ch;
    if (!started) { ctx.moveTo(xAt(i), y); started = true; }
    else ctx.lineTo(xAt(i), y);
  }
  ctx.stroke();
}

async function fetchHistory() {
  try {
    const r = await fetch('/api/history', { cache: 'no-store' });
    const samples = await r.json();
    drawChart(samples);
  } catch (e) {}
}

async function scanAP() {
  const btn = $('scanBtn');
  btn.disabled = true;
  btn.textContent = '扫描中...';
  $('scanStatus').textContent = '正在扫描周围 2.4GHz Wi-Fi 信道...';
  try {
    const r = await fetch('/api/scan', { cache: 'no-store' });
    const list = await r.json();
    $('scanStatus').textContent = `扫描完成，共发现 ${list.length} 个 AP（已按信号强度排序）`;
    if (!list.length) {
      $('apTable').innerHTML = '<tr><td colspan="6" style="color:var(--muted)">未发现周围 AP</td></tr>';
    } else {
      $('apTable').innerHTML = list.map((ap, i) => `
        <tr>
          <td>${i + 1}</td>
          <td>${ap.ssid ? esc(ap.ssid) : '<em style="color:var(--muted)">&lt;隐藏网络&gt;</em>'}</td>
          <td class="mono">${esc(ap.bssid)}</td>
          <td>${ap.ch}</td>
          <td>${rssiBadge(ap.rssi)}</td>
          <td>${esc(ap.enc)}</td>
        </tr>
      `).join('');
    }
  } catch (e) {
    $('scanStatus').textContent = '扫描失败，请稍后重试';
  } finally {
    btn.disabled = false;
    btn.textContent = '扫描附近 AP';
  }
}

fetchStatus();
fetchHistory();
setInterval(() => {
  fetchStatus();
  fetchHistory();
}, 2000);
</script>
</body>
</html>
)rawliteral";

static const char WEB_UI_OTA_HTML[] PROGMEM = R"rawliteral(<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="UTF-8">
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>OTA 固件升级 - ESP32-C6</title>
<style>
  body {
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: #0f172a; color: #e2e8f0;
    display: flex; align-items: center; justify-content: center;
    min-height: 100vh; margin: 0; padding: 16px;
  }
  .card {
    background: #1e293b; border: 1px solid #334155; border-radius: 12px;
    padding: 24px; width: 100%; max-width: 440px;
  }
  h1 { font-size: 1.2rem; margin: 0 0 8px; }
  p { font-size: 0.85rem; color: #94a3b8; margin: 0 0 18px; }
  input[type=file] { width: 100%; margin-bottom: 14px; color: #e2e8f0; }
  button {
    width: 100%; padding: 10px; border: none; border-radius: 8px;
    background: #0284c7; color: #fff; font-size: 0.95rem; cursor: pointer;
  }
  button:disabled { opacity: 0.6; cursor: not-allowed; }
  .bar { height: 10px; background: #0b1220; border-radius: 6px; overflow: hidden; margin: 14px 0 8px; }
  .fill { height: 100%; width: 0%; background: #22c55e; transition: width .15s; }
  .status { font-size: 0.85rem; color: #94a3b8; min-height: 20px; }
  a { color: #38bdf8; text-decoration: none; font-size: 0.85rem; display: inline-block; margin-top: 14px; }
</style>
</head>
<body>
  <div class="card">
    <h1>OTA 固件升级</h1>
    <p>请选择云编译产物中的 <code>esp32c6_wifi_probe.bin</code>（不要选 merged 整包）。</p>
    <form id="otaForm">
      <input id="fileInput" type="file" accept=".bin" required>
      <button id="uploadBtn" type="submit">上传并升级</button>
    </form>
    <div class="bar"><div id="fill" class="fill"></div></div>
    <div id="status" class="status"></div>
    <a href="/">← 返回信号检测仪表盘</a>
  </div>
<script>
document.getElementById('otaForm').addEventListener('submit', e => {
  e.preventDefault();
  const file = document.getElementById('fileInput').files[0];
  if (!file) return;
  const btn = document.getElementById('uploadBtn');
  const fill = document.getElementById('fill');
  const status = document.getElementById('status');
  btn.disabled = true;
  status.textContent = '正在上传固件...';

  const xhr = new XMLHttpRequest();
  xhr.open('POST', '/update', true);
  xhr.upload.onprogress = ev => {
    if (ev.lengthComputable) {
      const pct = Math.round(ev.loaded * 100 / ev.total);
      fill.style.width = pct + '%';
      status.textContent = `上传中 ${pct}%...`;
    }
  };
  xhr.onload = () => {
    if (xhr.status === 200) {
      fill.style.width = '100%';
      status.textContent = '升级成功！设备正在重启，5 秒后自动返回...';
      setTimeout(() => { location.href = '/'; }, 5000);
    } else {
      status.textContent = '升级失败: ' + xhr.responseText;
      btn.disabled = false;
    }
  };
  xhr.onerror = () => {
    status.textContent = '网络错误，请检查连接后重试';
    btn.disabled = false;
  };
  const fd = new FormData();
  fd.append('update', file, file.name);
  xhr.send(fd);
});
</script>
</body>
</html>
)rawliteral";
