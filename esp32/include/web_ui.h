#pragma once

#include <pgmspace.h>

const char WEB_UI_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<meta name="apple-mobile-web-app-capable" content="yes">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-status-bar-style" content="black-translucent">
<title>Espresso-C3 Console</title>
<style>
  :root{--bg:#111318;--card:#1b1f27;--fg:#e6edf3;--muted:#8b949e;--acc:#f0883e;--p:#58a6ff;--f:#3fb950;--v:#d2a8ff;--r:#f85149;}
  *{box-sizing:border-box;margin:0;padding:0;font-family:-apple-system,BlinkMacSystemFont,"Segoe UI",Roboto,sans-serif;}
  html,body{background:var(--bg);color:var(--fg);min-height:100%;}
  body{padding:12px;width:100%;}
  header{display:flex;flex-wrap:wrap;justify-content:space-between;align-items:center;gap:8px;margin-bottom:10px;}
  h1{font-size:1.15rem;font-weight:600;}
  .badges{display:flex;flex-wrap:wrap;align-items:center;gap:6px;}
  .badge{padding:4px 10px;border-radius:12px;font-size:.78rem;background:#2d333b;color:var(--muted);}
  .badge.ok{background:#1b4721;color:#56d364;}
  .badge.warn{background:#4c2d12;color:var(--acc);}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(130px,1fr));gap:8px;margin-bottom:10px;}
  .card{background:var(--card);border:1px solid #30363d;border-radius:8px;padding:10px;}
  .lbl{font-size:.75rem;color:var(--muted);}
  .val{font-size:1.35rem;font-weight:700;margin-top:2px;font-variant-numeric:tabular-nums;}
  canvas{width:100%;height:clamp(240px,48vh,520px);background:#0d1117;border:1px solid #30363d;border-radius:8px;display:block;}
  .row{display:flex;flex-wrap:wrap;gap:8px;margin:10px 0;align-items:center;}
  button,a.btn{background:#238636;color:#fff;border:none;border-radius:8px;padding:10px 15px;min-height:44px;font-size:.9rem;cursor:pointer;text-decoration:none;display:inline-flex;align-items:center;justify-content:center;touch-action:manipulation;}
  button:disabled{opacity:.5;cursor:not-allowed;}
  button.sec{background:#30363d;}
  button.warn{background:#9e6a03;}
  button.danger{background:#da3633;}
  input,select{background:#0d1117;color:var(--fg);border:1px solid #30363d;border-radius:8px;padding:9px 10px;min-height:44px;font-size:.9rem;}
  details.panel{background:var(--card);border:1px solid #30363d;border-radius:8px;padding:10px 12px;margin-top:10px;}
  details.panel summary{font-size:.95rem;font-weight:600;color:var(--acc);cursor:pointer;list-style:none;padding:4px 0;touch-action:manipulation;}
  .panel{background:var(--card);border:1px solid #30363d;border-radius:8px;padding:12px;margin-top:10px;}
  .panel h2{font-size:.95rem;margin-bottom:8px;color:var(--acc);}
  pre{background:#0d1117;border:1px solid #30363d;border-radius:6px;padding:8px;font-size:.78rem;max-height:150px;overflow:auto;color:#8b949e;margin-top:8px;}
</style>
</head>
<body>
<header>
  <h1>Espresso-C3 实时控制台</h1>
  <div class="badges">
    <span id="rfState" class="badge">RF --</span>
    <span id="wsState" class="badge">WS 未连接</span>
    <span id="brewState" class="badge">待机</span>
    <span id="simState" class="badge">仿真关</span>
    <button id="btnFs" class="sec" onclick="toggleFullscreen()">全屏</button>
  </div>
</header>

<div class="grid">
  <div class="card"><div class="lbl">水压 (Bar)</div><div class="val" style="color:var(--p)" id="vP">0.00</div></div>
  <div class="card"><div class="lbl">目标流速 (ml/s)</div><div class="val" style="color:var(--f)" id="vF">0.00</div></div>
  <div class="card"><div class="lbl">实际/目标转速</div><div class="val" id="vR">0 / 0</div></div>
  <div class="card"><div class="lbl">DAC 电压 (V)</div><div class="val" style="color:var(--v)" id="vV">0.00</div></div>
  <div class="card"><div class="lbl">萃取时长 / 步骤</div><div class="val" id="vT">0.0s / S0</div></div>
</div>

<canvas id="chart"></canvas>

<div class="row">
  <button id="btnSim" onclick="toggleSim()">切换 20Hz 仿真</button>
  <button class="sec" onclick="sendCmd('S')">查询 STM32 (S)</button>
  <button class="sec" onclick="clearChart()">清空曲线</button>
  <button class="sec" onclick="loadShots()">刷新录制列表</button>
  <a class="btn warn" href="/update">ESP32 OTA 升级</a>
</div>

<details class="panel">
  <summary>Wi-Fi / 射频功率 &amp; NAS 配置 (点击展开)</summary>
  <div class="row">
    <label for="txpwr" class="lbl">Wi-Fi 发射功率:</label>
    <select id="txpwr">
      <option value="8.5">8.5 dBm (默认)</option>
      <option value="11">11 dBm</option>
      <option value="13">13 dBm</option>
      <option value="15">15 dBm</option>
      <option value="17">17 dBm</option>
      <option value="19.5">19.5 dBm (最大)</option>
    </select>
    <button class="sec" onclick="applyTxPwr()">立即应用功率</button>
  </div>
  <div class="row">
    <input id="ssid" placeholder="Wi-Fi SSID">
    <input id="pass" type="password" placeholder="Wi-Fi 密码">
    <input id="nasUp" placeholder="NAS 上传 URL (http://...)" style="min-width:220px">
    <input id="nasVer" placeholder="NAS 版本 JSON URL" style="min-width:220px">
    <button onclick="saveCfg()">保存并重启</button>
  </div>
</details>

<details class="panel">
  <summary>STM32 无线烧录 (AN3155 8E1) &amp; 运行日志 (点击展开)</summary>
  <div class="row">
    <input id="stmUrl" placeholder="STM32 .bin HTTP URL" style="flex:1;min-width:240px">
    <button id="btnFlash" class="danger" onclick="flashStm32()">烧录 STM32</button>
  </div>
  <pre id="log">Ready.</pre>
</details>

<script>
const MAX_PTS = 300;
const pts = [];
let ws = null;
let simOn = false;

function log(msg){
  const el = document.getElementById('log');
  el.textContent = `[${new Date().toLocaleTimeString()}] ${msg}\n` + el.textContent.slice(0, 2500);
}

function resizeCanvas(){
  const c = document.getElementById('chart');
  const rect = c.getBoundingClientRect();
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  c.width = Math.max(300, Math.round(rect.width * dpr));
  c.height = Math.max(200, Math.round(rect.height * dpr));
  drawChart();
}

function toggleFullscreen(){
  const el = document.documentElement;
  if (!document.fullscreenElement && !document.webkitFullscreenElement) {
    if (el.requestFullscreen) el.requestFullscreen();
    else if (el.webkitRequestFullscreen) el.webkitRequestFullscreen();
  } else {
    if (document.exitFullscreen) document.exitFullscreen();
    else if (document.webkitExitFullscreen) document.webkitExitFullscreen();
  }
}

document.addEventListener('fullscreenchange', () => {
  document.getElementById('btnFs').textContent = document.fullscreenElement ? '退出全屏' : '全屏';
  setTimeout(resizeCanvas, 120);
});

function refreshStatus(){
  fetch('/api/status').then(r=>r.json()).then(s=>{
    document.getElementById('rfState').textContent = `${s.rssi}dBm / ${s.txpwr}dBm`;
    const sel = document.getElementById('txpwr');
    if (sel && s.txpwr) sel.value = s.txpwr;
  }).catch(()=>{});
}

function connectWS(){
  const host = location.hostname || '192.168.4.1';
  ws = new WebSocket(`ws://${host}:81/`);
  ws.onopen = () => { document.getElementById('wsState').textContent = 'WS 已连接'; document.getElementById('wsState').className = 'badge ok'; };
  ws.onclose = () => { document.getElementById('wsState').textContent = 'WS 断开'; document.getElementById('wsState').className = 'badge'; setTimeout(connectWS, 1500); };
  ws.onmessage = (ev) => {
    try {
      const d = JSON.parse(ev.data);
      if (d.type === 'info') { log(d.msg); return; }
      if (typeof d.sim !== 'undefined') {
        simOn = !!d.sim;
        const ss = document.getElementById('simState');
        ss.textContent = simOn ? '仿真开 (20Hz)' : '仿真关';
        ss.className = simOn ? 'badge warn' : 'badge';
      }
      if (typeof d.p === 'undefined') return;
      document.getElementById('vP').textContent = d.p.toFixed(2);
      document.getElementById('vF').textContent = d.f.toFixed(2);
      document.getElementById('vR').textContent = `${Math.round(d.rpm)} / ${Math.round(d.trpm)}`;
      document.getElementById('vV').textContent = d.v.toFixed(2);
      document.getElementById('vT').textContent = `${(d.t/1000).toFixed(1)}s / S${d.s}`;
      const bs = document.getElementById('brewState');
      bs.textContent = d.b ? '萃取中' : '待机';
      bs.className = d.b ? 'badge ok' : 'badge';

      pts.push(d);
      if (pts.length > MAX_PTS) pts.shift();
      drawChart();
    } catch(e){}
  };
}

function drawChart(){
  const c = document.getElementById('chart');
  const ctx = c.getContext('2d');
  const w = c.width, h = c.height;
  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  ctx.clearRect(0,0,w,h);

  const padL = 36 * dpr, padV = 12 * dpr;
  ctx.strokeStyle = '#21262d'; ctx.lineWidth = Math.max(1, dpr);
  ctx.fillStyle = '#8b949e'; ctx.font = `${Math.round(11 * dpr)}px monospace`;
  for (let bar = 0; bar <= 12; bar += 3) {
    const y = h - (bar / 12) * (h - padV * 2) - padV;
    ctx.beginPath(); ctx.moveTo(padL, y); ctx.lineTo(w, y); ctx.stroke();
    ctx.fillText(bar + 'B', 4 * dpr, y + 4 * dpr);
  }
  if (pts.length < 2) return;

  const plot = (fn, color) => {
    ctx.strokeStyle = color; ctx.lineWidth = 2 * dpr; ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {
      const x = padL + (i / (MAX_PTS - 1)) * (w - padL - 8 * dpr);
      const y = h - fn(pts[i]) * (h - padV * 2) - padV;
      if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    }
    ctx.stroke();
  };
  plot(d => Math.min(1, Math.max(0, d.p / 12)), '#58a6ff');
  plot(d => Math.min(1, Math.max(0, d.f / 6)),  '#3fb950');
  plot(d => Math.min(1, Math.max(0, d.v / 5)),  '#d2a8ff');
}

function clearChart(){ pts.length = 0; drawChart(); }
function toggleSim(){ fetch(`/api/sim?on=${simOn?0:1}`).then(r=>r.text()).then(log); }
function sendCmd(c){ if(ws && ws.readyState===1) ws.send(JSON.stringify({cmd:c})); }
function loadShots(){ fetch('/api/shots').then(r=>r.text()).then(t=>log('Shots:\n'+t)); }
function applyTxPwr(){
  const val = document.getElementById('txpwr').value;
  fetch('/api/txpwr?val=' + encodeURIComponent(val)).then(r=>r.text()).then(t=>{ log(t); refreshStatus(); });
}
function saveCfg(){
  const p = new URLSearchParams({
    ssid: document.getElementById('ssid').value,
    pass: document.getElementById('pass').value,
    nas_up: document.getElementById('nasUp').value,
    nas_ver: document.getElementById('nasVer').value,
    txpwr: document.getElementById('txpwr').value
  });
  fetch('/api/config', {method:'POST', body:p}).then(r=>r.text()).then(log);
}
function flashStm32(){
  const u = document.getElementById('stmUrl').value;
  if(!u){ log('请输入 STM32 .bin URL'); return; }
  const btn = document.getElementById('btnFlash');
  btn.disabled = true;
  btn.textContent = '烧录中...';
  fetch('/api/stm32_flash', {method:'POST', body:new URLSearchParams({url:u})})
    .then(r=>r.text()).then(log)
    .catch(e=>log('Flash error: ' + e))
    .finally(()=>{ btn.disabled = false; btn.textContent = '烧录 STM32'; });
}

window.addEventListener('resize', resizeCanvas);
resizeCanvas();
refreshStatus();
setInterval(refreshStatus, 5000);
connectWS();
</script>
</body>
</html>
)rawliteral";
