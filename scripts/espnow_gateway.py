#!/usr/bin/env python3
"""Unified Armbian NAS Gateway for Dual-Mode Coffee Machine ESP32-C3 + Stamp Relay.

Zero third-party dependencies (stdlib only).
Features:
  - Auto-discovers standalone Stamp Relay (UDP :8096 beacon) and exchanges binary
    ESP-NOW-framed packets on UDP :8095.
  - Exposes a single HTTP API (default :8092, configurable via ESPRESSO_GW_PORT)
    for BOTH `ui.html` and AI automation:
      GET  /health
      GET  /api/link_mode      (returns active mode, online state, dual-hop RSSI)
      POST /api/link_mode      ({"mode": "espnow_relay"|"direct_wifi", "coffee_ip": optional})
      GET  /api/telemetry      (latest 25 Hz telemetry frame + recent log lines)
      POST /api/cmd            ({"cmd": "S" | "B" | ...})
      GET  /api/fw/list        (lists .bin files in FW_DIR with size & CRC32)
      POST /api/fw/flash       ({"target": "stm32"|"coffee_esp32", "file": "..."})
      GET  /api/fw/status      (live ESP-NOW chunked flash progress & result)
      GET  /shots/list | /shots/latest | /shots/<name>
  - Records shot CSVs automatically when b transitions 1 -> 0.
"""
import hashlib
import json
import os
import re
import socket
import struct
import threading
import time
import urllib.request
import zlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

GW_PORT = int(os.environ.get("ESPRESSO_GW_PORT", "8092"))
DATA_DIR = os.environ.get("ESPRESSO_DATA_DIR", "/data/coffee")
FW_DIR = os.environ.get("ESPRESSO_FW_DIR", "/data/fw")
UDP_BEACON_PORT = int(os.environ.get("ESPRESSO_BEACON_PORT", "8096"))
UDP_BRIDGE_PORT = int(os.environ.get("ESPRESSO_BRIDGE_PORT", "8095"))

socket.setdefaulttimeout(10)

MAGIC0, MAGIC1, PROTO_VER = 0xA5, 0x5A, 1
MSG_HEARTBEAT = 0x03
MSG_TELEM_25HZ = 0x20
MSG_CMD_REQ = 0x21
MSG_CMD_ACK = 0x22
MSG_BLACKBOX_REQ = 0x23
MSG_BLACKBOX_DATA = 0x24
MSG_SET_LINK_MODE = 0x25
MSG_SET_LINK_ACK = 0x26
MSG_STM32_LINE = 0x27
MSG_FW_BEGIN = 0x30
MSG_FW_CHUNK = 0x31
MSG_FW_ACK = 0x32
MSG_FW_COMMIT = 0x33
MSG_FW_PROGRESS = 0x34

CMD_STM32_RAW = 1
FW_TARGET_STM32 = 0
FW_TARGET_COFFEE = 1


def crc16_ccitt(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
    return crc


def build_frame(msg_type: int, seq: int, payload: bytes = b"") -> bytes:
    hdr = struct.pack("<BBBBHH", MAGIC0, MAGIC1, PROTO_VER, msg_type, seq & 0xFFFF, len(payload))
    body = hdr + payload
    return body + struct.pack("<H", crc16_ccitt(body))


def parse_frame(raw: bytes):
    if len(raw) < 10:
        return None
    m0, m1, ver, mtype, seq, plen = struct.unpack("<BBBBHH", raw[:8])
    if m0 != MAGIC0 or m1 != MAGIC1 or ver != PROTO_VER or len(raw) != 8 + plen + 2:
        return None
    rx_crc = struct.unpack("<H", raw[8 + plen : 10 + plen])[0]
    if rx_crc != crc16_ccitt(raw[: 8 + plen]):
        return None
    return mtype, seq, raw[8 : 8 + plen]


class GatewayState:
    def __init__(self):
        self.lock = threading.Lock()
        self.tx_seq = 0
        self.cmd_id = 0
        self.relay_ip = os.environ.get("ESPRESSO_RELAY_IP", "192.168.6.206")
        self.relay_last_ms = 0.0
        self.relay_info = {}
        self.coffee_ip = os.environ.get("ESPRESSO_COFFEE_IP", "")
        self.coffee_hb = {}
        self.coffee_last_ms = 0.0
        self.target_mode = "espnow_relay"
        self.switching = False
        self.latest_telem = {}
        self.logs = []
        self.prev_brew = 0
        self.active_shot_rows = []
        self.active_shot_id = 0
        self.cmd_ack_event = threading.Event()
        self.last_cmd_ack = {}
        self.link_ack_event = threading.Event()
        self.fw_ack_event = threading.Event()
        self.last_fw_ack = None
        self.fw_status = {"active": False, "target": "", "file": "", "pct": 0, "done": True, "ok": False, "msg": "Idle"}
        self.udp_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.udp_sock.bind(("", 0))
        self.udp_sock.settimeout(0.5)

    def next_seq(self):
        with self.lock:
            self.tx_seq = (self.tx_seq + 1) & 0xFFFF
            return self.tx_seq

    def send_espnow(self, msg_type: int, payload: bytes = b""):
        ip = self.relay_ip
        if not ip:
            return False
        pkt = build_frame(msg_type, self.next_seq(), payload)
        self.udp_sock.sendto(pkt, (ip, UDP_BRIDGE_PORT))
        return True

    def add_log(self, msg: str):
        with self.lock:
            self.logs.append({"ts": int(time.time() * 1000), "msg": msg})
            if len(self.logs) > 40:
                self.logs = self.logs[-40:]

    def save_shot_csv(self):
        if len(self.active_shot_rows) < 15:
            self.active_shot_rows = []
            return
        shots_dir = os.path.join(DATA_DIR, "shots")
        os.makedirs(shots_dir, exist_ok=True)
        fname = f"shot_{int(time.time())}.csv"
        content = "t,p,f,rpm,trpm,v,va,b,s,e,m,tp,ef\n" + "\n".join(self.active_shot_rows) + "\n"
        with open(os.path.join(shots_dir, fname), "w", encoding="utf-8") as f:
            f.write(content)
        self.add_log(f"Saved shot CSV: {fname} ({len(self.active_shot_rows)} frames)")
        self.active_shot_rows = []

    def handle_espnow_packet(self, raw: bytes):
        parsed = parse_frame(raw)
        if not parsed:
            return
        mtype, _seq, payload = parsed
        now = time.time()

        if mtype == MSG_HEARTBEAT and len(payload) >= 20:
            role, lmode, ch, txq, rssi, s_on, brew, paired, up_s, heap = struct.unpack("<BBBBbBBBII", payload[:16])
            ver = payload[16:32].split(b"\x00", 1)[0].decode("ascii", errors="ignore")
            with self.lock:
                self.coffee_last_ms = now
                self.coffee_hb = {
                    "role": role,
                    "link_mode": "direct_wifi" if lmode == 1 else "espnow_relay",
                    "ch": ch,
                    "tx_dbm": round(txq / 4.0, 2),
                    "coffee_rx_rssi": rssi,
                    "stm32_online": bool(s_on),
                    "is_brewing": bool(brew),
                    "paired": bool(paired),
                    "uptime_s": up_s,
                    "free_heap": heap,
                    "fw_ver": ver,
                }
                if not self.switching:
                    self.target_mode = self.coffee_hb["link_mode"]

        elif mtype == MSG_TELEM_25HZ and len(payload) > 10:
            shot_id, fseq, sg, sf = struct.unpack("<IHhh", payload[:10])
            line = payload[10:].decode("ascii", errors="ignore").strip()
            if line.startswith("D,") and "*" in line:
                body = line[2 : line.rfind("*")]
                parts = body.split(",")
                if len(parts) >= 9:
                    vals = [float(x) for x in parts[:13]]
                    b_val = int(vals[6])
                    tf = {
                        "t": int(vals[0]),
                        "p": vals[1],
                        "f": vals[2],
                        "rpm": vals[3],
                        "trpm": vals[4],
                        "v": vals[5],
                        "b": b_val,
                        "s": int(vals[7]),
                        "e": int(vals[8]),
                        "va": vals[9] if len(vals) >= 10 else 0.0,
                        "m": int(vals[10]) if len(vals) >= 11 else 0,
                        "tp": vals[11] if len(vals) >= 12 else 8.8,
                        "ef": vals[12] if len(vals) >= 13 else 0.0,
                        "shot_id": shot_id,
                        "seq": fseq,
                        "scale_g": None if sg < 0 else round(sg / 10.0, 1),
                        "rx_ts": int(now * 1000),
                    }
                    with self.lock:
                        self.latest_telem = tf
                        self.coffee_last_ms = now
                        if self.prev_brew == 0 and b_val == 1:
                            self.active_shot_id = shot_id
                            self.active_shot_rows = []
                        if b_val == 1:
                            self.active_shot_rows.append(
                                f"{tf['t']},{tf['p']:.2f},{tf['f']:.2f},{tf['rpm']:.0f},{tf['trpm']:.0f},"
                                f"{tf['v']:.2f},{tf['va']:.2f},{tf['b']},{tf['s']},{tf['e']},{tf['m']},"
                                f"{tf['tp']:.2f},{tf['ef']:.2f}"
                            )
                        if self.prev_brew == 1 and b_val == 0:
                            self.save_shot_csv()
                        self.prev_brew = b_val

        elif mtype == MSG_STM32_LINE:
            line = payload.decode("ascii", errors="ignore").strip()
            if line:
                self.add_log("STM32: " + line)

        elif mtype == MSG_CMD_ACK and len(payload) >= 4:
            cid, status, _ = struct.unpack("<HBB", payload[:4])
            self.last_cmd_ack = {"cmd_id": cid, "status": status}
            self.cmd_ack_event.set()

        elif mtype == MSG_SET_LINK_ACK:
            self.link_ack_event.set()

        elif mtype == MSG_FW_ACK and len(payload) >= 8:
            st, tgt, _, noff = struct.unpack("<BBHI", payload[:8])
            self.last_fw_ack = {"status": st, "target": tgt, "next_offset": noff}
            self.fw_ack_event.set()

        elif mtype == MSG_FW_PROGRESS and len(payload) >= 52:
            tgt, pct, done, ok = struct.unpack("<BBBB", payload[:4])
            msg = payload[4:52].split(b"\x00", 1)[0].decode("ascii", errors="ignore")
            with self.lock:
                self.fw_status.update(
                    {
                        "active": not bool(done),
                        "pct": int(pct if pct <= 100 else self.fw_status.get("pct", 0)),
                        "done": bool(done),
                        "ok": bool(ok),
                        "msg": msg,
                    }
                )
            self.add_log(f"FW[{tgt}] {pct}%: {msg}")


STATE = GatewayState()


def beacon_listener_loop():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    s.bind(("", UDP_BEACON_PORT))
    while True:
        try:
            data, addr = s.recvfrom(1024)
            obj = json.loads(data.decode("utf-8", errors="ignore").strip())
            if obj.get("role") == "nas_relay":
                with STATE.lock:
                    STATE.relay_ip = obj.get("ip") or addr[0]
                    STATE.relay_info = obj
                    STATE.relay_last_ms = time.time()
        except Exception:
            time.sleep(0.2)


def bridge_rx_loop():
    # Periodically ping relay so it learns our NAS source IP/port immediately
    last_hello = 0.0
    while True:
        now = time.time()
        if STATE.relay_ip and (now - last_hello > 3.0):
            last_hello = now
            try:
                STATE.udp_sock.sendto(b"INFO\n", (STATE.relay_ip, UDP_BRIDGE_PORT))
            except OSError:
                pass
        try:
            raw, _addr = STATE.udp_sock.recvfrom(1024)
            if len(raw) >= 2 and raw[0] == MAGIC0 and raw[1] == MAGIC1:
                STATE.handle_espnow_packet(raw)
            else:
                obj = json.loads(raw.decode("utf-8", errors="ignore").strip())
                if obj.get("role") == "nas_relay":
                    with STATE.lock:
                        STATE.relay_info = obj
                        STATE.relay_last_ms = time.time()
        except socket.timeout:
            continue
        except Exception:
            continue


def run_espnow_fw_flash(target_name: str, filename: str):
    fpath = os.path.join(FW_DIR, filename)
    if not os.path.isfile(fpath):
        with STATE.lock:
            STATE.fw_status = {"active": False, "target": target_name, "file": filename, "pct": 0, "done": True, "ok": False, "msg": "File not found"}
        return

    with open(fpath, "rb") as f:
        data = f.read()
    total = len(data)
    crc = zlib.crc32(data) & 0xFFFFFFFF
    target = FW_TARGET_STM32 if target_name == "stm32" else FW_TARGET_COFFEE
    chunk_size = 200

    with STATE.lock:
        STATE.fw_status = {"active": True, "target": target_name, "file": filename, "pct": 0, "done": False, "ok": False, "msg": "Starting ESP-NOW transfer..."}

    # FW_BEGIN
    begin_pay = struct.pack("<BBHII", target, 0, chunk_size, total, crc)
    STATE.fw_ack_event.clear()
    STATE.send_espnow(MSG_FW_BEGIN, begin_pay)
    if not STATE.fw_ack_event.wait(3.0) or not STATE.last_fw_ack or STATE.last_fw_ack["status"] != 0:
        with STATE.lock:
            STATE.fw_status.update({"active": False, "done": True, "ok": False, "msg": "Coffee node rejected FW_BEGIN (check safety/pairing)"})
        return

    # Stream chunks with ACK & automatic retry
    offset = 0
    while offset < total:
        chunk = data[offset : offset + chunk_size]
        pay = struct.pack("<IH", offset, len(chunk)) + chunk
        acked = False
        for _attempt in range(8):
            STATE.fw_ack_event.clear()
            STATE.send_espnow(MSG_FW_CHUNK, pay)
            if STATE.fw_ack_event.wait(0.8) and STATE.last_fw_ack:
                st = STATE.last_fw_ack["status"]
                if st == 0 and STATE.last_fw_ack["next_offset"] == offset + len(chunk):
                    acked = True
                    break
                if st == 1:
                    offset = STATE.last_fw_ack["next_offset"]
                    break
                if st == 2:
                    with STATE.lock:
                        STATE.fw_status.update({"active": False, "done": True, "ok": False, "msg": f"Write aborted at {offset}"})
                    return
        if not acked:
            with STATE.lock:
                STATE.fw_status.update({"active": False, "done": True, "ok": False, "msg": f"Transfer timeout at {offset}/{total}"})
            return
        offset += len(chunk)
        pct = min(95, int((offset * 90) / max(1, total)))
        with STATE.lock:
            STATE.fw_status["pct"] = pct
            STATE.fw_status["msg"] = f"Uploading {offset}/{total} B"

    # FW_COMMIT
    STATE.fw_ack_event.clear()
    STATE.send_espnow(MSG_FW_COMMIT, struct.pack("<B", target))
    if not STATE.fw_ack_event.wait(4.0) or not STATE.last_fw_ack or STATE.last_fw_ack["status"] != 3:
        with STATE.lock:
            STATE.fw_status.update({"active": False, "done": True, "ok": False, "msg": "Commit/CRC32 check failed"})
        return
    with STATE.lock:
        STATE.fw_status["msg"] = "Verified! Flashing / rebooting..."


class ReusableThreadingServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _json(self, code: int, obj):
        raw = json.dumps(obj, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self._cors()
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def _read_json(self):
        ln = int(self.headers.get("Content-Length", "0") or "0")
        if ln <= 0:
            return {}
        return json.loads(self.rfile.read(ln).decode("utf-8", errors="ignore"))

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.end_headers()

    def do_GET(self):
        path = self.path.split("?", 1)[0]
        if path == "/health":
            self._json(200, {"ok": True, "service": "espnow_gateway"})
        elif path == "/api/link_mode":
            now = time.time()
            with STATE.lock:
                relay_online = (now - STATE.relay_last_ms) < 8.0
                coffee_online = (now - STATE.coffee_last_ms) < 6.0
                resp = {
                    "target_mode": STATE.target_mode,
                    "switching": STATE.switching,
                    "relay_online": relay_online,
                    "relay_ip": STATE.relay_ip,
                    "relay_wifi_rssi": STATE.relay_info.get("wifi_rssi"),
                    "relay_peer_rssi": STATE.relay_info.get("peer_rssi"),
                    "relay_tx_dbm": STATE.relay_info.get("tx_dbm"),
                    "relay_ch": STATE.relay_info.get("ch"),
                    "relay_ver": STATE.relay_info.get("ver"),
                    "coffee_online": coffee_online,
                    "coffee_ip": STATE.coffee_ip,
                    "coffee": STATE.coffee_hb,
                }
            self._json(200, resp)
        elif path == "/api/telemetry":
            with STATE.lock:
                self._json(200, {"telem": STATE.latest_telem, "logs": STATE.logs[-10:]})
        elif path == "/api/fw/list":
            os.makedirs(FW_DIR, exist_ok=True)
            files = []
            for fn in sorted(os.listdir(FW_DIR)):
                if fn.endswith(".bin"):
                    fp = os.path.join(FW_DIR, fn)
                    files.append({"name": fn, "size": os.path.getsize(fp)})
            self._json(200, {"files": files})
        elif path == "/api/fw/status":
            with STATE.lock:
                self._json(200, STATE.fw_status)
        elif path == "/shots/list":
            sd = os.path.join(DATA_DIR, "shots")
            os.makedirs(sd, exist_ok=True)
            fs = sorted([f for f in os.listdir(sd) if f.endswith(".csv")], reverse=True)
            self._json(200, fs[:20])
        else:
            self._json(404, {"error": "not_found"})

    def do_POST(self):
        path = self.path.split("?", 1)[0]
        try:
            body = self._read_json()
        except Exception:
            self._json(400, {"ok": False, "msg": "Invalid JSON"})
            return

        if path == "/api/link_mode":
            mode = body.get("mode", "")
            if mode not in ("espnow_relay", "direct_wifi"):
                self._json(400, {"ok": False, "msg": "mode must be espnow_relay or direct_wifi"})
                return
            tval = 1 if mode == "direct_wifi" else 0
            timeout_s = int(body.get("wifi_timeout_s", 90))
            if body.get("coffee_ip"):
                STATE.coffee_ip = body["coffee_ip"]

            with STATE.lock:
                STATE.target_mode = mode
                STATE.switching = True

            # Try ESP-NOW switch first
            STATE.link_ack_event.clear()
            STATE.send_espnow(MSG_SET_LINK_MODE, struct.pack("<BBH", tval, timeout_s, 0))
            acked = STATE.link_ack_event.wait(1.2)

            # Fallback: if switching from direct_wifi -> espnow_relay via Coffee HTTP IP
            if not acked and STATE.coffee_ip:
                try:
                    req = urllib.request.Request(
                        f"http://{STATE.coffee_ip}/api/link_mode",
                        data=json.dumps({"mode": mode}).encode("utf-8"),
                        headers={"Content-Type": "application/json"},
                        method="POST",
                    )
                    with urllib.request.urlopen(req, timeout=3) as r:
                        acked = (r.status == 200)
                except Exception:
                    pass

            with STATE.lock:
                STATE.switching = False
            self._json(200, {"ok": True, "mode": mode, "acked": acked})

        elif path == "/api/cmd":
            cmd = str(body.get("cmd", "")).strip()
            if not cmd:
                self._json(400, {"ok": False, "msg": "Missing cmd"})
                return
            with STATE.lock:
                STATE.cmd_id = (STATE.cmd_id + 1) & 0xFFFF
                cid = STATE.cmd_id
            pay = struct.pack("<HBB", cid, CMD_STM32_RAW, 0) + cmd.encode("ascii", errors="ignore")
            acked = False
            for _ in range(3):
                STATE.cmd_ack_event.clear()
                STATE.send_espnow(MSG_CMD_REQ, pay)
                if STATE.cmd_ack_event.wait(0.25):
                    acked = True
                    break
            self._json(200, {"ok": acked, "cmd": cmd, "cmd_id": cid})

        elif path == "/api/fw/flash":
            target = str(body.get("target", ""))
            fname = str(body.get("file", ""))
            if target not in ("stm32", "coffee_esp32") or not re.fullmatch(r"[A-Za-z0-9._-]+\.bin", fname):
                self._json(400, {"ok": False, "msg": "Invalid target or filename"})
                return
            if STATE.fw_status.get("active"):
                self._json(409, {"ok": False, "msg": "Another flash job is active"})
                return
            t = threading.Thread(target=run_espnow_fw_flash, args=(target, fname), daemon=True)
            t.start()
            self._json(202, {"ok": True, "started": True, "target": target, "file": fname})

        else:
            self._json(404, {"error": "not_found"})


def main():
    os.makedirs(os.path.join(DATA_DIR, "shots"), exist_ok=True)
    os.makedirs(FW_DIR, exist_ok=True)
    threading.Thread(target=beacon_listener_loop, daemon=True).start()
    threading.Thread(target=bridge_rx_loop, daemon=True).start()
    print(f"[espnow_gateway] Listening HTTP :{GW_PORT}, UDP beacon :{UDP_BEACON_PORT}, bridge -> {STATE.relay_ip}:{UDP_BRIDGE_PORT}")
    srv = ReusableThreadingServer(("0.0.0.0", GW_PORT), Handler)
    srv.serve_forever()


if __name__ == "__main__":
    main()
