#!/usr/bin/env python3
"""ESP-NOW Relay / Wired USB-CDC Benchmark Runner for Armbian NAS & Windows.

Supports two transports (zero third-party dependencies on Linux):
  1. LAN UDP mode (`--udp auto` or `--udp 192.168.6.x`):
     Talks to the standalone Stamp ESP32-C3 Wi-Fi <-> ESP-NOW Relay on UDP 8095
     (auto-discovers relay IP via UDP 8096 beacon when `--udp auto` is given).
  2. Wired USB-CDC mode (`--port /dev/ttyACM0` or `COMx`):
     Direct serial link with no DTR/RTS reset pulse.

Examples:
  python3 espnow_bench.py --udp auto
  python3 espnow_bench.py --udp auto --matrix
  python3 espnow_bench.py --udp 192.168.6.120 --cmd "INFO"
  python3 espnow_bench.py --port /dev/ttyACM0 --cmd "SET_WIFI MySSID MyPass"
"""
import argparse
import json
import os
import select
import socket
import sys
import time

try:
    import serial as pyserial  # type: ignore
except ImportError:
    pyserial = None


class WiredSerialLink:
    """Thin cross-platform wired USB-CDC wrapper (dtr=False, rts=False)."""

    def __init__(self, port: str, baud: int = 115200):
        self.port = port
        self.baud = baud
        self._ser = None
        self._fd = None
        self._buf = bytearray()

    def open(self):
        if pyserial is not None:
            ser = pyserial.Serial()
            ser.port = self.port
            ser.baudrate = self.baud
            ser.timeout = 0.05
            ser.dtr = False
            ser.rts = False
            ser.open()
            ser.dtr = False
            ser.rts = False
            self._ser = ser
            return

        if os.name != "posix":
            raise RuntimeError("On Windows, please install pyserial or use --udp mode.")

        import termios

        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        attrs[0] = 0
        attrs[1] = 0
        attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB | termios.CRTSCTS | termios.HUPCL)) | termios.CS8 | termios.CREAD | termios.CLOCAL
        attrs[3] = 0
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
        self._fd = fd

    def close(self):
        if self._ser is not None:
            try:
                self._ser.close()
            finally:
                self._ser = None
        if self._fd is not None:
            try:
                os.close(self._fd)
            finally:
                self._fd = None

    def drain(self, duration_s: float = 0.25):
        deadline = time.monotonic() + duration_s
        while time.monotonic() < deadline:
            if self._ser is not None:
                chunk = self._ser.read(512)
                if not chunk:
                    time.sleep(0.02)
            else:
                r, _, _ = select.select([self._fd], [], [], 0.03)
                if r:
                    try:
                        os.read(self._fd, 1024)
                    except BlockingIOError:
                        pass
        self._buf.clear()

    def write_line(self, line: str):
        data = (line.strip() + "\n").encode("utf-8")
        if self._ser is not None:
            self._ser.write(data)
            self._ser.flush()
        else:
            os.write(self._fd, data)

    def read_line(self, timeout_s: float = 1.0):
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            nl = self._buf.find(b"\n")
            if nl != -1:
                line = bytes(self._buf[:nl]).decode("utf-8", errors="replace").strip()
                del self._buf[: nl + 1]
                return line

            rem = max(0.01, deadline - time.monotonic())
            if self._ser is not None:
                chunk = self._ser.read(256)
                if chunk:
                    self._buf.extend(chunk)
            else:
                r, _, _ = select.select([self._fd], [], [], min(0.05, rem))
                if r:
                    try:
                        chunk = os.read(self._fd, 512)
                        if chunk:
                            self._buf.extend(chunk)
                    except BlockingIOError:
                        pass
        return None


class UdpRelayLink:
    """Zero-dependency UDP client for the standalone Stamp ESP32-C3 Relay."""

    def __init__(self, host: str, port: int = 8095):
        self.host = host
        self.port = port
        self._sock = None

    @staticmethod
    def discover(timeout_s: float = 12.0, beacon_port: int = 8096):
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        s.bind(("", beacon_port))
        s.settimeout(0.5)
        deadline = time.monotonic() + timeout_s
        print(f"[UDP] Listening for Stamp Relay beacon on UDP :{beacon_port} (up to {timeout_s:.0f}s)...")
        try:
            while time.monotonic() < deadline:
                try:
                    data, addr = s.recvfrom(1024)
                    obj = json.loads(data.decode("utf-8", errors="replace").strip())
                    if obj.get("role") == "bench_relay":
                        ip = obj.get("ip") or addr[0]
                        print(f"[UDP] Discovered Stamp Relay at {ip} (Wi-Fi RSSI={obj.get('wifi_rssi')} dBm, ch={obj.get('ch')})")
                        return ip
                except socket.timeout:
                    continue
                except Exception:
                    continue
        finally:
            s.close()
        return None

    def open(self):
        self._sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._sock.settimeout(0.5)

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None

    def drain(self, duration_s: float = 0.05):
        pass

    def write_line(self, line: str):
        if not line.strip():
            return
        self._sock.sendto((line.strip() + "\n").encode("utf-8"), (self.host, self.port))

    def read_line(self, timeout_s: float = 1.0):
        self._sock.settimeout(max(0.05, timeout_s))
        try:
            data, _ = self._sock.recvfrom(2048)
            return data.decode("utf-8", errors="replace").strip()
        except socket.timeout:
            return None


def send_and_wait(link, cmd: str, expect_types, timeout_s: float = 20.0):
    link.write_line(cmd)
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        line = link.read_line(timeout_s=min(1.0, max(0.05, deadline - time.monotonic())))
        if not line:
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            print(f"  [raw] {line}")
            continue
        t = obj.get("type")
        if t in expect_types or t == "err":
            return obj
        print(f"  [event] {line}")
    return {"type": "timeout", "cmd": cmd}


def wait_for_pair(link, timeout_s: float = 20.0):
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        info = send_and_wait(link, "INFO", {"info"}, timeout_s=3.0)
        print(f"[INFO] {json.dumps(info, ensure_ascii=False)}")
        if info.get("paired") == 1:
            return info
        print("[PAIR] Waiting for Coffee Machine ESP32-C3 beacon on ch 1...")
        time.sleep(2.0)
    return None


def print_summary_table(rows):
    print("\n================ ESP-NOW RELAY BENCHMARK SUMMARY ================")
    print(f"{'Ch':<3} {'Tx':<5} | {'Ping Loss':<10} {'Med/P95 RTT':<14} {'MaxCL':<5} | {'25Hz Loss':<10} {'Gap':<4} | {'WiFi':<5} {'D-RSSI':<7} {'N-RSSI':<7}")
    print("-" * 96)
    for r in rows:
        p = r["ping"]
        s = r["stream"]
        p_loss = f"{p.get('loss_pct', 100):.2f}%" if p.get("type") == "ping_done" else "ERR"
        p_rtt = f"{p.get('rtt_med_ms', 0):.1f}/{p.get('rtt_p95_ms', 0):.1f}ms" if p.get("type") == "ping_done" else "-"
        p_cl = str(p.get("max_consec_loss", "-"))
        s_loss = f"{s.get('loss_pct', 100):.2f}%" if s.get("type") == "stream_done" else "ERR"
        s_gap = str(s.get("max_gap", "-"))
        wr = str(p.get("wifi_rssi", "-")) if p.get("type") == "ping_done" else "-"
        dr = f"{p.get('dongle_rssi', -127):.1f}" if p.get("type") == "ping_done" else "-"
        nr = f"{p.get('node_rssi', -127):.1f}" if p.get("type") == "ping_done" else "-"
        print(f"{r['ch']:<3} {r['tx']:<5.1f} | {p_loss:<10} {p_rtt:<14} {p_cl:<5} | {s_loss:<10} {s_gap:<4} | {wr:<5} {dr:<7} {nr:<7}")
    print("=================================================================\n")


def main():
    ap = argparse.ArgumentParser(description="ESP-NOW Relay / USB-CDC Benchmark Runner")
    ap.add_argument("--udp", default="", help="Relay IP or 'auto' to auto-discover over LAN UDP")
    ap.add_argument("--port", default="/dev/ttyACM0", help="Serial port if --udp is not set")
    ap.add_argument("--cmd", default="", help="Send a single command and exit (e.g. 'INFO', 'PING 200 40', 'RECOVERY')")
    ap.add_argument("--matrix", action="store_true", help="Test TX power matrix (8.5, 11.0, 15.0 dBm) on router channel")
    ap.add_argument("--ping-count", type=int, default=200)
    ap.add_argument("--stream-count", type=int, default=500)
    args = ap.parse_args()

    if args.udp:
        host = args.udp
        if host.lower() == "auto":
            host = UdpRelayLink.discover(timeout_s=15.0)
            if not host:
                print("[FAIL] No Stamp Relay beacon received on UDP 8096. Check Wi-Fi connection on the Relay.")
                sys.exit(1)
        link = UdpRelayLink(host)
        print(f"[UDP] Connecting to Stamp Relay {host}:8095...")
        link.open()
    else:
        link = WiredSerialLink(args.port)
        print(f"[USB] Opening wired USB-CDC {args.port} (no DTR/RTS reset)...")
        link.open()
        link.drain(0.25)
        link.write_line("")
        link.drain(0.15)

    try:
        if args.cmd:
            res = send_and_wait(
                link,
                args.cmd,
                {"info", "paired", "unpaired", "pairing_wait", "ping_done", "stream_done", "rf_ok", "recovery", "wifi_saved"},
                timeout_s=60.0,
            )
            print(json.dumps(res, ensure_ascii=False, indent=2))
            return

        info = wait_for_pair(link, timeout_s=20.0)
        if not info:
            print("[FAIL] Not paired. Ensure Coffee Machine ESP32-C3 is powered on (ch 1 standard ESP-NOW).")
            sys.exit(1)

        active_ch = int(info.get("ch", 1))
        if args.matrix:
            configs = [
                (active_ch, 8.5),
                (active_ch, 11.0),
                (active_ch, 15.0),
            ]
        else:
            configs = [(active_ch, float(info.get("tx_dbm", 8.5)))]

        rows = []
        for ch, tx in configs:
            print(f"\n>>> Testing ch={ch} tx={tx:.1f}dBm (standard ESP-NOW) ...")
            if args.matrix:
                rf = send_and_wait(link, f"SET_RF {ch} {tx:.1f} 0", {"rf_ok"}, timeout_s=5.0)
                print(f"  [RF] {json.dumps(rf)}")
                if rf.get("type") != "rf_ok":
                    rows.append({"ch": ch, "tx": tx, "ping": rf, "stream": rf})
                    continue
                time.sleep(0.3)

            ping_res = send_and_wait(link, f"PING {args.ping_count} 40", {"ping_done"}, timeout_s=args.ping_count * 0.3 + 5.0)
            print(f"  [PING] {json.dumps(ping_res)}")
            stream_res = send_and_wait(link, f"STREAM {args.stream_count} 40 90", {"stream_done"}, timeout_s=args.stream_count * 0.05 + 8.0)
            print(f"  [STREAM] {json.dumps(stream_res)}")
            rows.append({"ch": ch, "tx": tx, "ping": ping_res, "stream": stream_res})

        print_summary_table(rows)
    finally:
        link.close()


if __name__ == "__main__":
    main()
