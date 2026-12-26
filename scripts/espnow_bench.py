#!/usr/bin/env python3
"""Wired USB-CDC ESP-NOW LR Benchmark Runner for Armbian NAS / Windows.

Connects over wired USB-CDC (/dev/ttyACM0 on Armbian Linux, COMx on Windows)
to the Stamp ESP32-C3 running `bench_dongle` firmware.

Zero third-party dependencies on Linux (uses stdlib termios + select).
Uses `pyserial` automatically on Windows (or Linux if installed).
Always avoids DTR/RTS reset pulses when opening ESP32-C3 USB-CDC.

Usage:
  python3 espnow_bench.py --port /dev/ttyACM0
  python3 espnow_bench.py --port /dev/ttyACM0 --matrix
  python3 espnow_bench.py --port /dev/ttyACM0 --cmd "PING 200 40"
  python3 espnow_bench.py --port /dev/ttyACM0 --cmd "RECOVERY"
"""
import argparse
import json
import os
import select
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
            raise RuntimeError("On Windows, please install pyserial: pip install pyserial")

        import termios

        fd = os.open(self.port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        attrs = termios.tcgetattr(fd)
        # Raw 8N1, no flow control, no HUPCL (prevents DTR drop on close)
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


def send_and_wait(link: WiredSerialLink, cmd: str, expect_types, timeout_s: float = 20.0):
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


def wait_for_pair(link: WiredSerialLink, timeout_s: float = 15.0):
    info = send_and_wait(link, "INFO", {"info"}, timeout_s=3.0)
    print(f"[INFO] {json.dumps(info, ensure_ascii=False)}")
    if info.get("paired") == 1:
        return True
    print(f"[PAIR] Waiting up to {timeout_s:.0f}s for Coffee Machine ESP32-C3 beacon...")
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        line = link.read_line(timeout_s=0.5)
        if not line:
            continue
        try:
            obj = json.loads(line)
        except json.JSONDecodeError:
            continue
        print(f"  [event] {line}")
        if obj.get("type") == "paired":
            return True
    return False


def print_summary_table(rows):
    print("\n================ ESP-NOW LR BENCHMARK SUMMARY ================")
    print(f"{'Mode':<6} {'Ch':<3} {'Tx':<5} | {'Ping Loss':<10} {'Med/P95 RTT':<14} {'MaxCL':<5} | {'25Hz Loss':<10} {'Gap':<4} | {'D-RSSI':<7} {'N-RSSI':<7}")
    print("-" * 92)
    for r in rows:
        p = r["ping"]
        s = r["stream"]
        mode = "LR" if r["lr"] else "STD"
        p_loss = f"{p.get('loss_pct', 100):.2f}%" if p.get("type") == "ping_done" else "ERR"
        p_rtt = f"{p.get('rtt_med_ms', 0):.1f}/{p.get('rtt_p95_ms', 0):.1f}ms" if p.get("type") == "ping_done" else "-"
        p_cl = str(p.get("max_consec_loss", "-"))
        s_loss = f"{s.get('loss_pct', 100):.2f}%" if s.get("type") == "stream_done" else "ERR"
        s_gap = str(s.get("max_gap", "-"))
        dr = f"{p.get('dongle_rssi', -127):.1f}" if p.get("type") == "ping_done" else "-"
        nr = f"{p.get('node_rssi', -127):.1f}" if p.get("type") == "ping_done" else "-"
        print(f"{mode:<6} {r['ch']:<3} {r['tx']:<5.1f} | {p_loss:<10} {p_rtt:<14} {p_cl:<5} | {s_loss:<10} {s_gap:<4} | {dr:<7} {nr:<7}")
    print("==============================================================\n")


def main():
    ap = argparse.ArgumentParser(description="Wired USB-CDC ESP-NOW LR Benchmark Runner")
    ap.add_argument("--port", default="/dev/ttyACM0", help="Serial port (default: /dev/ttyACM0)")
    ap.add_argument("--cmd", default="", help="Send a single command and exit (e.g. 'INFO', 'PING 200 40', 'RECOVERY')")
    ap.add_argument("--matrix", action="store_true", help="Run channel (6, 11, 1) x power (15dBm, 19.5dBm) LR matrix")
    ap.add_argument("--ping-count", type=int, default=200)
    ap.add_argument("--stream-count", type=int, default=500)
    args = ap.parse_args()

    link = WiredSerialLink(args.port)
    print(f"[USB] Opening wired USB-CDC {args.port} (no DTR/RTS reset)...")
    link.open()
    time.sleep(0.2)

    try:
        if args.cmd:
            res = send_and_wait(link, args.cmd, {"info", "paired", "unpaired", "pairing_wait", "ping_done", "stream_done", "rf_ok", "recovery"}, timeout_s=60.0)
            print(json.dumps(res, ensure_ascii=False, indent=2))
            return

        if not wait_for_pair(link, timeout_s=20.0):
            print("[FAIL] Not paired. Ensure Coffee Machine ESP32-C3 is powered on and on the same channel (default ch 6 LR).")
            sys.exit(1)

        if args.matrix:
            configs = [
                (6, 15.0, 1),
                (6, 19.5, 1),
                (11, 15.0, 1),
                (11, 19.5, 1),
                (1, 15.0, 1),
            ]
        else:
            info = send_and_wait(link, "INFO", {"info"}, timeout_s=3.0)
            configs = [(int(info.get("ch", 6)), float(info.get("tx_dbm", 15.0)), int(info.get("lr", 1)))]

        rows = []
        for ch, tx, lr in configs:
            print(f"\n>>> Testing ch={ch} tx={tx:.1f}dBm lr={lr} ...")
            if args.matrix:
                rf = send_and_wait(link, f"SET_RF {ch} {tx:.1f} {lr}", {"rf_ok"}, timeout_s=5.0)
                print(f"  [RF] {json.dumps(rf)}")
                if rf.get("type") != "rf_ok":
                    rows.append({"ch": ch, "tx": tx, "lr": lr, "ping": rf, "stream": rf})
                    continue
                time.sleep(0.3)

            ping_res = send_and_wait(link, f"PING {args.ping_count} 40", {"ping_done"}, timeout_s=args.ping_count * 0.3 + 5.0)
            print(f"  [PING] {json.dumps(ping_res)}")
            stream_res = send_and_wait(link, f"STREAM {args.stream_count} 40 90", {"stream_done"}, timeout_s=args.stream_count * 0.05 + 8.0)
            print(f"  [STREAM] {json.dumps(stream_res)}")
            rows.append({"ch": ch, "tx": tx, "lr": lr, "ping": ping_res, "stream": stream_res})

        print_summary_table(rows)
    finally:
        link.close()


if __name__ == "__main__":
    main()
