#!/usr/bin/env python3
"""Zero-dependency NAS upload receiver for Espresso-C3.

Routes incoming HTTP POST payloads by X-Espresso-Type header:
  - shot    -> <DATA_DIR>/shots/shot_<ts>.csv
  - fault   -> <DATA_DIR>/faults/fault_<ts>.json
  - profile -> <DATA_DIR>/profiles/profiles_<ts>.json

Deduplicates uploads by SHA-256 hash stored in <DATA_DIR>/.sha256_index
and returns HTTP 409 when the exact same payload was already archived.
"""
import hashlib
import json
import os
import re
import socket
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = int(os.environ.get("ESPRESSO_PORT", "8091"))
DATA_DIR = os.environ.get("ESPRESSO_DATA_DIR", "/data/coffee")
INDEX_FILE = os.path.join(DATA_DIR, ".sha256_index")

TYPE_MAP = {
    "shot": ("shots", "shot", ".csv"),
    "fault": ("faults", "fault", ".json"),
    "profile": ("profiles", "profiles", ".json"),
}


def load_seen_hashes():
    seen = set()
    if os.path.exists(INDEX_FILE):
        with open(INDEX_FILE, "r", encoding="utf-8") as f:
            for line in f:
                h = line.strip()
                if h:
                    seen.add(h)
    return seen


def record_hash(digest):
    os.makedirs(DATA_DIR, exist_ok=True)
    with open(INDEX_FILE, "a", encoding="utf-8") as f:
        f.write(digest + "\n")


SEEN_HASHES = load_seen_hashes()


class ReusableThreadingServer(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


class Handler(BaseHTTPRequestHandler):
    def _send_cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type, X-Espresso-Type, X-Espresso-Name, X-Espresso-Size")
        self.send_header("Access-Control-Expose-Headers", "X-Espresso-Filename")

    def _reply(self, code, text, content_type="text/plain; charset=utf-8", extra_headers=None):
        raw = text.encode("utf-8") if isinstance(text, str) else text
        self.send_response(code)
        self._send_cors()
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(raw)))
        if extra_headers:
            for k, v in extra_headers.items():
                self.send_header(k, v)
        self.end_headers()
        self.wfile.write(raw)

    def do_OPTIONS(self):
        self.send_response(204)
        self._send_cors()
        self.end_headers()

    def do_GET(self):
        shots_dir = os.path.join(DATA_DIR, "shots")
        if self.path == "/health":
            self._reply(200, "OK")
        elif self.path == "/shots/list":
            os.makedirs(shots_dir, exist_ok=True)
            files = [f for f in os.listdir(shots_dir) if f.endswith(".csv")]
            files.sort(key=lambda fn: os.path.getmtime(os.path.join(shots_dir, fn)), reverse=True)
            self._reply(200, json.dumps(files[:10]), "application/json; charset=utf-8")
        elif self.path == "/shots/latest":
            os.makedirs(shots_dir, exist_ok=True)
            files = [f for f in os.listdir(shots_dir) if f.endswith(".csv")]
            if not files:
                self._reply(404, "No shots found")
                return
            latest = max(files, key=lambda fn: os.path.getmtime(os.path.join(shots_dir, fn)))
            with open(os.path.join(shots_dir, latest), "rb") as f:
                data = f.read()
            self._reply(200, data, "text/csv; charset=utf-8", {"X-Espresso-Filename": latest})
        elif self.path.startswith("/shots/"):
            fname = self.path[len("/shots/"):].split("?", 1)[0]
            if not re.fullmatch(r"[A-Za-z0-9._-]+\.csv", fname):
                self._reply(400, "Invalid filename")
                return
            fpath = os.path.join(shots_dir, fname)
            if not os.path.isfile(fpath):
                self._reply(404, "Shot not found")
                return
            with open(fpath, "rb") as f:
                data = f.read()
            self._reply(200, data, "text/csv; charset=utf-8", {"X-Espresso-Filename": fname})
        else:
            self._reply(404, "Not found")

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length", "0"))
        except ValueError:
            self._reply(400, "Invalid Content-Length")
            return
        if length <= 0:
            self._reply(400, "Empty body")
            return

        body = self.rfile.read(length)
        digest = hashlib.sha256(body).hexdigest()
        if digest in SEEN_HASHES:
            self._reply(409, f"Duplicate skipped ({digest[:12]})")
            return

        etype = (self.headers.get("X-Espresso-Type") or "shot").strip().lower()
        subdir, prefix, ext = TYPE_MAP.get(etype, TYPE_MAP["shot"])
        target_dir = os.path.join(DATA_DIR, subdir)
        os.makedirs(target_dir, exist_ok=True)

        ts = int(time.time() * 1000)
        out_path = os.path.join(target_dir, f"{prefix}_{ts}{ext}")
        with open(out_path, "wb") as f:
            f.write(body)

        SEEN_HASHES.add(digest)
        record_hash(digest)
        print(f"[NAS] Saved {out_path} ({len(body)} B, sha256={digest[:12]})", flush=True)
        self._reply(200, f"Saved {subdir}/{os.path.basename(out_path)}")

    def log_message(self, fmt, *args):
        print(f"[HTTP] {self.address_string()} - {fmt % args}", flush=True)


if __name__ == "__main__":
    socket.setdefaulttimeout(10)
    os.makedirs(DATA_DIR, exist_ok=True)
    print(f"[NAS] Listening on 0.0.0.0:{PORT}, storing under {DATA_DIR}", flush=True)
    ReusableThreadingServer(("0.0.0.0", PORT), Handler).serve_forever()
