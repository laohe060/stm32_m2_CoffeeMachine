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
import os
import time
from http.server import BaseHTTPRequestHandler, HTTPServer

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


class Handler(BaseHTTPRequestHandler):
    def _reply(self, code, text):
        raw = text.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.send_header("Content-Length", str(len(raw)))
        self.end_headers()
        self.wfile.write(raw)

    def do_GET(self):
        if self.path == "/health":
            self._reply(200, "OK")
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
    os.makedirs(DATA_DIR, exist_ok=True)
    print(f"[NAS] Listening on 0.0.0.0:{PORT}, storing under {DATA_DIR}", flush=True)
    HTTPServer(("0.0.0.0", PORT), Handler).serve_forever()
