#!/usr/bin/env python3
"""
Lightweight bidirectional HTTP File Server + Live Remote Automation Bridge for SkeletalAnimMobile.

Asset & Upload Endpoints:
  GET  /health                 -> {"status":"ok"}
  GET  /manifest.json          -> serves _MobileBundle/manifest.json
  GET  /files/<logical_path>   -> serves cooked assets & SPIR-V shaders from _MobileBundle/
  PUT  /uploads/<rel_path>     -> saves Ghost & Replay files / PNG screenshots uploaded from iPhone

Remote Device Automation Bridge Endpoints (PC <-> live iPhone):
  POST /control/enqueue        -> PC enqueues a JSON command {"cmd":"...", ...}; returns {"id": N}
  GET  /control/next           -> iPhone polls for next command (204 if none, 200 with JSON command)
  PUT  /control/report/<id>    -> iPhone reports JSON result for command <id>
  GET  /control/report/<id>    -> PC fetches result (202 pending, 200 done)
  GET  /control/status         -> PC inspects iPhone bridge heartbeat & queue depth

Usage:
  python Tools/MobileBuild/file_server.py --bundle _MobileBundle --uploads Replays/mobile --port 8765
"""

from __future__ import annotations

import argparse
import collections
import hmac
import http.server
import json
import os
import pathlib
import socket
import socketserver
import tempfile
import threading
import time
import urllib.parse

MAX_BODY_BYTES = 64 * 1024 * 1024  # 64 MiB safety cap for LAN uploads/control payloads


def detect_lan_ip() -> str:
    for dest in ("192.168.0.1", "10.0.0.1", "8.8.8.8"):
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
                s.connect((dest, 80))
                ip = s.getsockname()[0]
                if not ip.startswith("198.18.") and not ip.startswith("127."):
                    return ip
        except Exception:
            continue
    return "127.0.0.1"


def safe_resolve(root: pathlib.Path, rel_url_path: str) -> pathlib.Path | None:
    try:
        rel = urllib.parse.unquote(rel_url_path).lstrip("/")
        if "\x00" in rel:
            return None
        candidate = (root / rel).resolve()
        candidate.relative_to(root.resolve())
        return candidate
    except (ValueError, OSError):
        return None


MAX_CONTROL_QUEUE = 256


class ControlBroker:
    def __init__(self):
        self._lock = threading.Lock()
        self._next_id = 1
        self._queue: collections.deque[dict] = collections.deque()
        self._reports: dict[int, dict] = {}
        self._last_poll_ts = 0.0
        self._last_client = ""

    def enqueue(self, payload: dict) -> int:
        with self._lock:
            cid = self._next_id
            self._next_id += 1
            item = dict(payload)
            item["id"] = cid
            if len(self._queue) >= MAX_CONTROL_QUEUE:
                self._queue.popleft()
            self._queue.append(item)
            return cid

    def poll_next(self, client_ip: str) -> dict | None:
        with self._lock:
            self._last_poll_ts = time.time()
            self._last_client = client_ip
            if not self._queue:
                return None
            return self._queue.popleft()

    def submit_report(self, cid: int, report: dict):
        with self._lock:
            self._last_poll_ts = time.time()
            self._reports[cid] = report
            # Keep memory bounded
            if len(self._reports) > 256:
                oldest = sorted(self._reports.keys())[:64]
                for k in oldest:
                    self._reports.pop(k, None)

    def get_report(self, cid: int) -> dict | None:
        with self._lock:
            return self._reports.get(cid)

    def status(self) -> dict:
        with self._lock:
            now = time.time()
            age = (now - self._last_poll_ts) if self._last_poll_ts > 0 else -1.0
            return {
                "connected": (0.0 <= age < 5.0),
                "lastHeartbeatAgeSec": round(age, 2) if age >= 0 else None,
                "clientIp": self._last_client,
                "pendingCommands": len(self._queue),
                "reportsStored": len(self._reports),
            }


def make_handler(bundle_root: pathlib.Path, uploads_root: pathlib.Path, broker: ControlBroker, auth_token: str = ""):
    uploads_root_resolved = uploads_root.resolve()

    class MobileFileServerHandler(http.server.BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def setup(self):
            super().setup()
            # Prevent stale HTTP/1.1 Keep-Alive connections (e.g. locked iPhone) from leaking worker threads.
            self.connection.settimeout(15.0)

        def log_message(self, format: str, *args):
            # Suppress noisy 5Hz polling logs; keep asset/upload/control command logs visible.
            msg = format % args
            if "/control/next" in msg or "/control/status" in msg or "/control/report/" in msg:
                return
            super().log_message(format, *args)

        def _check_auth(self) -> bool:
            if not auth_token:
                return True
            hdr = self.headers.get("X-Auth-Token", "")
            auth = self.headers.get("Authorization", "")
            if hmac.compare_digest(hdr, auth_token) or hmac.compare_digest(auth, f"Bearer {auth_token}"):
                return True
            self._send_json(401, {"error": "unauthorized"})
            return False

        def _read_body(self) -> bytes | None:
            raw_len = self.headers.get("Content-Length", "0")
            try:
                length = int(raw_len)
            except ValueError:
                self._send_json(400, {"error": f"invalid Content-Length: {raw_len}"})
                return None
            if length < 0 or length > MAX_BODY_BYTES:
                self._send_json(413, {"error": f"payload size {length} exceeds limit {MAX_BODY_BYTES}"})
                return None
            return self.rfile.read(length) if length > 0 else b""

        def _send_no_content(self):
            # RFC 9110 §8.6: 204 No Content MUST NOT include Content-Length or Content-Type.
            self.send_response(204)
            self.send_header("Cache-Control", "no-store")
            self.end_headers()

        def _send_bytes(self, code: int, data: bytes, content_type: str = "application/octet-stream"):
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            if data:
                self.wfile.write(data)

        def _send_json(self, code: int, obj: dict):
            self._send_bytes(code, (json.dumps(obj, ensure_ascii=False) + "\n").encode("utf-8"), "application/json")

        def do_GET(self):
            parsed = urllib.parse.urlsplit(self.path)
            path = parsed.path

            if path == "/health":
                self._send_json(200, {"status": "ok"})
                return

            if not self._check_auth():
                return

            if path == "/control/status":
                self._send_json(200, broker.status())
                return

            if path == "/control/next":
                cmd = broker.poll_next(self.client_address[0])
                if cmd is None:
                    self._send_no_content()
                else:
                    print(f"[CTRL -> DEVICE] #{cmd['id']} {cmd.get('cmd')}", flush=True)
                    self._send_json(200, cmd)
                return

            if path.startswith("/control/report/"):
                try:
                    cid = int(path[len("/control/report/") :])
                except ValueError:
                    self._send_json(400, {"error": "invalid command id"})
                    return
                rep = broker.get_report(cid)
                if rep is None:
                    self._send_json(202, {"pending": True, "id": cid})
                else:
                    self._send_json(200, rep)
                return

            if path == "/manifest.json":
                manifest = bundle_root / "manifest.json"
                if not manifest.is_file():
                    self._send_bytes(404, b"manifest.json not found; run MobileAssetCooker first\n", "text/plain")
                    return
                self._send_bytes(200, manifest.read_bytes(), "application/json")
                return

            if path.startswith("/files/"):
                rel = path[len("/files/") :]
                target = safe_resolve(bundle_root, rel)
                if target is None or not target.is_file():
                    self._send_bytes(404, f"Not found: {rel}\n".encode("utf-8"), "text/plain")
                    return
                ctype = "application/json" if target.suffix == ".json" else "application/octet-stream"
                self._send_bytes(200, target.read_bytes(), ctype)
                return

            self._send_bytes(404, b"Unknown endpoint\n", "text/plain")

        def do_POST(self):
            if not self._check_auth():
                return
            parsed = urllib.parse.urlsplit(self.path)
            if parsed.path != "/control/enqueue":
                self._send_bytes(404, b"Unknown POST endpoint\n", "text/plain")
                return
            body = self._read_body()
            if body is None:
                return
            try:
                payload = json.loads((body or b"{}").decode("utf-8"))
                if not isinstance(payload, dict) or not payload.get("cmd"):
                    raise ValueError("missing 'cmd'")
            except Exception as e:
                self._send_json(400, {"error": str(e)})
                return
            cid = broker.enqueue(payload)
            self._send_json(200, {"id": cid})

        def do_PUT(self):
            if not self._check_auth():
                return
            parsed = urllib.parse.urlsplit(self.path)
            path = parsed.path
            body = self._read_body()
            if body is None:
                return

            if path.startswith("/control/report/"):
                try:
                    cid = int(path[len("/control/report/") :])
                    rep = json.loads(body.decode("utf-8")) if body else {}
                    if not isinstance(rep, dict):
                        raise ValueError("report JSON body must be an object")
                except Exception as e:
                    self._send_json(400, {"error": str(e)})
                    return
                broker.submit_report(cid, rep)
                print(f"[CTRL <- DEVICE] #{cid} ok={rep.get('ok')}", flush=True)
                self._send_json(200, {"ok": True})
                return

            if not path.startswith("/uploads/"):
                self._send_bytes(404, b"PUT only allowed under /uploads/<rel_path> or /control/report/<id>\n", "text/plain")
                return

            rel = path[len("/uploads/") :]
            target = safe_resolve(uploads_root, rel)
            if target is None or target == uploads_root_resolved or target.is_dir():
                self._send_bytes(400, b"Invalid upload file path\n", "text/plain")
                return

            target.parent.mkdir(parents=True, exist_ok=True)
            # Atomic write via temp file in destination directory + os.replace so readers never see partial files.
            fd, tmp_name = tempfile.mkstemp(prefix=".upload_", dir=str(target.parent))
            try:
                with os.fdopen(fd, "wb") as f:
                    f.write(body)
                os.replace(tmp_name, target)
            except Exception as e:
                try:
                    os.unlink(tmp_name)
                except OSError:
                    pass
                self._send_json(500, {"error": str(e)})
                return
            print(f"[UPLOAD] {rel} ({len(body)} bytes) -> {target}", flush=True)
            self._send_bytes(200, b'{"ok":true}\n', "application/json")

    return MobileFileServerHandler


class ReusableTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    parser = argparse.ArgumentParser(description="RAnimation Mobile bidirectional HTTP File Server + Control Bridge")
    parser.add_argument("--bundle", default="_MobileBundle", help="Cooked MobileBundle directory")
    parser.add_argument("--uploads", default="Replays/mobile", help="Destination directory for uploaded replays/PNGs")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address")
    parser.add_argument("--port", type=int, default=8765, help="HTTP port")
    parser.add_argument(
        "--token",
        default=os.environ.get("RANIM_FILE_SERVER_TOKEN", ""),
        help="Optional shared secret token for X-Auth-Token / Bearer (supported by device_ctl.py; C++ runtime client does not send auth headers yet)",
    )
    args = parser.parse_args()

    bundle_root = pathlib.Path(args.bundle).resolve()
    uploads_root = pathlib.Path(args.uploads).resolve()
    uploads_root.mkdir(parents=True, exist_ok=True)

    lan_ip = detect_lan_ip()
    broker = ControlBroker()
    handler = make_handler(bundle_root, uploads_root, broker, auth_token=args.token)
    with ReusableTCPServer((args.host, args.port), handler) as httpd:
        print("===============================================================")
        print(" RAnimation Mobile File Server + Live Device Control Bridge")
        print(f"   Bundle  : {bundle_root}")
        print(f"   Uploads : {uploads_root}")
        print(f"   LAN URL : http://{lan_ip}:{args.port}")
        print(f"   Auth    : {'Token enabled' if args.token else 'Open on LAN (dev mode; pass --token to restrict)'}")
        print("   Tip     : Ensure Windows Firewall allows Private TCP port", args.port)
        print("===============================================================", flush=True)
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\nFile Server stopped.")


if __name__ == "__main__":
    main()
