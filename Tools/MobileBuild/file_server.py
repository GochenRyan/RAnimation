#!/usr/bin/env python3
"""
Lightweight bidirectional HTTP File Server for SkeletalAnimMobile.

Endpoints:
  GET  /manifest.json          -> serves _MobileBundle/manifest.json (auto-refreshed if missing)
  GET  /files/<logical_path>   -> serves cooked assets & SPIR-V shaders from _MobileBundle/
  PUT  /uploads/<rel_path>     -> saves Ghost & Replay files / PNGs / reports uploaded from iPhone into Replays/mobile/

Usage:
  python Tools/MobileBuild/file_server.py --bundle _MobileBundle --uploads Replays/mobile --port 18080
"""

from __future__ import annotations

import argparse
import http.server
import os
import pathlib
import socket
import socketserver
import urllib.parse


def detect_lan_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("8.8.8.8", 80))
            return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"


def safe_resolve(root: pathlib.Path, rel_url_path: str) -> pathlib.Path | None:
    rel = urllib.parse.unquote(rel_url_path).lstrip("/")
    candidate = (root / rel).resolve()
    try:
        candidate.relative_to(root.resolve())
        return candidate
    except ValueError:
        return None


def make_handler(bundle_root: pathlib.Path, uploads_root: pathlib.Path):
    class MobileFileServerHandler(http.server.BaseHTTPRequestHandler):
        protocol_version = "HTTP/1.1"

        def _send_bytes(self, code: int, data: bytes, content_type: str = "application/octet-stream"):
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            if data:
                self.wfile.write(data)

        def do_GET(self):
            parsed = urllib.parse.urlsplit(self.path)
            path = parsed.path

            if path == "/health":
                self._send_bytes(200, b'{"status":"ok"}\n', "application/json")
                return

            if path == "/manifest.json":
                manifest = bundle_root / "manifest.json"
                if not manifest.is_file():
                    self._send_bytes(404, b"manifest.json not found; run MobileAssetCooker first\n", "text/plain")
                    return
                data = manifest.read_bytes()
                self._send_bytes(200, data, "application/json")
                return

            if path.startswith("/files/"):
                rel = path[len("/files/") :]
                target = safe_resolve(bundle_root, rel)
                if target is None or not target.is_file():
                    self._send_bytes(404, f"Not found: {rel}\n".encode("utf-8"), "text/plain")
                    return
                ctype = "application/json" if target.suffix == ".json" else "application/octet-stream"
                data = target.read_bytes()
                self._send_bytes(200, data, ctype)
                return

            self._send_bytes(404, b"Unknown endpoint\n", "text/plain")

        def do_PUT(self):
            parsed = urllib.parse.urlsplit(self.path)
            path = parsed.path
            if not path.startswith("/uploads/"):
                self._send_bytes(404, b"PUT only allowed under /uploads/<rel_path>\n", "text/plain")
                return

            rel = path[len("/uploads/") :]
            target = safe_resolve(uploads_root, rel)
            if target is None:
                self._send_bytes(400, b"Invalid upload path\n", "text/plain")
                return

            length = int(self.headers.get("Content-Length", "0"))
            body = self.rfile.read(length) if length > 0 else b""
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(body)
            print(f"[UPLOAD] {rel} ({len(body)} bytes) -> {target}", flush=True)
            self._send_bytes(200, b'{"ok":true}\n', "application/json")

    return MobileFileServerHandler


class ReusableTCPServer(socketserver.ThreadingMixIn, socketserver.TCPServer):
    allow_reuse_address = True
    daemon_threads = True


def main():
    parser = argparse.ArgumentParser(description="RAnimation Mobile bidirectional HTTP File Server")
    parser.add_argument("--bundle", default="_MobileBundle", help="Cooked MobileBundle directory")
    parser.add_argument("--uploads", default="Replays/mobile", help="Destination directory for uploaded replays/PNGs")
    parser.add_argument("--host", default="0.0.0.0", help="Bind address")
    parser.add_argument("--port", type=int, default=18080, help="HTTP port")
    args = parser.parse_args()

    bundle_root = pathlib.Path(args.bundle).resolve()
    uploads_root = pathlib.Path(args.uploads).resolve()
    uploads_root.mkdir(parents=True, exist_ok=True)

    lan_ip = detect_lan_ip()
    handler = make_handler(bundle_root, uploads_root)
    with ReusableTCPServer((args.host, args.port), handler) as httpd:
        print("===============================================================")
        print(" RAnimation Mobile File Server (GET assets + PUT replays)")
        print(f"   Bundle  : {bundle_root}")
        print(f"   Uploads : {uploads_root}")
        print(f"   LAN URL : http://{lan_ip}:{args.port}")
        print("   Tip     : Ensure Windows Firewall allows Private TCP port", args.port)
        print("===============================================================", flush=True)
        try:
            httpd.serve_forever()
        except KeyboardInterrupt:
            print("\nFile Server stopped.")


if __name__ == "__main__":
    main()
