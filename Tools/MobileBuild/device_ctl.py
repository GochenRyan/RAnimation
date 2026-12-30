#!/usr/bin/env python3
"""
CLI client to drive a live SkeletalAnimMobile instance (iPhone or Windows) through file_server.py.

Examples:
  python Tools/MobileBuild/device_ctl.py status
  python Tools/MobileBuild/device_ctl.py state
  python Tools/MobileBuild/device_ctl.py screenshot --name stairs.png
  python Tools/MobileBuild/device_ctl.py input --move-y 1.0 --frames 60
  python Tools/MobileBuild/device_ctl.py station 0
  python Tools/MobileBuild/device_ctl.py level level/tier_arena.level.json
"""

from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import time
import urllib.error
import urllib.request


def detect_lan_ip() -> str:
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect(("192.168.0.1", 80))
            ip = s.getsockname()[0]
            if ip and not ip.startswith(("127.", "198.18.", "198.19.")):
                return ip
    except OSError:
        pass
    return "127.0.0.1"


_NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def http_json(url: str, method: str = "GET", body: dict | None = None, timeout: float = 5.0, token: str = "") -> tuple[int, dict]:
    data = json.dumps(body).encode("utf-8") if body is not None else None
    headers = {"Content-Type": "application/json"} if data is not None else {}
    if token:
        headers["X-Auth-Token"] = token
    req = urllib.request.Request(url, data=data, headers=headers, method=method)
    try:
        with _NO_PROXY_OPENER.open(req, timeout=timeout) as resp:
            raw = resp.read().decode("utf-8")
            return resp.status, (json.loads(raw) if raw.strip() else {})
    except urllib.error.HTTPError as e:
        raw = e.read().decode("utf-8", errors="replace")
        try:
            return e.code, json.loads(raw)
        except Exception:
            return e.code, {"error": raw}
    except (urllib.error.URLError, TimeoutError, OSError) as e:
        raise RuntimeError(f"cannot reach {url}: {e}") from e


def run_command(server: str, payload: dict, timeout_sec: float, token: str = "") -> dict:
    code, res = http_json(f"{server}/control/enqueue", method="POST", body=payload, token=token)
    if code != 200 or "id" not in res:
        raise RuntimeError(f"enqueue failed ({code}): {res}")
    cid = res["id"]
    deadline = time.time() + timeout_sec
    while time.time() < deadline:
        rc, rep = http_json(f"{server}/control/report/{cid}", token=token)
        if rc == 200:
            return rep
        time.sleep(0.15)
    raise TimeoutError(f"Timed out waiting for device report for command #{cid} ({payload.get('cmd')})")


def main():
    parser = argparse.ArgumentParser(description="Remote control live SkeletalAnimMobile device")
    parser.add_argument("--server", default=f"http://{detect_lan_ip()}:8765", help="Local file_server.py URL")
    parser.add_argument("--token", default=os.environ.get("RANIM_FILE_SERVER_TOKEN", ""), help="Optional X-Auth-Token (or RANIM_FILE_SERVER_TOKEN)")
    parser.add_argument("--timeout", type=float, default=15.0)
    sub = parser.add_subparsers(dest="action", required=True)

    sub.add_parser("status")
    sub.add_parser("state")

    p_shot = sub.add_parser("screenshot")
    p_shot.add_argument("--name", default="device_shot.png")
    p_shot.add_argument("--no-ui", action="store_true")

    p_lvl = sub.add_parser("level")
    p_lvl.add_argument("path")

    p_st = sub.add_parser("station")
    p_st.add_argument("index", type=int)

    p_in = sub.add_parser("input")
    p_in.add_argument("--move-x", type=float, default=0.0)
    p_in.add_argument("--move-y", type=float, default=0.0)
    p_in.add_argument("--stick-x", type=float, default=None)
    p_in.add_argument("--stick-y", type=float, default=None)
    p_in.add_argument("--run", action="store_true")
    p_in.add_argument("--sprint", action="store_true")
    p_in.add_argument("--crouch", action="store_true")
    p_in.add_argument("--aim", action="store_true")
    p_in.add_argument("--jump", action="store_true")
    p_in.add_argument("--interact", action="store_true")
    p_in.add_argument("--orbit-dx", type=float, default=0.0)
    p_in.add_argument("--orbit-dy", type=float, default=0.0)
    p_in.add_argument("--zoom", type=float, default=0.0)
    p_in.add_argument("--frames", type=int, default=45)
    p_in.add_argument("--capture-name", default="")
    p_in.add_argument("--capture-at", type=int, default=-1)

    p_ui = sub.add_parser("ui")
    p_ui.add_argument("--drawer", type=int, default=-1)
    p_ui.add_argument("--tab", type=int, default=-1)
    p_ui.add_argument("--res-scale", type=float, default=-1.0)
    p_ui.add_argument("--ik", type=int, default=-1)
    p_ui.add_argument("--foot-ik", type=int, default=-1)
    p_ui.add_argument("--limits", type=int, default=-1)
    p_ui.add_argument("--limits-focused", type=int, default=-1)
    p_ui.add_argument("--skeleton", type=int, default=-1)
    p_ui.add_argument("--wireframe", type=int, default=-1)
    p_ui.add_argument("--stair-ramps", type=int, default=-1)
    p_ui.add_argument("--tier-mode", type=int, default=-1)

    args = parser.parse_args()
    server = args.server.rstrip("/")
    token = args.token

    if args.action == "status":
        code, st = http_json(f"{server}/control/status", token=token)
        print(json.dumps(st, indent=2, ensure_ascii=False))
        if code != 200:
            sys.exit(1)
        return

    if args.action == "state":
        rep = run_command(server, {"cmd": "state"}, args.timeout, token=token)
    elif args.action == "screenshot":
        rep = run_command(server, {"cmd": "screenshot", "name": args.name, "includeUi": not args.no_ui}, args.timeout, token=token)
    elif args.action == "level":
        rep = run_command(server, {"cmd": "load_level", "path": args.path}, args.timeout, token=token)
    elif args.action == "station":
        rep = run_command(server, {"cmd": "teleport_station", "index": args.index}, args.timeout, token=token)
    elif args.action == "input":
        payload = {
            "cmd": "input",
            "moveX": args.move_x,
            "moveY": args.move_y,
            "run": args.run,
            "sprint": args.sprint,
            "crouch": args.crouch,
            "aim": args.aim,
            "jump": args.jump,
            "interact": args.interact,
            "orbitDx": args.orbit_dx,
            "orbitDy": args.orbit_dy,
            "zoom": args.zoom,
            "frames": args.frames,
            "captureName": args.capture_name,
            "captureAtFrame": args.capture_at,
        }
        if args.stick_x is not None or args.stick_y is not None:
            payload["stickX"] = args.stick_x or 0.0
            payload["stickY"] = args.stick_y or 0.0
        rep = run_command(server, payload, max(args.timeout, args.frames / 20.0 + 10.0), token=token)
    elif args.action == "ui":
        rep = run_command(
            server,
            {
                "cmd": "ui",
                "drawer": args.drawer,
                "tab": args.tab,
                "resScale": args.res_scale,
                "ik": args.ik,
                "footIk": args.foot_ik,
                "limits": args.limits,
                "limitsFocused": args.limits_focused,
                "skeleton": args.skeleton,
                "wireframe": args.wireframe,
                "stairRamps": args.stair_ramps,
                "tierMode": args.tier_mode,
            },
            args.timeout,
            token=token,
        )
    else:
        raise ValueError(args.action)

    print(json.dumps(rep, indent=2, ensure_ascii=False))
    if not rep.get("ok", False):
        sys.exit(1)


if __name__ == "__main__":
    main()
