#!/usr/bin/env python3
"""Health-check and deployment helper for Sipeed MaixCAM2 HTTP servers.

Reads E:\\Panthera3D\\cameras.json, checks /health on all enabled cameras
(strictly bypassing system HTTP/HTTPS proxy), and optionally deploys
E:\\Panthera3D\\cam_server_maix.py via SCP + SSH setsid.
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

DEFAULT_CONFIG = Path(r"E:\Panthera3D\cameras.json")
DEFAULT_SERVER_SCRIPT = Path(r"E:\Panthera3D\cam_server_maix.py")
DEFAULT_SSH_USER = "root"
DEFAULT_REMOTE_PATH = "/root/cam_server_maix.py"

NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def check_health(ip: str, port: int, timeout_s: float = 2.0) -> Tuple[bool, str]:
    if not ip:
        return False, "empty ip"
    url = f"http://{ip}:{port}/health"
    try:
        req = urllib.request.Request(url, headers={"User-Agent": "Panthera3D-Deploy/1.0"})
        with NO_PROXY_OPENER.open(req, timeout=timeout_s) as resp:
            body = resp.read().decode("utf-8", errors="replace").strip()
            if resp.status != 200:
                return False, f"HTTP {resp.status}: {body}"
            try:
                data = json.loads(body)
                if data.get("ok"):
                    return True, f"ok seq={data.get('seq')} {data.get('w')}x{data.get('h')}"
                return False, f"unexpected JSON: {body}"
            except json.JSONDecodeError:
                return False, f"non-JSON response: {body[:120]}"
    except Exception as exc:
        return False, f"{type(exc).__name__}: {exc}"


def deploy_camera(
    cam: Dict[str, Any],
    server_script: Path,
    ssh_user: str,
    remote_path: str,
    timeout_s: float,
) -> Tuple[bool, str]:
    ip = str(cam.get("ip", "")).strip()
    port = int(cam.get("port", 8080))
    if not ip:
        return False, "empty ip"
    if not server_script.exists():
        return False, f"server script not found: {server_script}"

    ssh_opts = [
        "-o",
        "StrictHostKeyChecking=no",
        "-o",
        "ConnectTimeout=6",
    ]
    target = f"{ssh_user}@{ip}"

    # 1. SCP cam_server_maix.py to device
    scp_cmd = ["scp", *ssh_opts, str(server_script), f"{target}:{remote_path}"]
    print(f"  [SCP] {' '.join(scp_cmd)}")
    scp_res = subprocess.run(scp_cmd, capture_output=True, text=True)
    if scp_res.returncode != 0:
        err = (scp_res.stderr or scp_res.stdout).strip()
        return False, f"scp failed (rc={scp_res.returncode}): {err}"

    # 2. Restart server detached via setsid
    remote_cmd = (
        f"pkill -f '{remote_path}' >/dev/null 2>&1 || true; "
        f"sleep 0.4; "
        f"setsid python3 '{remote_path}' >/tmp/cam_server_maix.log 2>&1 < /dev/null &"
    )
    ssh_cmd = ["ssh", *ssh_opts, target, remote_cmd]
    print(f"  [SSH] Starting {remote_path} via setsid on {target}...")
    ssh_res = subprocess.run(ssh_cmd, capture_output=True, text=True)
    if ssh_res.returncode != 0:
        err = (ssh_res.stderr or ssh_res.stdout).strip()
        return False, f"ssh start failed (rc={ssh_res.returncode}): {err}"

    # 3. Wait briefly and verify /health
    for _ in range(6):
        time.sleep(0.8)
        ok, info = check_health(ip, port, timeout_s=timeout_s)
        if ok:
            return True, f"deployed & healthy ({info})"
    ok, info = check_health(ip, port, timeout_s=timeout_s)
    return ok, f"deployed but health check failed ({info})"


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Check /health and deploy cam_server_maix.py to enabled MaixCAM2 cameras."
    )
    p.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG,
        help=f"Path to cameras.json (default {DEFAULT_CONFIG}).",
    )
    p.add_argument(
        "--deploy",
        action="store_true",
        help="SCP cam_server_maix.py and start it via setsid on each enabled camera.",
    )
    p.add_argument(
        "--server-script",
        type=Path,
        default=DEFAULT_SERVER_SCRIPT,
        help=f"Local MaixCAM2 server script (default {DEFAULT_SERVER_SCRIPT}).",
    )
    p.add_argument(
        "--user",
        default=DEFAULT_SSH_USER,
        help=f"SSH username for --deploy (default {DEFAULT_SSH_USER}).",
    )
    p.add_argument(
        "--remote-path",
        default=DEFAULT_REMOTE_PATH,
        help=f"Remote script destination (default {DEFAULT_REMOTE_PATH}).",
    )
    p.add_argument(
        "--timeout",
        type=float,
        default=2.0,
        help="HTTP /health timeout in seconds (default 2.0).",
    )
    return p


def main(argv: Optional[List[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    if not args.config.exists():
        print(f"[ERROR] Config file not found: {args.config}", file=sys.stderr)
        return 2

    cfg = json.loads(args.config.read_text(encoding="utf-8"))
    cameras: List[Dict[str, Any]] = cfg.get("cameras", [])
    enabled = [c for c in cameras if c.get("enabled")]
    disabled = [c for c in cameras if not c.get("enabled")]

    print(
        f"[deploy_cams] config={args.config} | enabled={len(enabled)} | disabled={len(disabled)}"
    )
    if disabled:
        print(
            "  disabled (skipped): "
            + ", ".join(f"{c.get('id')}({c.get('ip') or 'no-ip'})" for c in disabled)
        )
    if not enabled:
        print("[WARN] No enabled cameras in cameras.json.")
        return 0

    all_ok = True
    for cam in enabled:
        cid = cam.get("id", "cam")
        name = cam.get("name", "")
        ip = str(cam.get("ip", "")).strip()
        port = int(cam.get("port", 8080))
        if args.deploy:
            print(f"[{cid}] Deploying to {ip}:{port} ({name})...")
            ok, msg = deploy_camera(
                cam, args.server_script, args.user, args.remote_path, args.timeout
            )
        else:
            ok, msg = check_health(ip, port, timeout_s=args.timeout)
        status = "OK" if ok else "FAIL"
        print(f"  [{status}] {cid} ({ip}:{port}) {name} -> {msg}")
        if not ok:
            all_ok = False

    return 0 if all_ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
