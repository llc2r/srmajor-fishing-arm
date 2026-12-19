#!/usr/bin/env python3
"""Panthera-HT safe per-joint limit sweep, multi-camera MaixCAM2 monitoring,
and 3D workspace modeling toolkit.

Supports:
  --dry-run (default): simulates the exact 50 Hz trajectory (q_actual = q_cmd),
      computes real Pinocchio FK for link1..link6 + gripper_center_link,
      fetches real snapshots from enabled MaixCAM2 cameras (fail-soft, bypassing
      system HTTP proxy), and writes telemetry.jsonl, keyframes.json,
      workspace_points.ply, and orbit_3d_viewer.html.
  --live: connects to Panthera-HT using the VerifiedPanthera pattern, enforces
      per-tick motor fault and arm.check() limit checks, tracks continuous q_cmd
      with smooth cosine ramps (no snap on reversal), and folds safely on exit
      or SIGINT/SIGTERM.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import datetime as _dt
import html
import json
import math
import os
import signal
import sys
import time
import urllib.request
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence, Tuple

import numpy as np
import pinocchio as pin
import yaml

# ---------------------------------------------------------------------------
# Paths & project imports
# ---------------------------------------------------------------------------
PROJECT_DIR = Path(r"D:\HT\Panthera-Handoff\project")
DEFAULT_SDK_DIR = Path(
    os.environ.get(
        "PANTHERA_TEAM_SDK",
        r"D:\HT\Panthera-Handoff\runtime\Panthera-HT_SDK-Windows\panthera_python",
    )
)
DEFAULT_CONFIG_PATH = Path(r"E:\Panthera3D\cameras.json")
DEFAULT_DATA_ROOT = Path(r"E:\Panthera3D")

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))
if str(DEFAULT_SDK_DIR / "scripts") not in sys.path:
    sys.path.insert(0, str(DEFAULT_SDK_DIR / "scripts"))

import arm as project_arm  # noqa: E402

# ---------------------------------------------------------------------------
# Safety & motion constants
# ---------------------------------------------------------------------------
CONTROL_HZ = 50.0
DT = 1.0 / CONTROL_HZ
MAX_VEL_RAD_S = 0.40
MIN_VEL_RAD_S = 0.05
MIN_SCALE = 0.10
MAX_SCALE = 1.00

# Safe Pinocchio-verified base sweep ranges from q_center (rad)
BASE_SWEEP_RANGES: List[Tuple[float, float]] = [
    (-2.40, 2.40),  # J1
    (0.25, 2.00),   # J2
    (0.65, 3.85),   # J3
    (-1.40, 1.40),  # J4
    (-1.35, 1.35),  # J5
    (-2.45, 2.45),  # J6
]

# Unfold center pose (J1 keeps home[0])
CENTER_J2_TO_J6 = [1.35, 1.45, 0.0, 0.0, 0.0]

LINK_NAMES: List[str] = [
    "link1",
    "link2",
    "link3",
    "link4",
    "link5",
    "link6",
    "gripper_center_link",
]

# Distinct RGB colors for active_joint 0 (unfold/fold) and J1..J6
JOINT_COLORS_RGB: Dict[int, Tuple[int, int, int]] = {
    0: (148, 163, 184),  # Unfold / Fold (slate)
    1: (239, 68, 68),    # J1 (red)
    2: (249, 115, 22),   # J2 (orange)
    3: (234, 179, 8),    # J3 (amber)
    4: (34, 197, 94),    # J4 (green)
    5: (59, 130, 246),   # J5 (blue)
    6: (168, 85, 247),   # J6 (purple)
}

# HTTP opener that strictly bypasses system HTTP/HTTPS proxy settings
NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


class MotorFaultError(RuntimeError):
    """Raised when a hardware motor reports a fault or invalid feedback."""


# ---------------------------------------------------------------------------
# Pinocchio FK helper
# ---------------------------------------------------------------------------
class PinocchioFK:
    def __init__(self, sdk_dir: Path = DEFAULT_SDK_DIR) -> None:
        follower_yaml = sdk_dir / "robot_param" / "Follower.yaml"
        cfg = yaml.safe_load(follower_yaml.read_text(encoding="utf-8"))
        urdf_rel = cfg["urdf"]["file_path"]
        urdf_path = Path(os.path.abspath(follower_yaml.parent / urdf_rel))
        if not urdf_path.exists():
            raise FileNotFoundError(f"URDF not found: {urdf_path}")
        self.urdf_path = urdf_path
        self.model = pin.buildModelFromUrdf(str(urdf_path))
        self.data = self.model.createData()
        self.frame_ids: Dict[str, int] = {}
        for name in LINK_NAMES:
            fid = self.model.getFrameId(name)
            if fid >= len(self.model.frames):
                raise RuntimeError(f"Frame '{name}' not found in URDF {urdf_path}")
            self.frame_ids[name] = fid

    def compute_links_mm(self, q6: Sequence[float]) -> Tuple[List[float], Dict[str, List[float]]]:
        q_arr = np.asarray(q6, dtype=float)
        pin.forwardKinematics(self.model, self.data, q_arr)
        pin.updateFramePlacements(self.model, self.data)
        link_xyz: Dict[str, List[float]] = {}
        for name, fid in self.frame_ids.items():
            t = self.data.oMf[fid].translation
            link_xyz[name] = [
                round(float(t[0]) * 1000.0, 2),
                round(float(t[1]) * 1000.0, 2),
                round(float(t[2]) * 1000.0, 2),
            ]
        return link_xyz["gripper_center_link"], link_xyz


# ---------------------------------------------------------------------------
# Multi-camera MaixCAM2 snapshotter (proxy-free, concurrent, fail-soft)
# ---------------------------------------------------------------------------
class CameraRig:
    def __init__(
        self,
        cameras: List[Dict[str, Any]],
        timeout_s: float = 1.0,
        backoff_s: float = 5.0,
    ) -> None:
        self.enabled_cameras = [c for c in cameras if c.get("enabled")]
        self.timeout_s = timeout_s
        self.backoff_s = backoff_s
        self._backoff_until: Dict[str, float] = {}
        self._executor = concurrent.futures.ThreadPoolExecutor(
            max_workers=max(1, len(self.enabled_cameras) * 2)
        )

    def close(self) -> None:
        self._executor.shutdown(wait=True)

    def _fetch_one(
        self, cam: Dict[str, Any], frames_root: Path, idx: int, stage: str
    ) -> Tuple[str, str]:
        cam_id = str(cam.get("id", "cam"))
        ip = str(cam.get("ip", "")).strip()
        port = int(cam.get("port", 8080))
        if not ip:
            return cam_id, "ERROR: empty ip in cameras.json"
        now = time.monotonic()
        if now < self._backoff_until.get(cam_id, 0.0):
            return cam_id, "ERROR: camera unreachable (cooldown)"
        url = f"http://{ip}:{port}/frame.jpg"
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "Panthera3D/1.0"})
            with NO_PROXY_OPENER.open(req, timeout=self.timeout_s) as resp:
                if resp.status != 200:
                    return cam_id, f"ERROR: HTTP {resp.status}"
                payload = resp.read()
            if len(payload) < 100 or payload[:2] != b"\xff\xd8":
                return cam_id, f"ERROR: invalid JPEG ({len(payload)} bytes)"
            cam_dir = frames_root / cam_id
            cam_dir.mkdir(parents=True, exist_ok=True)
            filename = f"{idx:04d}_{stage}.jpg"
            (cam_dir / filename).write_bytes(payload)
            self._backoff_until.pop(cam_id, None)
            return cam_id, f"frames/{cam_id}/{filename}"
        except Exception as exc:
            self._backoff_until[cam_id] = time.monotonic() + self.backoff_s
            return cam_id, f"ERROR: {type(exc).__name__}: {exc}"

    def submit_capture(
        self, frames_root: Path, idx: int, stage: str
    ) -> List[concurrent.futures.Future]:
        if not self.enabled_cameras:
            return []
        return [
            self._executor.submit(self._fetch_one, cam, frames_root, idx, stage)
            for cam in self.enabled_cameras
        ]

    def resolve_capture(
        self, futures: List[concurrent.futures.Future]
    ) -> Dict[str, str]:
        results: Dict[str, str] = {}
        for fut in futures:
            try:
                cam_id, val = fut.result(timeout=self.timeout_s + 2.0)
                results[cam_id] = val
            except Exception as exc:
                results["unknown"] = f"ERROR: {type(exc).__name__}: {exc}"
        return results


# ---------------------------------------------------------------------------
# Arm interface: LiveArm (VerifiedPanthera) and DryRunArm
# ---------------------------------------------------------------------------
class DryRunArm:
    def __init__(self) -> None:
        self.q7 = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
        self.v7 = [0.0] * 7
        self.sim_time = 0.0

    def get_home6(self) -> List[float]:
        return list(self.q7[:6])

    def get_gripper_pos(self) -> float:
        return self.q7[6]

    def step_command(
        self, q_cmd6: Sequence[float], vel_limit: float, dt: float
    ) -> List[Dict[str, Any]]:
        prev = list(self.q7[:6])
        cmd7 = list(q_cmd6) + [self.q7[6]]
        project_arm.check(cmd7)
        self.sim_time += dt
        for i in range(6):
            self.v7[i] = (cmd7[i] - prev[i]) / dt if dt > 0 else 0.0
            self.q7[i] = float(cmd7[i])
        motors: List[Dict[str, Any]] = []
        for idx in range(7):
            motors.append(
                {
                    "id": idx + 1,
                    "pos": round(self.q7[idx], 6),
                    "vel": round(self.v7[idx], 6),
                    "torque": 0.0,
                    "mode": 0,
                    "fault": 0,
                    "stamp": round(self.sim_time, 4),
                }
            )
        return motors

    def close(self) -> None:
        pass


class LiveArm:
    """VerifiedPanthera wrapper matching D:\\HT\\Panthera-Handoff\\project\\arm.py."""

    def __init__(self, sdk_dir: Path = DEFAULT_SDK_DIR) -> None:
        from Panthera_lib.Panthera import Panthera, detect_livelybot_serial_ports

        ports = detect_livelybot_serial_ports()
        if not ports:
            raise RuntimeError("未识别 VID_CAF1 通信板，未打开串口")

        config = sdk_dir / "robot_param" / "Follower.yaml"
        params = yaml.safe_load(config.read_text(encoding="utf-8"))["robot"]
        if (
            not params["gripper_installed"]
            or params["joint_limits"]["lower"] != project_arm.LO[:6]
            or params["joint_limits"]["upper"] != project_arm.HI[:6]
        ):
            raise RuntimeError("配置变更，请重新核对关节限位和夹爪")

        orig_cwd = os.getcwd()
        os.chdir(sdk_dir / "scripts")
        try:
            class VerifiedPanthera(Panthera):
                def _adapt_serial_ports(self, motor_config):
                    boards = motor_config["robot"]["CANboard"]
                    if (
                        sum(int(b["CANport_num"]) for b in boards.values()) != 1
                        or detect_livelybot_serial_ports() != ports
                    ):
                        raise RuntimeError("端口变化或配置不匹配，取消连接")
                    motor_config["robot"]["Serial_Ports"] = ports[:1]

            self.r = VerifiedPanthera(config_path=str(config))
        finally:
            os.chdir(orig_cwd)

        self.last_stamps: Optional[List[Any]] = None
        init_motors = self._read_checked_initial()
        self.home6 = [m["pos"] for m in init_motors[:6]]
        self.gripper_hold = init_motors[6]["pos"]

    def _poll_states(self) -> List[Any]:
        return list(self.r.get_current_state()) + [self.r.get_current_state_gripper()]

    def _format_and_check_states(self, states: List[Any]) -> List[Dict[str, Any]]:
        if [int(s.ID) for s in states] != list(range(1, 8)):
            raise MotorFaultError(
                f"需要 1-7 号电机和夹爪，实际 ID={[int(s.ID) for s in states]}"
            )
        motors: List[Dict[str, Any]] = []
        q7: List[float] = []
        for s in states:
            fault = int(getattr(s, "fault", 0))
            vel = float(getattr(s, "velocity", 0.0))
            pos = float(getattr(s, "position", 0.0))
            torque = float(getattr(s, "torque", 0.0))
            mode = int(getattr(s, "mode", 0))
            stamp = getattr(s, "time", 0)
            if fault != 0 or not math.isfinite(vel) or not math.isfinite(pos):
                raise MotorFaultError(
                    f"电机 ID={s.ID} 故障或反馈异常 (fault={fault}, pos={pos}, vel={vel})"
                )
            q7.append(pos)
            motors.append(
                {
                    "id": int(s.ID),
                    "pos": round(pos, 6),
                    "vel": round(vel, 6),
                    "torque": round(torque, 6),
                    "mode": mode,
                    "fault": fault,
                    "stamp": float(stamp) if isinstance(stamp, (int, float)) else str(stamp),
                }
            )
        project_arm.check(q7)
        return motors

    def _read_checked_initial(self) -> List[Dict[str, Any]]:
        deadline = time.monotonic() + 0.6
        stale: List[int] = []
        for _ in range(10):
            self.r.send_get_motor_state_cmd()
            time.sleep(0.04)
            states = self._poll_states()
            motors = self._format_and_check_states(states)
            stamps = [m["stamp"] for m in motors]
            if self.last_stamps is None:
                self.last_stamps = stamps
                continue
            stale = [
                m["id"] for m, t in zip(motors, self.last_stamps) if m["stamp"] == t
            ]
            if not stale:
                self.last_stamps = stamps
                return motors
            if time.monotonic() > deadline:
                break
        raise MotorFaultError(f"反馈超时，时间戳未更新的电机 ID={stale}，禁止运动")

    def get_home6(self) -> List[float]:
        return list(self.home6)

    def get_gripper_pos(self) -> float:
        return self.gripper_hold

    def step_command(
        self, q_cmd6: Sequence[float], vel_limit: float, dt: float
    ) -> List[Dict[str, Any]]:
        cmd7 = [float(x) for x in q_cmd6] + [self.gripper_hold]
        project_arm.check(cmd7)
        motor_vel = min(max(vel_limit * 1.25, 0.15), 0.50)
        ok = self.r.Joint_Pos_Vel(cmd7[:6], [motor_vel] * 6, iswait=False)
        if ok is False:
            raise MotorFaultError("SDK 拒绝 Joint_Pos_Vel 指令")
        states = self._poll_states()
        return self._format_and_check_states(states)

    def close(self) -> None:
        pass


# ---------------------------------------------------------------------------
# Sweep math & planning helpers
# ---------------------------------------------------------------------------
def parse_joints_arg(raw: str) -> List[int]:
    joints: List[int] = []
    for part in raw.split(","):
        s = part.strip()
        if not s:
            continue
        j = int(s)
        if j < 1 or j > 6:
            raise ValueError(f"Joint index must be in 1..6, got {j}")
        if j not in joints:
            joints.append(j)
    if not joints:
        raise ValueError("At least one joint must be specified via --joints")
    return joints


def compute_center_pose(home6: Sequence[float]) -> List[float]:
    q_center = [float(home6[0])] + list(CENTER_J2_TO_J6)
    project_arm.check(q_center + [0.0])
    return q_center


def compute_joint_sweep_bounds(
    q_center: Sequence[float], scale: float
) -> List[Tuple[float, float]]:
    bounds: List[Tuple[float, float]] = []
    for j in range(6):
        base_lo, base_hi = BASE_SWEEP_RANGES[j]
        c = float(q_center[j])
        lo = c + scale * (base_lo - c)
        hi = c + scale * (base_hi - c)
        lo = max(base_lo, project_arm.LO[j], min(lo, c))
        hi = min(base_hi, project_arm.HI[j], max(hi, c))
        bounds.append((lo, hi))
    return bounds


# ---------------------------------------------------------------------------
# Artifact writers: PLY point cloud & interactive HTML5 3D viewer
# ---------------------------------------------------------------------------
def write_ply(path: Path, vertices: List[Tuple[float, float, float, int, int, int]]) -> None:
    lines = [
        "ply",
        "format ascii 1.0",
        f"element vertex {len(vertices)}",
        "property float x",
        "property float y",
        "property float z",
        "property uchar red",
        "property uchar green",
        "property uchar blue",
        "end_header",
    ]
    for x, y, z, r, g, b in vertices:
        lines.append(f"{x:.2f} {y:.2f} {z:.2f} {r} {g} {b}")
    path.write_text("\n".join(lines) + "\n", encoding="utf-8")


def build_summary_stats(
    joint_stats: Dict[int, Dict[str, Any]], swept_joints: List[int]
) -> List[Dict[str, Any]]:
    rows: List[Dict[str, Any]] = []
    for j in range(1, 7):
        st = joint_stats[j]
        if st["count"] > 0:
            cmd_min = st["cmd_min"]
            cmd_max = st["cmd_max"]
            act_min = st["act_min"]
            act_max = st["act_max"]
            span_deg = math.degrees(act_max - act_min)
            peak_torque = st["peak_torque"]
            max_gap = st["max_gap"]
        else:
            cmd_min = cmd_max = act_min = act_max = span_deg = peak_torque = max_gap = 0.0
        rows.append(
            {
                "joint": j,
                "swept": j in swept_joints,
                "samples": st["count"],
                "cmd_min_rad": round(cmd_min, 4),
                "cmd_max_rad": round(cmd_max, 4),
                "act_min_rad": round(act_min, 4),
                "act_max_rad": round(act_max, 4),
                "act_min_deg": round(math.degrees(act_min), 1),
                "act_max_deg": round(math.degrees(act_max), 1),
                "span_deg": round(span_deg, 1),
                "peak_torque_nm": round(peak_torque, 3),
                "max_gap_rad": round(max_gap, 4),
                "max_gap_deg": round(math.degrees(max_gap), 2),
            }
        )
    return rows


def write_orbit_html(
    path: Path,
    meta: Dict[str, Any],
    orbits_by_joint: Dict[int, List[List[float]]],
    link_cloud_by_joint: Dict[int, List[List[float]]],
    summary_rows: List[Dict[str, Any]],
    keyframes: List[Dict[str, Any]],
) -> None:
    viewer_data = {
        "meta": meta,
        "colors": {str(k): list(v) for k, v in JOINT_COLORS_RGB.items()},
        "orbits": {str(k): v for k, v in orbits_by_joint.items()},
        "links": {str(k): v for k, v in link_cloud_by_joint.items()},
        "summary": summary_rows,
        "keyframes": keyframes,
    }
    data_json = json.dumps(viewer_data, ensure_ascii=False).replace("</", "<\\/")

    title = html.escape(f"Panthera-HT 3D Workspace & Orbit Viewer ({meta['session_id']})")
    html_doc = f"""<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>{title}</title>
<style>
  :root {{
    --bg: #0b1020;
    --panel: #121a2e;
    --panel-2: #18233d;
    --border: #253454;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, sans-serif;
    background: var(--bg);
    color: var(--text);
    line-height: 1.45;
  }}
  header {{
    padding: 14px 20px;
    background: var(--panel);
    border-bottom: 1px solid var(--border);
    display: flex;
    flex-wrap: wrap;
    justify-content: space-between;
    align-items: center;
    gap: 12px;
  }}
  header h1 {{ margin: 0; font-size: 18px; font-weight: 600; }}
  .meta-pills {{ display: flex; flex-wrap: wrap; gap: 8px; font-size: 12px; }}
  .pill {{
    background: var(--panel-2);
    border: 1px solid var(--border);
    padding: 4px 10px;
    border-radius: 999px;
    color: var(--muted);
  }}
  .pill strong {{ color: var(--text); }}
  main {{
    display: grid;
    grid-template-columns: minmax(0, 1.55fr) minmax(320px, 1fr);
    gap: 16px;
    padding: 16px 20px;
  }}
  @media (max-width: 1080px) {{
    main {{ grid-template-columns: 1fr; }}
  }}
  .card {{
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    overflow: hidden;
  }}
  .card-hd {{
    padding: 10px 14px;
    background: var(--panel-2);
    border-bottom: 1px solid var(--border);
    display: flex;
    justify-content: space-between;
    align-items: center;
    font-size: 13px;
    font-weight: 600;
  }}
  .canvas-wrap {{
    position: relative;
    height: 520px;
    background: radial-gradient(circle at 50% 40%, #16213c 0%, #090e1c 100%);
  }}
  canvas {{ width: 100%; height: 100%; display: block; cursor: grab; }}
  canvas:active {{ cursor: grabbing; }}
  .canvas-hud {{
    position: absolute;
    left: 12px;
    bottom: 12px;
    font-size: 11px;
    color: var(--muted);
    background: rgba(11, 16, 32, 0.78);
    border: 1px solid var(--border);
    padding: 6px 10px;
    border-radius: 6px;
    pointer-events: none;
  }}
  .controls {{
    padding: 10px 14px;
    display: flex;
    flex-wrap: wrap;
    gap: 8px;
    align-items: center;
    border-top: 1px solid var(--border);
    font-size: 12px;
  }}
  .btn {{
    background: var(--panel-2);
    color: var(--text);
    border: 1px solid var(--border);
    padding: 5px 10px;
    border-radius: 6px;
    cursor: pointer;
    font-size: 12px;
  }}
  .btn:hover {{ border-color: var(--accent); }}
  .chip {{
    display: inline-flex;
    align-items: center;
    gap: 5px;
    padding: 4px 8px;
    border-radius: 6px;
    background: var(--panel-2);
    border: 1px solid var(--border);
    cursor: pointer;
    user-select: none;
  }}
  .chip.off {{ opacity: 0.4; }}
  .dot {{ width: 10px; height: 10px; border-radius: 50%; display: inline-block; }}
  table {{
    width: 100%;
    border-collapse: collapse;
    font-size: 12px;
  }}
  th, td {{
    padding: 8px 10px;
    border-bottom: 1px solid var(--border);
    text-align: right;
  }}
  th:first-child, td:first-child {{ text-align: left; }}
  th {{ color: var(--muted); font-weight: 600; background: rgba(24, 35, 61, 0.5); }}
  .kf-detail {{
    padding: 10px 14px;
    font-size: 12px;
    color: var(--muted);
    border-top: 1px solid var(--border);
  }}
  .kf-detail code {{ color: var(--text); }}
  .strip-section {{ padding: 0 20px 24px; }}
  .strip {{
    display: flex;
    gap: 10px;
    overflow-x: auto;
    padding: 12px;
  }}
  .kf-card {{
    flex: 0 0 190px;
    background: var(--panel-2);
    border: 1px solid var(--border);
    border-radius: 8px;
    overflow: hidden;
    cursor: pointer;
    transition: border-color 0.15s;
  }}
  .kf-card.selected {{ border-color: var(--accent); box-shadow: 0 0 0 1px var(--accent); }}
  .kf-thumb {{
    width: 100%;
    height: 112px;
    background: #090e1c;
    display: flex;
    align-items: center;
    justify-content: center;
    color: var(--muted);
    font-size: 11px;
    padding: 6px;
    text-align: center;
    overflow: hidden;
  }}
  .kf-thumb img {{ width: 100%; height: 100%; object-fit: cover; display: block; }}
  .kf-meta {{ padding: 6px 8px; font-size: 11px; }}
  .kf-stage {{ font-weight: 600; color: var(--text); white-space: nowrap; overflow: hidden; text-overflow: ellipsis; }}
  .kf-sub {{ color: var(--muted); }}
</style>
</head>
<body>
<header>
  <h1>Panthera-HT 3D Workspace &amp; Joint Orbit Viewer</h1>
  <div class="meta-pills" id="metaPills"></div>
</header>

<main>
  <section class="card">
    <div class="card-hd">
      <span>Interactive 3D Orbit Canvas (mm)</span>
      <span id="bboxLabel" style="color:var(--muted);font-weight:400;font-size:12px;"></span>
    </div>
    <div class="canvas-wrap">
      <canvas id="canvas3d"></canvas>
      <div class="canvas-hud">Drag: rotate &nbsp;|&nbsp; Wheel: zoom &nbsp;|&nbsp; Click keyframe below to overlay arm pose</div>
    </div>
    <div class="controls" id="controlsBar">
      <button class="btn" id="btnReset">Reset View</button>
      <button class="btn" id="btnLinks">Links Cloud: ON</button>
      <button class="btn" id="btnSpin">Auto-Rotate: OFF</button>
    </div>
  </section>

  <section class="card">
    <div class="card-hd">
      <span>Per-Joint Measured Range, Torque &amp; Tracking Gap</span>
      <span style="color:var(--muted);font-weight:400;font-size:12px;">50 Hz telemetry</span>
    </div>
    <div style="overflow-x:auto;">
      <table>
        <thead>
          <tr>
            <th>Joint</th>
            <th>Measured (rad)</th>
            <th>Measured (deg)</th>
            <th>Span</th>
            <th>Peak |&tau;|</th>
            <th>Max Gap</th>
          </tr>
        </thead>
        <tbody id="summaryBody"></tbody>
      </table>
    </div>
    <div class="kf-detail" id="kfDetail">Select a keyframe below to inspect its 3D pose and joint angles.</div>
  </section>
</main>

<section class="strip-section">
  <div class="card">
    <div class="card-hd">
      <span>Keyframe Camera Thumbnail Strip</span>
      <span id="kfCount" style="color:var(--muted);font-weight:400;font-size:12px;"></span>
    </div>
    <div class="strip" id="kfStrip"></div>
  </div>
</section>

<script>
const DATA = {data_json};
const LINK_ORDER = ["link1","link2","link3","link4","link5","link6","gripper_center_link"];

// Populate meta pills
const pills = [
  ["Mode", DATA.meta.mode],
  ["Session", DATA.meta.session_id],
  ["Vel", DATA.meta.vel + " rad/s"],
  ["Scale", DATA.meta.scale],
  ["Step", DATA.meta.step_deg + " deg"],
  ["Ticks", DATA.meta.total_ticks],
  ["Keyframes", DATA.keyframes.length],
];
document.getElementById("metaPills").innerHTML = pills
  .map(([k, v]) => `<span class="pill">${{k}}: <strong>${{v}}</strong></span>`)
  .join("");

// Populate summary table
const tbody = document.getElementById("summaryBody");
DATA.summary.forEach(r => {{
  const c = DATA.colors[String(r.joint)];
  const tr = document.createElement("tr");
  tr.innerHTML = `
    <td><span class="dot" style="background:rgb(${{c.join(",")}})"></span> J${{r.joint}}${{r.swept ? "" : " (idle)"}}</td>
    <td>[${{r.act_min_rad.toFixed(2)}}, ${{r.act_max_rad.toFixed(2)}}]</td>
    <td>[${{r.act_min_deg.toFixed(1)}}&deg;, ${{r.act_max_deg.toFixed(1)}}&deg;]</td>
    <td>${{r.span_deg.toFixed(1)}}&deg;</td>
    <td>${{r.peak_torque_nm.toFixed(2)}} Nm</td>
    <td>${{r.max_gap_deg.toFixed(2)}}&deg;</td>`;
  tbody.appendChild(tr);
}});

// Visibility state & joint toggle chips
const visibleJoints = {{ "0": true, "1": true, "2": true, "3": true, "4": true, "5": true, "6": true }};
let showLinks = true;
let autoSpin = false;
let selectedKfIdx = DATA.keyframes.length ? 0 : -1;

const controlsBar = document.getElementById("controlsBar");
["0","1","2","3","4","5","6"].forEach(k => {{
  const chip = document.createElement("span");
  chip.className = "chip";
  const c = DATA.colors[k];
  chip.innerHTML = `<span class="dot" style="background:rgb(${{c.join(",")}})"></span>${{k === "0" ? "Fold/Unfold" : "J" + k}}`;
  chip.onclick = () => {{
    visibleJoints[k] = !visibleJoints[k];
    chip.classList.toggle("off", !visibleJoints[k]);
    render();
  }};
  controlsBar.appendChild(chip);
}});

// Compute bounding box & center
let minX=Infinity, maxX=-Infinity, minY=Infinity, maxY=-Infinity, minZ=Infinity, maxZ=-Infinity;
Object.values(DATA.orbits).forEach(pts => pts.forEach(([x,y,z]) => {{
  if (x<minX) minX=x; if (x>maxX) maxX=x;
  if (y<minY) minY=y; if (y>maxY) maxY=y;
  if (z<minZ) minZ=z; if (z>maxZ) maxZ=z;
}}));
if (!isFinite(minX)) {{ minX=-300; maxX=300; minY=-300; maxY=300; minZ=0; maxZ=600; }}
document.getElementById("bboxLabel").textContent =
  `X:[${{minX.toFixed(0)}},${{maxX.toFixed(0)}}] Y:[${{minY.toFixed(0)}},${{maxY.toFixed(0)}}] Z:[${{minZ.toFixed(0)}},${{maxZ.toFixed(0)}}] mm`;

const center = [(minX+maxX)/2, (minY+maxY)/2, Math.max(0, (minZ+maxZ)/2)];
const span = Math.max(maxX-minX, maxY-minY, maxZ-minZ, 400);

// 3D Camera state
let yaw = -0.75, pitch = 0.42, zoom = 1.0;
const canvas = document.getElementById("canvas3d");
const ctx = canvas.getContext("2d");

function resize() {{
  const dpr = window.devicePixelRatio || 1;
  canvas.width = canvas.clientWidth * dpr;
  canvas.height = canvas.clientHeight * dpr;
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  render();
}}
window.addEventListener("resize", resize);

function project(x, y, z) {{
  const dx = x - center[0];
  const dy = y - center[1];
  const dz = z - center[2];
  const cy = Math.cos(yaw), sy = Math.sin(yaw);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  // Rotate around Z (yaw), then X (pitch)
  const rx = dx * cy - dy * sy;
  const ry = dx * sy + dy * cy;
  const rz = dz;
  const py = ry * cp - rz * sp;
  const pz = ry * sp + rz * cp;
  const dist = span * 2.2;
  const scale = (Math.min(canvas.clientWidth, canvas.clientHeight) * 0.85 * zoom) / Math.max(120, dist - py);
  return [
    canvas.clientWidth / 2 + rx * scale,
    canvas.clientHeight / 2 - pz * scale,
    py
  ];
}}

function drawLine3D(a, b, color, width=1.5) {{
  const p1 = project(a[0], a[1], a[2]);
  const p2 = project(b[0], b[1], b[2]);
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  ctx.beginPath();
  ctx.moveTo(p1[0], p1[1]);
  ctx.lineTo(p2[0], p2[1]);
  ctx.stroke();
}}

function render() {{
  const w = canvas.clientWidth, h = canvas.clientHeight;
  ctx.clearRect(0, 0, w, h);

  // Floor grid on Z=0
  const gStep = 100, gMax = 600;
  for (let v = -gMax; v <= gMax; v += gStep) {{
    drawLine3D([v, -gMax, 0], [v, gMax, 0], "rgba(148,163,184,0.12)", 1);
    drawLine3D([-gMax, v, 0], [gMax, v, 0], "rgba(148,163,184,0.12)", 1);
  }}

  // Coordinate axes (300 mm)
  drawLine3D([0,0,0], [300,0,0], "#ef4444", 2.2);
  drawLine3D([0,0,0], [0,300,0], "#22c55e", 2.2);
  drawLine3D([0,0,0], [0,0,300], "#3b82f6", 2.2);
  [["X",[320,0,0],"#ef4444"],["Y",[0,320,0],"#22c55e"],["Z",[0,0,320],"#3b82f6"]].forEach(([lbl,pt,col]) => {{
    const p = project(pt[0], pt[1], pt[2]);
    ctx.fillStyle = col;
    ctx.font = "bold 12px sans-serif";
    ctx.fillText(lbl, p[0], p[1]);
  }});

  // Link point cloud (faint)
  if (showLinks) {{
    Object.entries(DATA.links).forEach(([k, pts]) => {{
      if (!visibleJoints[k]) return;
      const c = DATA.colors[k];
      ctx.fillStyle = `rgba(${{c[0]}},${{c[1]}},${{c[2]}},0.28)`;
      for (let i = 0; i < pts.length; i++) {{
        const p = project(pts[i][0], pts[i][1], pts[i][2]);
        ctx.fillRect(p[0]-1, p[1]-1, 2, 2);
      }}
    }});
  }}

  // Gripper orbits per joint
  Object.entries(DATA.orbits).forEach(([k, pts]) => {{
    if (!visibleJoints[k] || pts.length < 2) return;
    const c = DATA.colors[k];
    ctx.strokeStyle = `rgba(${{c[0]}},${{c[1]}},${{c[2]}},0.92)`;
    ctx.lineWidth = k === "0" ? 1.2 : 2.1;
    ctx.beginPath();
    for (let i = 0; i < pts.length; i++) {{
      const p = project(pts[i][0], pts[i][1], pts[i][2]);
      if (i === 0) ctx.moveTo(p[0], p[1]);
      else ctx.lineTo(p[0], p[1]);
    }}
    ctx.stroke();
  }});

  // Selected keyframe arm skeleton overlay
  if (selectedKfIdx >= 0 && selectedKfIdx < DATA.keyframes.length) {{
    const kf = DATA.keyframes[selectedKfIdx];
    const pts = [[0,0,0]];
    LINK_ORDER.forEach(name => {{
      if (kf.link_xyz_mm && kf.link_xyz_mm[name]) pts.push(kf.link_xyz_mm[name]);
    }});
    for (let i = 0; i < pts.length - 1; i++) {{
      drawLine3D(pts[i], pts[i+1], "#f8fafc", 3.0);
    }}
    pts.forEach((pt, idx) => {{
      const p = project(pt[0], pt[1], pt[2]);
      ctx.fillStyle = idx === pts.length - 1 ? "#38bdf8" : "#f8fafc";
      ctx.beginPath();
      ctx.arc(p[0], p[1], idx === pts.length - 1 ? 5 : 3.5, 0, Math.PI * 2);
      ctx.fill();
    }});
  }}
}}

// Mouse / wheel interactions
let dragging = false, lastX = 0, lastY = 0;
canvas.addEventListener("mousedown", e => {{ dragging = true; lastX = e.clientX; lastY = e.clientY; }});
window.addEventListener("mouseup", () => dragging = false);
window.addEventListener("mousemove", e => {{
  if (!dragging) return;
  yaw += (e.clientX - lastX) * 0.008;
  pitch = Math.max(-1.45, Math.min(1.45, pitch + (e.clientY - lastY) * 0.008));
  lastX = e.clientX; lastY = e.clientY;
  render();
}});
canvas.addEventListener("wheel", e => {{
  e.preventDefault();
  zoom = Math.max(0.35, Math.min(4.0, zoom * (e.deltaY > 0 ? 0.9 : 1.1)));
  render();
}}, {{ passive: false }});

document.getElementById("btnReset").onclick = () => {{ yaw = -0.75; pitch = 0.42; zoom = 1.0; render(); }};
document.getElementById("btnLinks").onclick = e => {{
  showLinks = !showLinks;
  e.target.textContent = "Links Cloud: " + (showLinks ? "ON" : "OFF");
  render();
}};
document.getElementById("btnSpin").onclick = e => {{
  autoSpin = !autoSpin;
  e.target.textContent = "Auto-Rotate: " + (autoSpin ? "ON" : "OFF");
}};
function tick() {{
  if (autoSpin && !dragging) {{ yaw += 0.006; render(); }}
  requestAnimationFrame(tick);
}}
requestAnimationFrame(tick);

// Keyframe strip
const strip = document.getElementById("kfStrip");
document.getElementById("kfCount").textContent = `${{DATA.keyframes.length}} keyframes`;

function selectKeyframe(i) {{
  selectedKfIdx = i;
  document.querySelectorAll(".kf-card").forEach((el, idx) => el.classList.toggle("selected", idx === i));
  const kf = DATA.keyframes[i];
  if (!kf) return;
  const qStr = kf.q_actual.map(v => v.toFixed(3)).join(", ");
  const xyz = kf.gripper_xyz_mm.map(v => v.toFixed(1)).join(", ");
  const imgEntries = Object.entries(kf.images || {{}})
    .map(([cid, val]) => `${{cid}}: <code>${{val}}</code>`).join(" &nbsp;|&nbsp; ");
  document.getElementById("kfDetail").innerHTML =
    `<strong>KF #${{kf.idx}} (${{kf.stage}}, t=${{kf.elapsed.toFixed(2)}}s)</strong><br/>` +
    `q_actual (rad): <code>[${{qStr}}]</code><br/>` +
    `gripper_xyz (mm): <code>[${{xyz}}]</code><br/>` +
    (imgEntries ? `cameras: ${{imgEntries}}` : "cameras: none enabled");
  render();
}}

DATA.keyframes.forEach((kf, i) => {{
  const card = document.createElement("div");
  card.className = "kf-card" + (i === selectedKfIdx ? " selected" : "");
  const imgs = Object.entries(kf.images || {{}});
  const firstOk = imgs.find(([_, v]) => typeof v === "string" && !v.startsWith("ERROR:"));
  const thumbHtml = firstOk
    ? `<img src="${{firstOk[1]}}" alt="${{kf.stage}}" loading="lazy" />`
    : `<span>${{imgs.length ? imgs[0][0] + ": offline" : "No camera"}}</span>`;
  card.innerHTML = `
    <div class="kf-thumb">${{thumbHtml}}</div>
    <div class="kf-meta">
      <div class="kf-stage">#${{kf.idx}} ${{kf.stage}}</div>
      <div class="kf-sub">t=${{kf.elapsed.toFixed(1)}}s | J${{kf.active_joint}}</div>
    </div>`;
  card.onclick = () => selectKeyframe(i);
  strip.appendChild(card);
}});

if (selectedKfIdx >= 0) selectKeyframe(selectedKfIdx);
resize();
</script>
</body>
</html>
"""
    path.write_text(html_doc, encoding="utf-8")


# ---------------------------------------------------------------------------
# Main sweep runner
# ---------------------------------------------------------------------------
def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Panthera-HT safe per-joint limit sweep, MaixCAM2 capture, and 3D workspace modeler."
    )
    mode = p.add_mutually_exclusive_group()
    mode.add_argument(
        "--dry-run",
        action="store_true",
        help="Simulate exact 50 Hz trajectory with real Pinocchio FK and camera snapshots (default).",
    )
    mode.add_argument(
        "--live",
        action="store_true",
        help="Connect to physical Panthera-HT arm and execute safe per-joint sweep.",
    )
    p.add_argument(
        "--joints",
        default="1,2,3,4,5,6",
        help='Comma-separated joint indices to sweep (1..6), default "1,2,3,4,5,6".',
    )
    p.add_argument(
        "--vel",
        type=float,
        default=0.25,
        help="Peak cosine velocity in rad/s (default 0.25, hard-capped at <= 0.40).",
    )
    p.add_argument(
        "--scale",
        type=float,
        default=0.85,
        help="Scale factor around q_center within safe base ranges, clamped [0.1, 1.0] (default 0.85).",
    )
    p.add_argument(
        "--step-deg",
        type=float,
        default=15.0,
        help="Keyframe camera snapshot interval in degrees (default 15.0).",
    )
    p.add_argument(
        "--config",
        type=Path,
        default=DEFAULT_CONFIG_PATH,
        help=f"Path to cameras.json (default {DEFAULT_CONFIG_PATH}).",
    )
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    live_mode = bool(args.live)

    # Validate & clamp parameters
    swept_joints = parse_joints_arg(args.joints)
    vel = min(max(float(args.vel), MIN_VEL_RAD_S), MAX_VEL_RAD_S)
    if float(args.vel) > MAX_VEL_RAD_S:
        print(f"[WARN] --vel {args.vel} exceeds hard cap; clamped to {vel:.2f} rad/s")
    scale = min(max(float(args.scale), MIN_SCALE), MAX_SCALE)
    step_deg = max(1.0, float(args.step_deg))
    step_rad = math.radians(step_deg)

    # Load camera config
    if args.config.exists():
        cam_cfg = json.loads(args.config.read_text(encoding="utf-8"))
    else:
        print(f"[WARN] Config not found: {args.config}; proceeding without cameras.")
        cam_cfg = {"data_root": str(DEFAULT_DATA_ROOT), "cameras": []}

    data_root = (args.config.resolve().parent / (cam_cfg.get("data_root") or DEFAULT_DATA_ROOT)).resolve()
    session_id = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    session_dir = data_root / "sessions" / session_id
    frames_dir = session_dir / "frames"
    session_dir.mkdir(parents=True, exist_ok=True)
    frames_dir.mkdir(parents=True, exist_ok=True)

    telemetry_path = session_dir / "telemetry.jsonl"
    keyframes_path = session_dir / "keyframes.json"
    ply_path = session_dir / "workspace_points.ply"
    html_path = session_dir / "orbit_3d_viewer.html"

    print(
        f"[Panthera3D] mode={'LIVE' if live_mode else 'DRY-RUN'} "
        f"joints={swept_joints} vel={vel:.2f} rad/s scale={scale:.2f} step_deg={step_deg:.1f}"
    )
    print(f"[Panthera3D] session_dir={session_dir}")

    # Initialize Pinocchio FK and camera rig
    fk = PinocchioFK()
    cam_rig = CameraRig(cam_cfg.get("cameras", []), timeout_s=1.0, backoff_s=5.0)
    print(
        f"[Panthera3D] URDF={fk.urdf_path.name} | enabled_cameras="
        f"{[c['id'] for c in cam_rig.enabled_cameras]}"
    )

    # Initialize robot arm
    robot: Any = LiveArm() if live_mode else DryRunArm()
    home6 = robot.get_home6()
    q_center = compute_center_pose(home6)
    sweep_bounds = compute_joint_sweep_bounds(q_center, scale)

    # CRITICAL: continuous commanded state q_cmd (never jump back to q_actual)
    q_cmd = list(home6)

    # Signal handling for graceful fold on SIGINT / SIGTERM
    stop_requested = False
    sig_count = 0

    def _handle_signal(signum: int, _frame: Any) -> None:
        nonlocal stop_requested, sig_count
        sig_count += 1
        stop_requested = True
        print(f"\n[SIGNAL] Received signal {signum}; requesting safe fold...")
        if sig_count >= 2:
            raise KeyboardInterrupt("Forced exit on second interrupt")

    prev_sigint = signal.signal(signal.SIGINT, _handle_signal)
    prev_sigterm = (
        signal.signal(signal.SIGTERM, _handle_signal)
        if hasattr(signal, "SIGTERM")
        else None
    )

    # Telemetry & modeling accumulators
    tick_idx = 0
    keyframes: List[Dict[str, Any]] = []
    pending_kf_futures: List[Tuple[int, List[concurrent.futures.Future]]] = []
    last_kf_q: Optional[List[float]] = None
    ply_vertices: List[Tuple[float, float, float, int, int, int]] = []
    orbits_raw: Dict[int, List[List[float]]] = {j: [] for j in range(7)}
    links_raw: Dict[int, List[List[float]]] = {j: [] for j in range(7)}
    joint_stats: Dict[int, Dict[str, Any]] = {
        j: {
            "count": 0,
            "cmd_min": float("inf"),
            "cmd_max": float("-inf"),
            "act_min": float("inf"),
            "act_max": float("-inf"),
            "peak_torque": 0.0,
            "max_gap": 0.0,
        }
        for j in range(1, 7)
    }

    t_start_wall = time.monotonic()
    fault_aborted = False
    telemetry_file = telemetry_path.open("w", encoding="utf-8")

    def record_keyframe(
        elapsed: float,
        stage: str,
        active_joint: int,
        q_actual6: List[float],
        gripper_xyz_mm: List[float],
        link_xyz_mm: Dict[str, List[float]],
    ) -> None:
        nonlocal last_kf_q
        kf_idx = len(keyframes)
        futs = cam_rig.submit_capture(frames_dir, kf_idx, stage)
        keyframes.append(
            {
                "idx": kf_idx,
                "elapsed": round(elapsed, 4),
                "stage": stage,
                "active_joint": active_joint,
                "q_cmd": [round(v, 5) for v in q_cmd],
                "q_actual": [round(v, 5) for v in q_actual6],
                "gripper_xyz_mm": gripper_xyz_mm,
                "link_xyz_mm": link_xyz_mm,
                "images": {},
            }
        )
        pending_kf_futures.append((kf_idx, futs))
        last_kf_q = list(q_cmd)

    def execute_ramp(
        target6: Sequence[float],
        stage: str,
        active_joint: int,
        allow_interrupt: bool = True,
    ) -> None:
        nonlocal tick_idx, q_cmd
        q_start = list(q_cmd)
        q_target = [float(x) for x in target6]
        max_delta = max(abs(a - b) for a, b in zip(q_target, q_start))
        if max_delta < 1e-6:
            return

        # Peak velocity of cosine ramp 0.5*(1 - cos(pi*u)) is (pi/2) * max_delta / T
        duration_s = max(0.5, (math.pi / 2.0) * max_delta / vel)
        n_steps = max(1, int(math.ceil(duration_s * CONTROL_HZ)))

        for step in range(1, n_steps + 1):
            if allow_interrupt and stop_requested:
                break
            tick_wall_start = time.monotonic()
            u = step / n_steps
            s = 0.5 * (1.0 - math.cos(math.pi * u))
            q_cmd = [q_start[i] + s * (q_target[i] - q_start[i]) for i in range(6)]

            motors = robot.step_command(q_cmd, vel, DT)
            q_actual6 = [float(m["pos"]) for m in motors[:6]]
            tick_idx += 1
            elapsed = (
                time.monotonic() - t_start_wall
                if live_mode
                else round(tick_idx * DT, 4)
            )

            gripper_xyz_mm, link_xyz_mm = fk.compute_links_mm(q_actual6)

            # Write 50 Hz telemetry record
            rec = {
                "elapsed": round(elapsed, 4),
                "stage": stage,
                "active_joint": active_joint,
                "cmd": [round(v, 6) for v in q_cmd],
                "motors": motors,
                "gripper_xyz_mm": gripper_xyz_mm,
                "link_xyz_mm": link_xyz_mm,
            }
            telemetry_file.write(json.dumps(rec, ensure_ascii=False) + "\n")

            # Accumulate per-joint statistics
            for j_idx in range(6):
                st = joint_stats[j_idx + 1]
                st["count"] += 1
                c_val = q_cmd[j_idx]
                a_val = q_actual6[j_idx]
                tq = abs(float(motors[j_idx]["torque"]))
                gap = abs(c_val - a_val)
                if c_val < st["cmd_min"]:
                    st["cmd_min"] = c_val
                if c_val > st["cmd_max"]:
                    st["cmd_max"] = c_val
                if a_val < st["act_min"]:
                    st["act_min"] = a_val
                if a_val > st["act_max"]:
                    st["act_max"] = a_val
                if tq > st["peak_torque"]:
                    st["peak_torque"] = tq
                if gap > st["max_gap"]:
                    st["max_gap"] = gap

            # Accumulate PLY vertices & HTML orbit points
            r, g, b = JOINT_COLORS_RGB.get(active_joint, (200, 200, 200))
            for lname in LINK_NAMES:
                px, py, pz = link_xyz_mm[lname]
                ply_vertices.append((px, py, pz, r, g, b))
            orbits_raw[active_joint].append(gripper_xyz_mm)
            if tick_idx % 8 == 0:
                for lname in LINK_NAMES[:-1]:
                    links_raw[active_joint].append(link_xyz_mm[lname])

            # Keyframe snapshot check (first tick, every step_deg, or stage endpoint)
            need_kf = False
            if last_kf_q is None or step == n_steps:
                need_kf = True
            else:
                delta_kf = max(abs(q_cmd[i] - last_kf_q[i]) for i in range(6))
                if delta_kf >= step_rad:
                    need_kf = True

            if need_kf:
                record_keyframe(
                    elapsed, stage, active_joint, q_actual6, gripper_xyz_mm, link_xyz_mm
                )

            if live_mode:
                rem = DT - (time.monotonic() - tick_wall_start)
                if rem > 0:
                    time.sleep(rem)

    def safe_fold() -> None:
        """Smoothly fold from current q_cmd -> q_center -> Stage 1 (J2,J4..6) -> Stage 2 (J3->home)."""
        print("[Panthera3D] Folding smoothly to home pose...")
        if abs(q_cmd[1] - home6[1]) < 0.05 and max(abs(q_cmd[i] - home6[i]) for i in (0, 3, 4, 5)) < 0.05:
            execute_ramp(home6, "fold_j3", 0, allow_interrupt=False)
            return
        execute_ramp(q_center, "fold_center", 0, allow_interrupt=False)
        # Stage 1: J2 -> home[1], J4..6 -> home[3:6] (keep J1=home[0], J3=1.45)
        q_fold_stage1 = [
            home6[0],
            home6[1],
            q_center[2],
            home6[3],
            home6[4],
            home6[5],
        ]
        execute_ramp(q_fold_stage1, "fold_j2_456", 0, allow_interrupt=False)
        # Stage 2: J3 -> home[2]
        execute_ramp(home6, "fold_j3", 0, allow_interrupt=False)

    try:
        # Unfold Stage 1: J3 home -> 1.45
        q_unfold1 = list(home6)
        q_unfold1[2] = q_center[2]
        print("[Panthera3D] Unfold Stage 1 (J3 -> 1.45 rad)")
        execute_ramp(q_unfold1, "unfold_j3", 0)

        # Unfold Stage 2: J2 -> 1.35, J4..6 -> 0.0
        if not stop_requested:
            print("[Panthera3D] Unfold Stage 2 (J2 -> 1.35, J4..6 -> 0.0)")
            execute_ramp(q_center, "unfold_center", 0)

        # Per-joint sweep: center -> lo -> hi -> center
        for j in swept_joints:
            if stop_requested:
                break
            lo, hi = sweep_bounds[j - 1]
            print(
                f"[Panthera3D] Sweeping J{j}: center={q_center[j-1]:.3f} -> "
                f"lo={lo:.3f} -> hi={hi:.3f} -> center"
            )
            q_lo = list(q_center)
            q_lo[j - 1] = lo
            execute_ramp(q_lo, f"j{j}_to_lo", j)
            if stop_requested:
                break

            q_hi = list(q_center)
            q_hi[j - 1] = hi
            execute_ramp(q_hi, f"j{j}_to_hi", j)
            if stop_requested:
                break

            execute_ramp(q_center, f"j{j}_to_center", j)

    except MotorFaultError as exc:
        fault_aborted = True
        print(f"[ERROR] Hardware safety abort: {exc}", file=sys.stderr)
    except KeyboardInterrupt:
        print("\n[WARN] Interrupted; proceeding to safe fold...", file=sys.stderr)
    except Exception as exc:
        print(f"[ERROR] Sweep error: {type(exc).__name__}: {exc}", file=sys.stderr)
    finally:
        if not fault_aborted:
            try:
                safe_fold()
            except Exception as fold_exc:
                print(
                    f"[ERROR] Safe fold failed: {type(fold_exc).__name__}: {fold_exc}",
                    file=sys.stderr,
                )
        telemetry_file.close()
        for kf_idx, futs in pending_kf_futures:
            keyframes[kf_idx]["images"] = cam_rig.resolve_capture(futs)
        cam_rig.close()
        robot.close()
        signal.signal(signal.SIGINT, prev_sigint)
        if prev_sigterm is not None:
            signal.signal(signal.SIGTERM, prev_sigterm)

    # Write keyframes.json
    keyframes_path.write_text(
        json.dumps(keyframes, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    # Write workspace_points.ply
    write_ply(ply_path, ply_vertices)

    # Downsample orbits/links for responsive HTML5 Canvas rendering
    def downsample(pts: List[List[float]], max_pts: int) -> List[List[float]]:
        if len(pts) <= max_pts:
            return pts
        stride = max(1, len(pts) // max_pts)
        out = pts[::stride]
        if out[-1] != pts[-1]:
            out.append(pts[-1])
        return out

    orbits_html = {j: downsample(pts, 450) for j, pts in orbits_raw.items()}
    links_html = {j: downsample(pts, 600) for j, pts in links_raw.items()}
    summary_rows = build_summary_stats(joint_stats, swept_joints)

    meta = {
        "session_id": session_id,
        "mode": "live" if live_mode else "dry-run",
        "joints": swept_joints,
        "vel": vel,
        "scale": scale,
        "step_deg": step_deg,
        "total_ticks": tick_idx,
        "ply_vertices": len(ply_vertices),
        "fault_aborted": fault_aborted,
    }
    write_orbit_html(html_path, meta, orbits_html, links_html, summary_rows, keyframes)

    print(f"[Panthera3D] Done! Ticks={tick_idx}, Keyframes={len(keyframes)}, PLY vertices={len(ply_vertices)}")
    print(f"  telemetry : {telemetry_path}")
    print(f"  keyframes : {keyframes_path}")
    print(f"  ply       : {ply_path}")
    print(f"  viewer    : {html_path}")
    return 1 if fault_aborted else 0


if __name__ == "__main__":
    raise SystemExit(main())
