#!/usr/bin/env python3
"""Panthera-HT Real-Time 3D Digital Twin, Dual MaixCAM2 & Safe Motion Dashboard.

Supports:
  - Live mode (default): connects via VerifiedPanthera (exact same VID_CAF1 /
    Follower.yaml verification as arm.py). Starts locked in read-only polling
    at ~15-20 Hz; once explicitly unlocked in the UI, provides gated,
    Pinocchio-guarded 50 Hz cosine-ramped motion control + gripper + drop-proof
    shutdown fold.
  - Offline mode (--offline): simulates the exact 50 Hz cosine-ramped motion
    engine & Pinocchio FK/collision pre-checks without opening any serial port.
  - Proxy-free MaixCAM2 MJPEG & JPEG forwarding + synchronized multi-camera snapshot.
"""

from __future__ import annotations

import argparse
import collections
import concurrent.futures
import datetime as _dt
import gc
import json
import math
import os
import signal
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any, Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np
import pinocchio as pin
import yaml

# ---------------------------------------------------------------------------
# Paths & constants
# ---------------------------------------------------------------------------
PROJECT_DIR = Path(__file__).resolve().parent.parent / "Panthera-Handoff-project"
DEFAULT_SDK_DIR = Path(
    os.environ.get(
        "PANTHERA_TEAM_SDK",
        r"D:\HT\Panthera-Handoff\runtime\Panthera-HT_SDK-Windows\panthera_python",
    )
)
DEFAULT_DATA_ROOT = Path(__file__).resolve().parent
DEFAULT_CONFIG_PATH = DEFAULT_DATA_ROOT / "cameras.json"

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))
if str(DEFAULT_SDK_DIR / "scripts") not in sys.path:
    sys.path.insert(0, str(DEFAULT_SDK_DIR / "scripts"))

import arm as project_arm  # noqa: E402

ALL_LINK_NAMES: List[str] = [
    "base_link",
    "link1",
    "link2",
    "link3",
    "link4",
    "link5",
    "link6",
    "gripper_center_link",
    "gripper_L_link",
    "gripper_R_link",
]

MOTOR_NAMES: List[str] = ["J1", "J2", "J3", "J4", "J5", "J6", "Gripper"]

JOINT_COLORS_RGB: Dict[str, List[int]] = {
    "1": [239, 68, 68],    # J1 red
    "2": [249, 115, 22],   # J2 orange
    "3": [234, 179, 8],    # J3 amber
    "4": [34, 197, 94],    # J4 green
    "5": [59, 130, 246],   # J5 blue
    "6": [168, 85, 247],   # J6 purple
}

DEFAULT_MAX_TORQUE: List[float] = [21.0, 36.0, 36.0, 21.0, 10.0, 10.0, 5.0]

# Safe motion engine constants
CONTROL_HZ: float = 50.0
CONTROL_DT: float = 1.0 / CONTROL_HZ
DEFAULT_VEL_CAP: float = 0.15
MIN_VEL_CAP: float = 0.05
MAX_VEL_CAP: float = 1.25
CENTER_J2_TO_J6: List[float] = [1.35, 1.45, 0.0, 0.0, 0.0]
DEFAULT_HOME6: List[float] = [-1.55, 0.0, 0.0, -0.01, -0.04, 0.03]
FOLDED_J3_THRESHOLD: float = 0.35
POST_FOLD_HOLD_TICKS: int = int(round(0.5 * CONTROL_HZ))

# Verified gripper parameters (matching project/grip.py)
GRIPPER_OPEN_POS: float = 0.80
GRIPPER_CLOSE_POS: float = 0.04
GRIPPER_SPEED: float = 0.25
GRIPPER_TORQUE: float = 0.20
GRIPPER_MIN_POS: float = 0.0
GRIPPER_MAX_POS: float = 1.60
GRIPPER_MIN_TORQUE: float = 0.10
GRIPPER_MAX_TORQUE: float = 1.20

# Pinocchio real-time collision & tabletop clearance thresholds
PRECHECK_SAMPLES: int = 10
PRECHECK_MIN_GAP_MM: float = 8.0
PRECHECK_MIN_Z_MM: float = 55.0

# Strictly bypass Windows system HTTP/HTTPS proxy for LAN MaixCAM2 cameras
NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


# ---------------------------------------------------------------------------
# Pinocchio FK, gravity dynamics & collision/min-Z guard engine
# ---------------------------------------------------------------------------
class PinocchioEngine:
    def __init__(self, sdk_dir: Path = DEFAULT_SDK_DIR) -> None:
        follower_yaml = sdk_dir / "robot_param" / "Follower.yaml"
        cfg = yaml.safe_load(follower_yaml.read_text(encoding="utf-8"))
        urdf_rel = cfg["urdf"]["file_path"]
        urdf_path = Path(os.path.abspath(follower_yaml.parent / urdf_rel))
        if not urdf_path.exists():
            raise FileNotFoundError(f"URDF not found: {urdf_path}")

        self.urdf_path = urdf_path
        self.max_torque: List[float] = [
            float(v) for v in cfg.get("robot", {}).get("max_torque", DEFAULT_MAX_TORQUE[:6])
        ] + [5.0]
        self.model = pin.buildModelFromUrdf(str(urdf_path))
        self.data = self.model.createData()
        self._lock = threading.Lock()

        self.frame_ids: Dict[str, int] = {}
        for name in ALL_LINK_NAMES:
            fid = self.model.getFrameId(name)
            if fid >= len(self.model.frames):
                raise RuntimeError(f"Frame '{name}' not found in URDF {urdf_path}")
            self.frame_ids[name] = fid

        # Build & cache Pinocchio collision model + non-adjacent pairs + STL convex hulls
        package_dirs = [
            str(urdf_path.parent.parent.parent),
            str(urdf_path.parent.parent),
            str(sdk_dir),
        ]
        self.geom_model = pin.buildGeomFromUrdf(
            self.model,
            str(urdf_path),
            pin.GeometryType.COLLISION,
            package_dirs=package_dirs,
        )
        for i in range(len(self.geom_model.geometryObjects)):
            for j in range(i + 1, len(self.geom_model.geometryObjects)):
                j1 = self.geom_model.geometryObjects[i].parentJoint
                j2 = self.geom_model.geometryObjects[j].parentJoint
                if abs(j1 - j2) > 1:
                    self.geom_model.addCollisionPair(pin.CollisionPair(i, j))

        self.col_data = self.model.createData()
        self.geom_data = self.geom_model.createData()
        self._col_lock = threading.Lock()

        self.hull_verts: Dict[int, np.ndarray] = {}
        for idx, go in enumerate(self.geom_model.geometryObjects):
            if go.parentJoint >= 2 and hasattr(go.geometry, "vertices"):
                verts = np.asarray(go.geometry.vertices(), dtype=float)
                if len(verts) >= 4:
                    try:
                        from scipy.spatial import ConvexHull

                        hull = ConvexHull(verts)
                        self.hull_verts[idx] = np.ascontiguousarray(
                            verts[hull.vertices], dtype=float
                        )
                    except Exception:
                        self.hull_verts[idx] = np.ascontiguousarray(verts, dtype=float)

    def check_trajectory(
        self,
        q_start: Sequence[float],
        q_target: Sequence[float],
        samples: int = PRECHECK_SAMPLES,
        min_gap_mm: float = PRECHECK_MIN_GAP_MM,
        min_z_mm: float = PRECHECK_MIN_Z_MM,
        base_only_pairs: bool = False,
    ) -> Tuple[bool, Optional[str], Dict[str, Any]]:
        """Sample trajectory q_start -> q_target and verify limits, collision gap & min-Z."""
        q0 = np.asarray([float(v) for v in q_start[:6]], dtype=float)
        q1 = np.asarray([float(v) for v in q_target[:6]], dtype=float)
        n_samples = max(1, int(samples))

        worst_gap_mm = float("inf")
        worst_z_mm = float("inf")
        worst_pair = ""
        worst_z_link = ""

        # Fast-fail joint-limit check on target endpoint before expensive Pinocchio sampling
        try:
            project_arm.check([float(v) for v in q1] + [0.0])
        except ValueError:
            for ji in range(6):
                lo, hi = project_arm.LO[ji], project_arm.HI[ji]
                if not (lo <= float(q1[ji]) <= hi):
                    return (
                        False,
                        f"关节 J{ji + 1} 目标角度超限（{math.degrees(float(q1[ji])):.1f}°，"
                        f"允许 {math.degrees(lo):.1f}° ~ {math.degrees(hi):.1f}°）",
                        {},
                    )
            return False, "关节目标位置超限或数据无效", {}

        for k in range(n_samples):
            u = (k + 1) / float(n_samples)
            qa = q0 + u * (q1 - q0)

            # 1. Hard joint-limit validation via project_arm.check()
            try:
                project_arm.check([float(v) for v in qa] + [0.0])
            except ValueError:
                for ji in range(6):
                    lo, hi = project_arm.LO[ji], project_arm.HI[ji]
                    if not (lo <= float(qa[ji]) <= hi):
                        return (
                            False,
                            f"关节 J{ji + 1} 目标角度超限（{math.degrees(float(qa[ji])):.1f}°，"
                            f"允许 {math.degrees(lo):.1f}° ~ {math.degrees(hi):.1f}°）",
                            {},
                        )
                return False, "关节目标位置超限或数据无效", {}

            # 2. Pinocchio non-adjacent collision gap & convex-hull min-Z check
            with self._col_lock:
                pin.computeDistances(
                    self.model, self.col_data, self.geom_model, self.geom_data, qa
                )
                for cp, dr in zip(
                    self.geom_model.collisionPairs, self.geom_data.distanceResults
                ):
                    g1 = self.geom_model.geometryObjects[cp.first]
                    g2 = self.geom_model.geometryObjects[cp.second]
                    if base_only_pairs and (g1.parentJoint != 0 and g2.parentJoint != 0):
                        continue
                    gap_mm = float(dr.min_distance) * 1000.0
                    if gap_mm < worst_gap_mm:
                        worst_gap_mm = gap_mm
                        worst_pair = f"{g1.name} <-> {g2.name}"
                    if gap_mm < min_gap_mm:
                        return (
                            False,
                            f"Pinocchio 碰撞预检拦截：{g1.name} 与 {g2.name} 最小间隙 "
                            f"{gap_mm:.1f} mm（安全阈值 ≥ {min_gap_mm:.1f} mm）",
                            {"min_gap_mm": round(gap_mm, 2)},
                        )

                for idx, pts in self.hull_verts.items():
                    M = self.geom_data.oMg[idx]
                    zs = M.rotation[2, :] @ pts.T + M.translation[2]
                    lz_mm = float(np.min(zs)) * 1000.0
                    if lz_mm < worst_z_mm:
                        worst_z_mm = lz_mm
                        worst_z_link = self.geom_model.geometryObjects[idx].name
                    if lz_mm < min_z_mm:
                        lname = self.geom_model.geometryObjects[idx].name
                        return (
                            False,
                            f"Pinocchio 桌面高度预检拦截：{lname} 最低高度 "
                            f"{lz_mm:.1f} mm（安全阈值 ≥ {min_z_mm:.1f} mm）",
                            {"min_z_mm": round(lz_mm, 2)},
                        )

        return (
            True,
            None,
            {
                "min_gap_mm": round(worst_gap_mm, 2) if math.isfinite(worst_gap_mm) else None,
                "min_z_mm": round(worst_z_mm, 2) if math.isfinite(worst_z_mm) else None,
                "worst_pair": worst_pair,
                "worst_z_link": worst_z_link,
            },
        )

    def compute(
        self, q6: Sequence[float]
    ) -> Tuple[
        Dict[str, List[float]],
        List[float],
        List[float],
        Dict[str, List[float]],
        List[float],
    ]:
        q_arr = np.asarray([float(v) for v in q6[:6]], dtype=float)
        with self._lock:
            pin.forwardKinematics(self.model, self.data, q_arr)
            pin.updateFramePlacements(self.model, self.data)
            grav = pin.computeGeneralizedGravity(self.model, self.data, q_arr)

            links_mm: Dict[str, List[float]] = {}
            for name, fid in self.frame_ids.items():
                t = self.data.oMf[fid].translation
                links_mm[name] = [
                    round(float(t[0]) * 1000.0, 2),
                    round(float(t[1]) * 1000.0, 2),
                    round(float(t[2]) * 1000.0, 2),
                ]

            rot = self.data.oMf[self.frame_ids["gripper_center_link"]].rotation
            gripper_axes = {
                "x": [round(float(rot[i, 0]), 5) for i in range(3)],
                "y": [round(float(rot[i, 1]), 5) for i in range(3)],
                "z": [round(float(rot[i, 2]), 5) for i in range(3)],
            }
            gripper_z_axis = gripper_axes["z"]
            gravity_tqe = [round(float(g), 4) for g in grav[:6]]

        return (
            links_mm,
            links_mm["gripper_center_link"],
            gripper_z_axis,
            gripper_axes,
            gravity_tqe,
        )


# ---------------------------------------------------------------------------
# 3D Workspace Scene Loader (latest sweep session telemetry.jsonl)
# ---------------------------------------------------------------------------
def _downsample_list(items: List[Any], max_points: int) -> List[Any]:
    n = len(items)
    if n <= max_points or max_points <= 1:
        return items
    step = (n - 1) / float(max_points - 1)
    result = [items[int(round(i * step))] for i in range(max_points - 1)]
    result.append(items[-1])
    return result


def resolve_session_dir(data_root: Path, session_arg: Optional[str]) -> Optional[Path]:
    sessions_root = data_root / "sessions"
    if session_arg:
        candidate = Path(session_arg)
        if candidate.is_file() and candidate.name == "telemetry.jsonl":
            return candidate.parent
        if candidate.is_dir() and (candidate / "telemetry.jsonl").is_file():
            return candidate
        alt = sessions_root / session_arg
        if alt.is_dir() and (alt / "telemetry.jsonl").is_file():
            return alt
        return None

    if not sessions_root.is_dir():
        return None
    dirs = sorted(
        [d for d in sessions_root.iterdir() if d.is_dir() and (d / "telemetry.jsonl").is_file()],
        key=lambda p: p.name,
        reverse=True,
    )
    return dirs[0] if dirs else None


def load_session_scene(
    session_dir: Optional[Path], max_orbit_pts: int = 350, max_replay_frames: int = 900
) -> Dict[str, Any]:
    raw_orbits: Dict[str, List[List[float]]] = {str(j): [] for j in range(1, 7)}
    replay_frames: List[Dict[str, Any]] = []
    min_pt = [float("inf"), float("inf"), float("inf")]
    max_pt = [float("-inf"), float("-inf"), float("-inf")]

    if session_dir is None or not (session_dir / "telemetry.jsonl").is_file():
        return {
            "session_id": "none",
            "session_dir": "",
            "orbits": raw_orbits,
            "bbox_mm": {"min": [-400.0, -400.0, 0.0], "max": [400.0, 400.0, 600.0]},
            "replay_frames": [],
        }

    telem_path = session_dir / "telemetry.jsonl"
    with telem_path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                rec = json.loads(line)
            except json.JSONDecodeError:
                continue

            xyz = rec.get("gripper_xyz_mm")
            aj = rec.get("active_joint")
            if isinstance(xyz, list) and len(xyz) == 3:
                pt = [round(float(xyz[0]), 2), round(float(xyz[1]), 2), round(float(xyz[2]), 2)]
                for i in range(3):
                    if pt[i] < min_pt[i]:
                        min_pt[i] = pt[i]
                    if pt[i] > max_pt[i]:
                        max_pt[i] = pt[i]
                if isinstance(aj, int) and 1 <= aj <= 6:
                    raw_orbits[str(aj)].append(pt)

            motors = rec.get("motors")
            if isinstance(motors, list) and len(motors) >= 7:
                replay_frames.append(
                    {
                        "elapsed": float(rec.get("elapsed", 0.0)),
                        "stage": str(rec.get("stage", "")),
                        "motors": motors[:7],
                    }
                )

    orbits = {k: _downsample_list(v, max_orbit_pts) for k, v in raw_orbits.items()}
    if not math.isfinite(min_pt[0]):
        bbox_mm = {"min": [-400.0, -400.0, 0.0], "max": [400.0, 400.0, 600.0]}
    else:
        bbox_mm = {
            "min": [round(v, 2) for v in min_pt],
            "max": [round(v, 2) for v in max_pt],
        }

    replay_ds = _downsample_list(replay_frames, max_replay_frames)
    return {
        "session_id": session_dir.name,
        "session_dir": str(session_dir),
        "orbits": orbits,
        "bbox_mm": bbox_mm,
        "replay_frames": replay_ds,
    }


# ---------------------------------------------------------------------------
# Camera configuration & proxy-free helpers
# ---------------------------------------------------------------------------
def load_camera_config(config_path: Path) -> Tuple[Path, List[Dict[str, Any]]]:
    if not config_path.is_file():
        return DEFAULT_DATA_ROOT, []
    cfg = json.loads(config_path.read_text(encoding="utf-8"))
    data_root = (config_path.resolve().parent / (cfg.get("data_root") or DEFAULT_DATA_ROOT)).resolve()
    cameras: List[Dict[str, Any]] = []
    for c in cfg.get("cameras", []):
        if not c.get("enabled"):
            continue
        ip = str(c.get("ip", "")).strip()
        if not ip:
            continue
        cameras.append(
            {
                "id": str(c.get("id", "cam")),
                "name": str(c.get("name", c.get("id", "cam"))),
                "ip": ip,
                "port": int(c.get("port", 8080)),
            }
        )
    return data_root, cameras


def fetch_camera_jpeg(cam: Dict[str, Any], timeout_s: float = 3.0) -> Tuple[Optional[bytes], Optional[str]]:
    url = f"http://{cam['ip']}:{cam['port']}/frame.jpg"
    req = urllib.request.Request(url, headers={"User-Agent": "Panthera3D-Dashboard/1.0"})
    try:
        with NO_PROXY_OPENER.open(req, timeout=timeout_s) as resp:
            if resp.status != 200:
                return None, f"HTTP {resp.status}"
            data = resp.read()
        if len(data) < 100 or data[:2] != b"\xff\xd8":
            return None, f"Invalid JPEG payload ({len(data)} bytes)"
        return data, None
    except Exception as exc:
        return None, f"{type(exc).__name__}: {exc}"


# ---------------------------------------------------------------------------
# Robot Telemetry & Safe Motion Control Worker (Single owner of COM3)
# ---------------------------------------------------------------------------
class RobotTelemetryWorker:
    """Background daemon owning COM3: read-only ~20 Hz polling when idle,
    and gated, Pinocchio-guarded 50 Hz cosine-ramped motion control when active.
    """

    def __init__(
        self,
        pin_engine: PinocchioEngine,
        offline: bool,
        replay_frames: List[Dict[str, Any]],
        sdk_dir: Path = DEFAULT_SDK_DIR,
    ) -> None:
        self.pin_engine = pin_engine
        self.offline = offline
        self.replay_frames = replay_frames
        self.sdk_dir = sdk_dir

        self._lock = threading.Lock()
        self._stop_event = threading.Event()
        self._wake_event = threading.Event()
        self._thread: Optional[threading.Thread] = None
        self._robot: Any = None
        self._port_name: Optional[str] = None
        self._ts_window: Deque[float] = collections.deque(maxlen=40)

        # Initial folded home pose (from latest session frame 0, or safe default)
        init_q = list(DEFAULT_HOME6)
        init_grip = GRIPPER_CLOSE_POS
        if replay_frames:
            try:
                init_q = [float(m.get("pos", 0.0)) for m in replay_frames[0]["motors"][:6]]
                if len(replay_frames[0]["motors"]) >= 7:
                    init_grip = float(replay_frames[0]["motors"][6].get("pos", GRIPPER_CLOSE_POS))
            except Exception:
                pass

        # Safe motion control state (protected by self._lock)
        self._armed: bool = False
        self._control_active: bool = False
        self._q_cmd: List[float] = list(init_q)
        self._q_actual: List[float] = list(init_q)
        self._gripper_actual: float = float(init_grip)
        self._home6: List[float] = list(init_q)
        self._home_recorded: bool = bool(offline)
        self._vel_cap: float = DEFAULT_VEL_CAP
        self._motion_queue: Deque[Tuple[List[float], str]] = collections.deque()
        self._active_seg: Optional[Dict[str, Any]] = None
        self._fold_pending_release: bool = False
        self._post_fold_hold_ticks: int = 0
        self._shutdown_folding: bool = False
        self._motion_status: str = "只读监控中"
        self._last_cmd_error: Optional[str] = None
        self._last_fault_code: int = 0
        # Pending one-shot hardware operations executed exclusively on worker thread
        self._pending_hw_ops: Deque[Tuple[str, Any, threading.Event, Dict[str, Any]]] = (
            collections.deque()
        )

        links_mm, g_xyz, g_z, g_axes, grav = self.pin_engine.compute(init_q)
        init_motors = self._build_motor_list(
            [
                {
                    "id": i + 1,
                    "pos": init_q[i] if i < 6 else init_grip,
                    "vel": 0.0,
                    "torque": 0.0,
                    "mode": 0,
                    "fault": 0,
                    "stamp": 0.0,
                }
                for i in range(7)
            ],
            grav,
        )

        self._state: Dict[str, Any] = {
            "connected": False,
            "live_mode": not offline,
            "port": "OFFLINE-SIM" if offline else None,
            "error": None if offline else "Initializing serial connection...",
            "ts": round(time.time(), 3),
            "poll_hz": 0.0,
            "motors": init_motors,
            "links_mm": links_mm,
            "gripper_xyz_mm": g_xyz,
            "gripper_z_axis": g_z,
            "gripper_axes": g_axes,
            "control": self._build_control_dict_locked(),
        }

    def _compute_center_locked(self) -> List[float]:
        return [float(self._home6[0])] + list(CENTER_J2_TO_J6)

    def _build_control_dict_locked(self) -> Dict[str, Any]:
        busy = bool(
            self._active_seg is not None
            or len(self._motion_queue) > 0
            or self._post_fold_hold_ticks > 0
        )
        if self._motion_queue:
            q_target = self._motion_queue[-1][0]
        elif self._active_seg is not None:
            q_target = self._active_seg["q_target"]
        else:
            q_target = self._q_cmd

        return {
            "armed": self._armed,
            "control_active": self._control_active,
            "busy": busy,
            "vel_cap": round(self._vel_cap, 3),
            "status": self._motion_status,
            "last_error": self._last_cmd_error,
            "q_cmd_deg": [round(math.degrees(v), 2) for v in self._q_cmd],
            "q_target_deg": [round(math.degrees(v), 2) for v in q_target],
        }

    @staticmethod
    def _build_motor_list(
        raw_motors: Sequence[Dict[str, Any]], gravity_tqe: Sequence[float]
    ) -> List[Dict[str, Any]]:
        out: List[Dict[str, Any]] = []
        for idx in range(7):
            m = raw_motors[idx]
            pos_rad = float(m.get("pos", 0.0))
            vel = float(m.get("vel", 0.0))
            tqe = float(m.get("torque", 0.0))
            mode = int(m.get("mode", 0))
            fault = int(m.get("fault", 0))
            stamp_raw = m.get("stamp", 0.0)
            stamp = float(stamp_raw) if isinstance(stamp_raw, (int, float)) else 0.0
            out.append(
                {
                    "id": int(m.get("id", idx + 1)),
                    "name": MOTOR_NAMES[idx],
                    "pos_rad": round(pos_rad, 5),
                    "pos_deg": round(math.degrees(pos_rad), 2),
                    "vel": round(vel, 4),
                    "torque": round(tqe, 4),
                    "gravity_tqe": round(float(gravity_tqe[idx]), 4) if idx < 6 else 0.0,
                    "mode": mode,
                    "fault": fault,
                    "stamp": round(stamp, 3),
                }
            )
        return out

    def _update_hz(self, now_mono: float) -> float:
        self._ts_window.append(now_mono)
        if len(self._ts_window) < 2:
            return 0.0
        span = self._ts_window[-1] - self._ts_window[0]
        if span <= 1e-6:
            return 0.0
        return round((len(self._ts_window) - 1) / span, 1)

    def _abort_motion_locked(self, reason: str, status: str = "电机故障保护停机") -> None:
        self._motion_queue.clear()
        self._active_seg = None
        self._fold_pending_release = False
        self._post_fold_hold_ticks = 0
        self._control_active = False
        self._armed = False
        self._motion_status = status
        self._last_cmd_error = reason
        self._state["control"] = self._build_control_dict_locked()

    def _enqueue_fold_locked(self) -> None:
        """Queue smooth two-stage fold from current continuous q_cmd to home6."""
        if not self._control_active:
            self._q_cmd = list(self._q_actual)
            self._control_active = True

        self._motion_queue.clear()
        self._active_seg = None
        self._fold_pending_release = True
        self._post_fold_hold_ticks = 0
        self._last_cmd_error = None

        home6 = list(self._home6)
        q_cur = list(self._q_cmd)
        near_folded = (
            abs(q_cur[1] - home6[1]) < 0.05
            and max(abs(q_cur[i] - home6[i]) for i in (0, 3, 4, 5)) < 0.05
        )
        if near_folded:
            self._motion_queue.append((home6, "正在平稳折回: J3"))
        else:
            q_center = self._compute_center_locked()
            q_fold_stage1 = [
                home6[0],
                home6[1],
                q_center[2],
                home6[3],
                home6[4],
                home6[5],
            ]
            self._motion_queue.append((q_center, "正在平稳折回: 中心位"))
            self._motion_queue.append((q_fold_stage1, "正在平稳折回: J2/J4-6"))
            self._motion_queue.append((home6, "正在平稳折回: J3"))

        self._motion_status = self._motion_queue[0][1]
        self._state["control"] = self._build_control_dict_locked()

    def _advance_motion_tick_locked(self) -> Tuple[List[float], float]:
        """Advance one 50 Hz cosine ramp tick strictly from continuous q_cmd."""
        # Start next queued segment if idle
        while self._active_seg is None and self._motion_queue:
            target6, stage_name = self._motion_queue.popleft()
            q_start = list(self._q_cmd)
            q_target = [float(v) for v in target6]
            max_delta = max(abs(a - b) for a, b in zip(q_target, q_start))
            if max_delta < 1e-6:
                continue
            vel = max(MIN_VEL_CAP, min(MAX_VEL_CAP, self._vel_cap))
            # Quintic minimum-jerk peak velocity is 1.875 * delta / T => T = 1.875 * max_delta / vel
            duration_s = max(0.35, 1.875 * max_delta / vel)
            self._active_seg = {
                "q_start": q_start,
                "q_target": q_target,
                "stage": stage_name,
                "t0": time.perf_counter(),
                "duration_s": duration_s,
            }
            self._motion_status = stage_name

        if self._active_seg is not None:
            seg = self._active_seg
            elapsed = time.perf_counter() - seg["t0"]
            u = min(1.0, max(0.0, elapsed / seg["duration_s"]))
            s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u))
            self._q_cmd = [
                seg["q_start"][i] + s * (seg["q_target"][i] - seg["q_start"][i])
                for i in range(6)
            ]
            if u >= 1.0:
                self._q_cmd = list(seg["q_target"])
                self._active_seg = None
                if not self._motion_queue:
                    if self._fold_pending_release:
                        self._post_fold_hold_ticks = POST_FOLD_HOLD_TICKS
                        self._motion_status = "折回就位，稳定保持中"
                    else:
                        self._motion_status = "保持悬停"
        else:
            if self._fold_pending_release:
                if self._post_fold_hold_ticks <= 0:
                    self._post_fold_hold_ticks = POST_FOLD_HOLD_TICKS
                    self._motion_status = "折回就位，稳定保持中"
                else:
                    self._post_fold_hold_ticks -= 1
                    if self._post_fold_hold_ticks <= 0:
                        self._fold_pending_release = False
                        self._post_fold_hold_ticks = 0
                        self._control_active = False
                        self._motion_status = "只读监控中"
            else:
                self._motion_status = "保持悬停"

        return list(self._q_cmd), float(self._vel_cap)

    def _dispatch_hw_op(self, op: str, payload: Any, timeout_s: float = 2.5) -> Tuple[bool, Optional[str]]:
        done = threading.Event()
        result_box: Dict[str, Any] = {"ok": False, "error": "硬件指令执行超时"}
        with self._lock:
            self._pending_hw_ops.append((op, payload, done, result_box))
        self._wake_event.set()
        if not done.wait(timeout=timeout_s):
            return False, "硬件指令执行超时"
        return bool(result_box.get("ok")), result_box.get("error")

    def _drain_hw_ops_offline(self) -> None:
        while True:
            with self._lock:
                if not self._pending_hw_ops:
                    return
                op, payload, done, result_box = self._pending_hw_ops.popleft()
            try:
                if op == "gripper":
                    pos = float(payload["pos"]) if isinstance(payload, dict) else float(payload)
                    with self._lock:
                        self._gripper_actual = pos
                        self._last_cmd_error = None
                        self._state["control"] = self._build_control_dict_locked()
                    result_box["ok"] = True
                    result_box["error"] = None
                elif op == "brake":
                    with self._lock:
                        self._motion_queue.clear()
                        self._active_seg = None
                        self._fold_pending_release = False
                        self._post_fold_hold_ticks = 0
                        self._control_active = False
                        self._armed = False
                        self._motion_status = "已切阻尼"
                        self._state["control"] = self._build_control_dict_locked()
                    result_box["ok"] = True
                    result_box["error"] = None
                else:
                    result_box["ok"] = False
                    result_box["error"] = f"未知硬件操作: {op}"
            except Exception as exc:
                result_box["ok"] = False
                result_box["error"] = f"{type(exc).__name__}: {exc}"
            finally:
                done.set()

    def _drain_hw_ops_live(self) -> None:
        while True:
            with self._lock:
                if not self._pending_hw_ops:
                    return
                op, payload, done, result_box = self._pending_hw_ops.popleft()
            try:
                if self._robot is None:
                    result_box["ok"] = False
                    result_box["error"] = "串口未连接"
                elif op == "gripper":
                    if isinstance(payload, dict):
                        pos = float(payload["pos"])
                        g_vel = float(payload.get("vel", GRIPPER_SPEED))
                        g_tqe = float(payload.get("max_tqu", GRIPPER_TORQUE))
                    else:
                        pos, g_vel, g_tqe = float(payload), GRIPPER_SPEED, GRIPPER_TORQUE
                    ok = self._robot.gripper_control(pos, g_vel, g_tqe)
                    if ok is False:
                        err = "SDK 拒绝夹爪控制指令"
                        with self._lock:
                            self._last_cmd_error = err
                            self._state["control"] = self._build_control_dict_locked()
                        result_box["ok"] = False
                        result_box["error"] = err
                    else:
                        with self._lock:
                            self._last_cmd_error = None
                            self._state["control"] = self._build_control_dict_locked()
                        result_box["ok"] = True
                        result_box["error"] = None
                elif op == "brake":
                    with self._lock:
                        self._motion_queue.clear()
                        self._active_seg = None
                        self._fold_pending_release = False
                        self._post_fold_hold_ticks = 0
                        self._control_active = False
                        self._armed = False
                        self._motion_status = "已切阻尼"
                        self._state["control"] = self._build_control_dict_locked()
                    self._robot.set_brake()
                    result_box["ok"] = True
                    result_box["error"] = None
                else:
                    result_box["ok"] = False
                    result_box["error"] = f"未知硬件操作: {op}"
            except Exception as exc:
                err = f"{type(exc).__name__}: {exc}"
                with self._lock:
                    self._last_cmd_error = err
                    self._state["control"] = self._build_control_dict_locked()
                result_box["ok"] = False
                result_box["error"] = err
            finally:
                done.set()

    def handle_cmd(self, body: Dict[str, Any]) -> Tuple[int, Dict[str, Any]]:
        """Validate and execute a gated motion/control command from POST /api/cmd."""
        if not isinstance(body, dict):
            return 400, {"ok": False, "error": "请求体必须为 JSON 对象"}

        if "expect_offline" in body and body["expect_offline"] is not self.offline:
            return 409, {"ok": False, "error": "Dashboard mode mismatch"}
        action = str(body.get("action", "")).strip().lower()
        if not action:
            return 400, {"ok": False, "error": "缺少 action 参数"}

        with self._lock:
            if self._shutdown_folding and action not in ("brake",):
                return 409, {"ok": False, "error": "系统正在执行安全折回关机，拒绝新指令"}

        # 1. arm (lock / unlock UI controls; disarming NEVER drops an elevated arm)
        if action == "arm":
            enabled = bool(body.get("enabled", False))
            with self._lock:
                if enabled:
                    if not self.offline and not self._state.get("connected", False):
                        err = "串口未连接，无法解锁实机操控"
                        self._last_cmd_error = err
                        self._state["control"] = self._build_control_dict_locked()
                        return 400, {"ok": False, "error": err, "control": self._state["control"]}
                    if self._last_fault_code != 0:
                        err = f"存在未清除电机故障 (fault=0x{self._last_fault_code:02X})，禁止解锁"
                        self._last_cmd_error = err
                        self._state["control"] = self._build_control_dict_locked()
                        return 400, {"ok": False, "error": err, "control": self._state["control"]}
                    self._armed = True
                    self._last_cmd_error = None
                else:
                    self._armed = False
                ctrl = self._build_control_dict_locked()
                self._state["control"] = ctrl
            return 200, {"ok": True, "control": ctrl}

        # 2. set_vel (0.05..0.35 rad/s)
        if action == "set_vel":
            try:
                vel_in = float(body.get("vel"))
                if not math.isfinite(vel_in):
                    raise ValueError("non-finite")
            except (TypeError, ValueError):
                return 400, {"ok": False, "error": "vel 必须为有限数字"}
            clamped = min(max(vel_in, MIN_VEL_CAP), MAX_VEL_CAP)
            with self._lock:
                self._vel_cap = clamped
                ctrl = self._build_control_dict_locked()
                self._state["control"] = ctrl
            return 200, {"ok": True, "vel_cap": round(clamped, 3), "control": ctrl}

        # 3. hold_stop (always allowed: stop motion smoothly in place, NO drop!)
        if action == "hold_stop":
            with self._lock:
                self._motion_queue.clear()
                self._active_seg = None
                self._fold_pending_release = False
                self._post_fold_hold_ticks = 0
                self._motion_status = "保持悬停" if self._control_active else "只读监控中"
                ctrl = self._build_control_dict_locked()
                self._state["control"] = ctrl
            self._wake_event.set()
            return 200, {"ok": True, "control": ctrl}

        # 4. brake (emergency damping brake: always allowed)
        if action == "brake":
            with self._lock:
                connected = bool(self._state.get("connected", False))
            if not self.offline and not connected:
                with self._lock:
                    self._abort_motion_locked("串口未连接", status="已切阻尼")
                    ctrl = self._build_control_dict_locked()
                    self._state["control"] = ctrl
                return 200, {"ok": True, "control": ctrl}
            ok, err = self._dispatch_hw_op("brake", None)
            with self._lock:
                ctrl = self._build_control_dict_locked()
                self._state["control"] = ctrl
            if not ok:
                return 500, {"ok": False, "error": err or "切阻尼失败", "control": ctrl}
            return 200, {"ok": True, "control": ctrl}

        # 5. unfold (requires armed=True)
        if action == "unfold":
            with self._lock:
                if not self._armed:
                    return 403, {"ok": False, "error": "操控已锁定，请先点击「解锁实机操控」"}
                if not self.offline and not self._state.get("connected", False):
                    return 400, {"ok": False, "error": "串口未连接，无法执行展开"}
                if self._last_fault_code != 0:
                    return 400, {"ok": False, "error": "检测到电机故障，禁止展开"}
                if not self._control_active:
                    self._q_cmd = list(self._q_actual)
                    self._control_active = True
                q_center = self._compute_center_locked()
                q_stage1 = [
                    self._q_cmd[0],
                    self._q_cmd[1],
                    q_center[2],
                    self._q_cmd[3],
                    self._q_cmd[4],
                    self._q_cmd[5],
                ]
                try:
                    project_arm.check(q_stage1 + [0.0])
                    project_arm.check(q_center + [0.0])
                except ValueError as exc:
                    err = f"展开目标超出限位: {exc}"
                    self._last_cmd_error = err
                    ctrl = self._build_control_dict_locked()
                    self._state["control"] = ctrl
                    return 400, {"ok": False, "error": err, "control": ctrl}

                self._motion_queue.clear()
                self._active_seg = None
                self._fold_pending_release = False
                self._post_fold_hold_ticks = 0
                self._last_cmd_error = None
                self._motion_queue.append((q_stage1, "正在展开: J3"))
                self._motion_queue.append((q_center, "正在展开: 中心位"))
                self._motion_status = "正在展开: J3"
                ctrl = self._build_control_dict_locked()
                self._state["control"] = ctrl
            self._wake_event.set()
            return 200, {"ok": True, "control": ctrl}

        # 6. fold (allowed if armed=True OR control_active=True!)
        if action == "fold":
            with self._lock:
                if not (self._armed or self._control_active):
                    return 403, {"ok": False, "error": "操控已锁定，请先点击「解锁实机操控」"}
                if not self.offline and not self._state.get("connected", False):
                    return 400, {"ok": False, "error": "串口未连接，无法执行折回"}
                if self._last_fault_code != 0:
                    return 400, {"ok": False, "error": "检测到电机故障，禁止折回"}
                self._enqueue_fold_locked()
                ctrl = self._build_control_dict_locked()
            self._wake_event.set()
            return 200, {"ok": True, "control": ctrl}

        # 7. center (requires armed=True and already unfolded)
        if action == "center":
            with self._lock:
                if not self._armed:
                    return 403, {"ok": False, "error": "操控已锁定，请先点击「解锁实机操控」"}
                if not self.offline and not self._state.get("connected", False):
                    return 400, {"ok": False, "error": "串口未连接，无法回中心位"}
                if self._last_fault_code != 0:
                    return 400, {"ok": False, "error": "检测到电机故障，禁止运动"}
                q_start = list(self._q_cmd) if self._control_active else list(self._q_actual)
                if q_start[2] < FOLDED_J3_THRESHOLD:
                    err = "机械臂处于折叠态，请先点击「安全展开」再操作其他关节"
                    self._last_cmd_error = err
                    ctrl = self._build_control_dict_locked()
                    self._state["control"] = ctrl
                    return 400, {"ok": False, "error": err, "control": ctrl}
                q_center = self._compute_center_locked()

            ok, err_msg, metrics = self.pin_engine.check_trajectory(q_start, q_center)
            if not ok:
                with self._lock:
                    self._last_cmd_error = err_msg
                    ctrl = self._build_control_dict_locked()
                    self._state["control"] = ctrl
                return 400, {"ok": False, "error": err_msg, "metrics": metrics, "control": ctrl}

            with self._lock:
                if not self._armed or self._shutdown_folding:
                    return 403, {"ok": False, "error": "操控状态已变更，请重试"}
                if not self._control_active:
                    self._q_cmd = list(self._q_actual)
                    self._control_active = True
                self._motion_queue.clear()
                self._active_seg = None
                self._fold_pending_release = False
                self._post_fold_hold_ticks = 0
                self._last_cmd_error = None
                self._motion_queue.append((q_center, "正在回中心位"))
                self._motion_status = "正在回中心位"
                ctrl = self._build_control_dict_locked()
                self._state["control"] = ctrl
            self._wake_event.set()
            return 200, {"ok": True, "metrics": metrics, "control": ctrl}

        # 8. jog & goto (requires armed=True + folded check + 10-point Pinocchio pre-check)
        if action in ("jog", "goto"):
            with self._lock:
                if not self._armed:
                    return 403, {"ok": False, "error": "操控已锁定，请先点击「解锁实机操控」"}
                if not self.offline and not self._state.get("connected", False):
                    return 400, {"ok": False, "error": "串口未连接，无法执行运动"}
                if self._last_fault_code != 0:
                    return 400, {"ok": False, "error": "检测到电机故障，禁止运动"}
                q_start = list(self._q_cmd) if self._control_active else list(self._q_actual)

            if action == "jog":
                try:
                    joint = int(body.get("joint"))
                    delta_deg = float(body.get("delta_deg"))
                    if not (1 <= joint <= 6) or not math.isfinite(delta_deg):
                        raise ValueError("invalid jog")
                except (TypeError, ValueError):
                    return 400, {"ok": False, "error": "jog 参数无效：joint 需为 1..6，delta_deg 需为 -30..+30"}
                if not (-30.0 <= delta_deg <= 30.0) or abs(delta_deg) < 1e-6:
                    return 400, {"ok": False, "error": "delta_deg 必须在 -30° ~ +30° 且非零"}

                if q_start[2] < FOLDED_J3_THRESHOLD and joint != 1:
                    err = "机械臂处于折叠态，请先点击「安全展开」再操作其他关节"
                    with self._lock:
                        self._last_cmd_error = err
                        ctrl = self._build_control_dict_locked()
                        self._state["control"] = ctrl
                    return 400, {"ok": False, "error": err, "control": ctrl}

                target6 = list(q_start)
                target6[joint - 1] += math.radians(delta_deg)
                stage_name = f"正在微调 J{joint}"
                base_only_pairs = bool(q_start[2] < FOLDED_J3_THRESHOLD and joint == 1)
            else:
                q_rad = body.get("q_rad")
                q_deg = body.get("q_deg")
                try:
                    if isinstance(q_rad, list) and len(q_rad) == 6:
                        target6 = [float(v) for v in q_rad]
                    elif isinstance(q_deg, list) and len(q_deg) == 6:
                        target6 = [math.radians(float(v)) for v in q_deg]
                    else:
                        raise ValueError("missing q_rad/q_deg")
                    if not all(math.isfinite(v) for v in target6):
                        raise ValueError("non-finite")
                except (TypeError, ValueError):
                    return 400, {"ok": False, "error": "goto 需要 6 维有限数组 q_rad 或 q_deg"}

                other_joints_move = any(abs(target6[i] - q_start[i]) > 1e-4 for i in range(1, 6))
                if q_start[2] < FOLDED_J3_THRESHOLD and other_joints_move:
                    err = "机械臂处于折叠态，请先点击「安全展开」再操作其他关节"
                    with self._lock:
                        self._last_cmd_error = err
                        ctrl = self._build_control_dict_locked()
                        self._state["control"] = ctrl
                    return 400, {"ok": False, "error": err, "control": ctrl}
                stage_name = "正在移动到目标位"
                base_only_pairs = bool(q_start[2] < FOLDED_J3_THRESHOLD and not other_joints_move)

            # Run 10-point Pinocchio collision + min-Z + arm.check() pre-check outside lock
            ok, err_msg, metrics = self.pin_engine.check_trajectory(
                q_start, target6, base_only_pairs=base_only_pairs
            )
            if not ok:
                with self._lock:
                    self._last_cmd_error = err_msg
                    ctrl = self._build_control_dict_locked()
                    self._state["control"] = ctrl
                return 400, {"ok": False, "error": err_msg, "metrics": metrics, "control": ctrl}

            with self._lock:
                if not self._armed or self._shutdown_folding:
                    return 403, {"ok": False, "error": "操控状态已变更，请重试"}
                if not self._control_active:
                    self._q_cmd = list(self._q_actual)
                    self._control_active = True
                self._motion_queue.clear()
                self._active_seg = None
                self._fold_pending_release = False
                self._post_fold_hold_ticks = 0
                self._last_cmd_error = None
                self._motion_queue.append((target6, stage_name))
                self._motion_status = stage_name
                ctrl = self._build_control_dict_locked()
                self._state["control"] = ctrl
            self._wake_event.set()
            return 200, {"ok": True, "metrics": metrics, "control": ctrl}

        # 9. gripper (requires armed=True; direct gripper_control(pos, 0.25, 0.20), never affects J1..J6)
        if action == "gripper":
            with self._lock:
                if not self._armed:
                    return 403, {"ok": False, "error": "操控已锁定，请先点击「解锁实机操控」"}
                if not self.offline and not self._state.get("connected", False):
                    return 400, {"ok": False, "error": "串口未连接，无法控制夹爪"}
                if self._last_fault_code != 0:
                    return 400, {"ok": False, "error": "检测到电机故障，禁止操作夹爪"}
            try:
                pos_in = float(body.get("pos"))
                vel_in = float(body.get("vel", GRIPPER_SPEED))
                tqe_in = float(body.get("max_tqu", GRIPPER_TORQUE))
                if not (math.isfinite(pos_in) and math.isfinite(vel_in) and math.isfinite(tqe_in)):
                    raise ValueError("non-finite")
            except (TypeError, ValueError):
                return 400, {"ok": False, "error": "gripper 参数无效：pos 0.0..1.60，vel 0.05..0.50，max_tqu 0.10..1.20"}
            pos_clamped = min(max(pos_in, GRIPPER_MIN_POS), GRIPPER_MAX_POS)
            vel_clamped = min(max(vel_in, 0.05), 0.50)
            tqe_clamped = min(max(tqe_in, GRIPPER_MIN_TORQUE), GRIPPER_MAX_TORQUE)
            ok, err = self._dispatch_hw_op("gripper", {"pos": pos_clamped, "vel": vel_clamped, "max_tqu": tqe_clamped})
            with self._lock:
                ctrl = self._build_control_dict_locked()
                self._state["control"] = ctrl
            if not ok:
                return 400, {"ok": False, "error": err or "夹爪控制失败", "control": ctrl}
            return 200, {"ok": True, "pos": round(pos_clamped, 3), "vel": round(vel_clamped, 3), "max_tqu": round(tqe_clamped, 3), "control": ctrl}

        return 400, {"ok": False, "error": f"未知操控指令: {action}"}

    def _connect_live(self) -> Tuple[Any, str]:
        """Connect using the exact VerifiedPanthera port & Follower.yaml checks from arm.py."""
        from Panthera_lib.Panthera import Panthera, detect_livelybot_serial_ports

        ports = detect_livelybot_serial_ports()
        if not ports:
            raise RuntimeError("未识别 VID_CAF1 通信板，未打开串口")

        config = self.sdk_dir / "robot_param" / "Follower.yaml"
        params = yaml.safe_load(config.read_text(encoding="utf-8"))["robot"]
        if (
            not params["gripper_installed"]
            or params["joint_limits"]["lower"] != project_arm.LO[:6]
            or params["joint_limits"]["upper"] != project_arm.HI[:6]
        ):
            raise RuntimeError("Follower.yaml 配置变更，请重新核对关节限位和夹爪")

        orig_cwd = os.getcwd()
        os.chdir(self.sdk_dir / "scripts")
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

            robot = VerifiedPanthera(config_path=str(config))
        finally:
            os.chdir(orig_cwd)

        return robot, str(ports[0])

    def _run_offline_loop(self) -> None:
        for active, delay in self.offline_ticks():
            if active:
                if delay > 0:
                    self._stop_event.wait(delay)
            else:
                self._wake_event.clear()
                self._wake_event.wait(delay)

    def offline_ticks(self):
        """Advance the simulated device one frame per iteration."""
        if not self.offline:
            raise RuntimeError("Simulation requires offline mode")
        previous_tick = None
        sim_q6 = list(self._home6)
        prev_q6 = list(sim_q6)
        while not self._stop_event.is_set():
            tick_start = time.monotonic()
            self._drain_hw_ops_offline()

            with self._lock:
                active = self._control_active
                if active:
                    q_cmd_now, _vel = self._advance_motion_tick_locked()
                    sim_q6 = list(q_cmd_now)
                grip_pos = self._gripper_actual

            now_mono = time.monotonic()
            now_wall = time.time()
            hz = self._update_hz(now_mono)
            dt_eff = CONTROL_DT if previous_tick is None else max(1e-6, now_mono - previous_tick)
            previous_tick = now_mono

            links_mm, g_xyz, g_z, g_axes, grav = self.pin_engine.compute(sim_q6)
            raw_motors: List[Dict[str, Any]] = []
            for i in range(6):
                v_i = (sim_q6[i] - prev_q6[i]) / dt_eff if active else 0.0
                tqe_i = float(grav[i]) if active else 0.0
                raw_motors.append(
                    {
                        "id": i + 1,
                        "pos": sim_q6[i],
                        "vel": v_i,
                        "torque": tqe_i,
                        "mode": 1 if active else 0,
                        "fault": 0,
                        "stamp": now_wall,
                    }
                )
            raw_motors.append(
                {
                    "id": 7,
                    "pos": grip_pos,
                    "vel": 0.0,
                    "torque": 0.0,
                    "mode": 1 if active else 0,
                    "fault": 0,
                    "stamp": now_wall,
                }
            )
            prev_q6 = list(sim_q6)
            motors = self._build_motor_list(raw_motors, grav)

            with self._lock:
                self._q_actual = list(sim_q6)
                self._state = {
                    "connected": False,
                    "live_mode": False,
                    "port": "OFFLINE-SIM",
                    "error": None,
                    "ts": round(now_wall, 3),
                    "poll_hz": hz,
                    "motors": motors,
                    "links_mm": links_mm,
                    "gripper_xyz_mm": g_xyz,
                    "gripper_z_axis": g_z,
                    "gripper_axes": g_axes,
                    "control": self._build_control_dict_locked(),
                }

            yield active, CONTROL_DT - (time.monotonic() - tick_start) if active else 0.05

    def _run_live_loop(self) -> None:
        try:
            robot, port_name = self._connect_live()
            self._robot = robot
            self._port_name = port_name
            print(f"[RobotWorker] Telemetry & safe motion engine connected on {port_name}")
        except Exception as exc:
            err_msg = f"{type(exc).__name__}: {exc}"
            print(f"[RobotWorker] Serial connection failed (server stays alive): {err_msg}")
            with self._lock:
                self._state["connected"] = False
                self._state["error"] = err_msg
                self._state["ts"] = round(time.time(), 3)
                self._state["control"] = self._build_control_dict_locked()
            return

        consecutive_errors = 0
        while not self._stop_event.is_set():
            tick_start = time.monotonic()
            try:
                self._drain_hw_ops_live()

                with self._lock:
                    active = self._control_active
                    if active:
                        q_cmd_now, vel_cap = self._advance_motion_tick_locked()
                    else:
                        q_cmd_now, vel_cap = [], self._vel_cap

                if active:
                    # 50 Hz active control loop: send Joint_Pos_Vel, NEVER extra send_get_motor_state_cmd
                    project_arm.check(q_cmd_now + [0.0])
                    motor_vel = min(max(vel_cap * 1.25, 0.15), 1.50)
                    ok = self._robot.Joint_Pos_Vel(q_cmd_now, [motor_vel] * 6, iswait=False)
                    if ok is False:
                        with self._lock:
                            self._abort_motion_locked(
                                "SDK 拒绝 Joint_Pos_Vel 指令，已中止运动并锁定",
                                status="SDK 拒绝指令",
                            )
                        continue
                    states = list(self._robot.get_current_state()) + [
                        self._robot.get_current_state_gripper()
                    ]
                else:
                    # Idle read-only polling at ~15-20 Hz: NEVER sends Joint_Pos_Vel
                    self._robot.send_get_motor_state_cmd()
                    if self._stop_event.wait(0.045):
                        break
                    states = list(self._robot.get_current_state()) + [
                        self._robot.get_current_state_gripper()
                    ]

                if len(states) < 7:
                    raise RuntimeError(f"仅收到 {len(states)} 个电机反馈，预期 7 个")

                raw_motors: List[Dict[str, Any]] = []
                fault_info: Optional[Tuple[int, str, int]] = None
                for idx, s in enumerate(states[:7]):
                    pos = float(getattr(s, "position", 0.0))
                    vel = float(getattr(s, "velocity", 0.0))
                    tqe = float(getattr(s, "torque", 0.0))
                    mid = int(getattr(s, "ID", idx + 1))
                    fault = int(getattr(s, "fault", 0))
                    if not (math.isfinite(pos) and math.isfinite(vel) and math.isfinite(tqe)):
                        raise RuntimeError(f"电机 ID={mid} 反馈含非有限数值")
                    if fault != 0 and fault_info is None:
                        fault_info = (mid, MOTOR_NAMES[idx], fault)
                    raw_motors.append(
                        {
                            "id": mid,
                            "pos": pos,
                            "vel": vel,
                            "torque": tqe,
                            "mode": int(getattr(s, "mode", 0)),
                            "fault": fault,
                            "stamp": getattr(s, "time", 0.0),
                        }
                    )

                q6 = [m["pos"] for m in raw_motors[:6]]
                grip_pos = raw_motors[6]["pos"]
                links_mm, g_xyz, g_z, g_axes, grav = self.pin_engine.compute(q6)
                motors = self._build_motor_list(raw_motors, grav)

                now_mono = time.monotonic()
                hz = self._update_hz(now_mono)
                consecutive_errors = 0

                with self._lock:
                    self._q_actual = list(q6)
                    self._gripper_actual = float(grip_pos)
                    if not self._home_recorded:
                        self._home6 = list(q6)
                        self._q_cmd = list(q6)
                        self._home_recorded = True

                    if fault_info is not None:
                        fid_id, fname, fcode = fault_info
                        self._last_fault_code = fcode
                        self._abort_motion_locked(
                            f"电机 {fname} (ID={fid_id}) 报错 fault=0x{fcode:02X}，已中止运动并锁定"
                        )
                    else:
                        self._last_fault_code = 0

                    self._state = {
                        "connected": True,
                        "live_mode": True,
                        "port": self._port_name,
                        "error": None,
                        "ts": round(time.time(), 3),
                        "poll_hz": hz,
                        "motors": motors,
                        "links_mm": links_mm,
                        "gripper_xyz_mm": g_xyz,
                        "gripper_z_axis": g_z,
                        "gripper_axes": g_axes,
                        "control": self._build_control_dict_locked(),
                    }

                if active:
                    rem = CONTROL_DT - (time.monotonic() - tick_start)
                    if rem > 0:
                        self._stop_event.wait(rem)
                else:
                    self._wake_event.clear()
                    self._wake_event.wait(0.01)

            except Exception as exc:
                consecutive_errors += 1
                err_msg = f"{type(exc).__name__}: {exc}"
                with self._lock:
                    if self._control_active:
                        self._abort_motion_locked(
                            f"通信或控制异常，已中止运动并锁定: {err_msg}",
                            status="控制异常停机",
                        )
                    self._state["connected"] = False
                    self._state["error"] = err_msg
                    self._state["poll_hz"] = 0.0
                    self._state["ts"] = round(time.time(), 3)
                    self._state["control"] = self._build_control_dict_locked()
                if consecutive_errors >= 10:
                    print(f"[RobotWorker] Telemetry stream dropped after retries: {err_msg}")
                    break
                if self._stop_event.wait(0.25):
                    break

    def start(self) -> None:
        target = self._run_offline_loop if self.offline else self._run_live_loop
        self._thread = threading.Thread(target=target, name="RobotTelemetryWorker", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        """Drop-proof shutdown: smoothly fold an elevated arm back to home6 before closing."""
        need_fold = False
        with self._lock:
            if (
                self._control_active
                and (self._q_cmd[1] > 0.15 or self._q_cmd[2] > 0.15)
                and self._thread is not None
                and self._thread.is_alive()
            ):
                need_fold = True
                self._shutdown_folding = True
                self._enqueue_fold_locked()

        if need_fold:
            print("[RobotWorker] Arm is elevated on shutdown — executing drop-proof two-stage fold...")
            self._wake_event.set()
            deadline = time.monotonic() + 75.0
            while time.monotonic() < deadline:
                with self._lock:
                    still_active = self._control_active
                if not still_active or self._thread is None or not self._thread.is_alive():
                    break
                time.sleep(0.1)
            print("[RobotWorker] Drop-proof fold finished.")

        self._stop_event.set()
        self._wake_event.set()
        if self._thread is not None and self._thread.is_alive():
            self._thread.join(timeout=3.0)
        if self._robot is not None:
            try:
                self._robot = None
                gc.collect()
            except Exception:
                pass

    def get_state(self) -> Dict[str, Any]:
        with self._lock:
            out = dict(self._state)
            out["control"] = self._build_control_dict_locked()
            return out


# ---------------------------------------------------------------------------
# Embedded Single-Page Dashboard HTML (zero external CDN dependencies)
# ---------------------------------------------------------------------------
DASHBOARD_HTML = r"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>Panthera-HT 实时 3D 数字孪生 &amp; 多机位监控</title>
<style>
  :root {
    --bg: #070b14;
    --bg-elev: #0e1628;
    --panel: #111b31;
    --panel-2: #172440;
    --border: #243658;
    --border-bright: #334e7e;
    --text: #e6edf7;
    --muted: #8fa3bf;
    --accent: #38bdf8;
    --green: #22c55e;
    --amber: #f59e0b;
    --red: #ef4444;
    --mono: ui-monospace, "Cascadia Code", "JetBrains Mono", Consolas, monospace;
    --sans: "Segoe UI", "Microsoft YaHei UI", -apple-system, BlinkMacSystemFont, sans-serif;
  }
  * { box-sizing: border-box; }
  html, body {
    margin: 0;
    padding: 0;
    background: var(--bg);
    color: var(--text);
    font-family: var(--sans);
    height: 100%;
    overflow-x: hidden;
  }
  body {
    display: flex;
    flex-direction: column;
    min-height: 100vh;
  }

  /* Header */
  header {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 12px;
    padding: 10px 18px;
    background: linear-gradient(180deg, #13203b 0%, #0d1629 100%);
    border-bottom: 1px solid var(--border);
    box-shadow: 0 2px 12px rgba(0, 0, 0, 0.35);
    z-index: 10;
  }
  .brand {
    display: flex;
    align-items: center;
    gap: 10px;
  }
  .brand-logo {
    width: 10px;
    height: 26px;
    border-radius: 4px;
    background: linear-gradient(180deg, #38bdf8 0%, #6366f1 100%);
    box-shadow: 0 0 12px rgba(56, 189, 248, 0.55);
  }
  .brand h1 {
    margin: 0;
    font-size: 17px;
    font-weight: 600;
    letter-spacing: 0.2px;
  }
  .brand-sub {
    font-size: 11px;
    color: var(--muted);
    font-family: var(--mono);
  }
  .header-right {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 10px;
  }
  .pill {
    display: inline-flex;
    align-items: center;
    gap: 7px;
    padding: 5px 11px;
    border-radius: 999px;
    font-size: 12px;
    font-family: var(--mono);
    background: var(--panel-2);
    border: 1px solid var(--border);
    color: var(--text);
  }
  .pill-dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    background: var(--muted);
  }
  .pill.online { border-color: rgba(34, 197, 94, 0.5); background: rgba(34, 197, 94, 0.12); color: #bbf7d0; }
  .pill.online .pill-dot { background: var(--green); box-shadow: 0 0 8px var(--green); }
  .pill.offline { border-color: rgba(245, 158, 11, 0.5); background: rgba(245, 158, 11, 0.12); color: #fde68a; }
  .pill.offline .pill-dot { background: var(--amber); box-shadow: 0 0 8px var(--amber); }
  .pill.error { border-color: rgba(239, 68, 68, 0.6); background: rgba(239, 68, 68, 0.15); color: #fecaca; }
  .pill.error .pill-dot { background: var(--red); box-shadow: 0 0 8px var(--red); }

  .btn {
    appearance: none;
    border: 1px solid var(--border-bright);
    background: var(--panel-2);
    color: var(--text);
    padding: 6px 12px;
    border-radius: 7px;
    font-size: 12px;
    font-weight: 500;
    cursor: pointer;
    transition: background 0.15s, border-color 0.15s, transform 0.08s;
  }
  .btn:hover { background: #1e3156; border-color: var(--accent); }
  .btn:active { transform: translateY(1px); }
  .btn-primary {
    background: linear-gradient(180deg, #0284c7 0%, #0369a1 100%);
    border-color: #38bdf8;
    color: #fff;
    font-weight: 600;
  }
  .btn-primary:hover { background: linear-gradient(180deg, #0ea5e9 0%, #0284c7 100%); }
  .btn-primary:disabled { opacity: 0.55; cursor: wait; }
  .btn-sm { padding: 4px 8px; font-size: 11px; border-radius: 5px; }

  /* Main 2-column grid (64% / 36%) */
  main {
    flex: 1;
    display: grid;
    grid-template-columns: minmax(0, 64fr) minmax(320px, 36fr);
    gap: 14px;
    padding: 14px 16px;
    min-height: 0;
  }
  @media (max-width: 1120px) {
    main { grid-template-columns: 1fr; }
  }

  .col-left, .col-right {
    display: flex;
    flex-direction: column;
    gap: 14px;
    min-height: 0;
  }

  .card {
    background: var(--panel);
    border: 1px solid var(--border);
    border-radius: 10px;
    display: flex;
    flex-direction: column;
    overflow: hidden;
    box-shadow: 0 4px 18px rgba(0, 0, 0, 0.25);
  }
  .card-hd {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    padding: 9px 13px;
    background: rgba(23, 36, 64, 0.72);
    border-bottom: 1px solid var(--border);
    font-size: 13px;
    font-weight: 600;
  }
  .card-hd-sub {
    font-size: 11px;
    font-weight: 400;
    color: var(--muted);
    font-family: var(--mono);
  }

  /* 3D Viewport */
  .viewport-card { flex: 1; min-height: 410px; }
  .toolbar {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    padding: 8px 12px;
    background: var(--bg-elev);
    border-bottom: 1px solid var(--border);
  }
  .btn-group {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 5px;
  }
  .toggles {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 8px;
    font-size: 11.5px;
  }
  .chk {
    display: inline-flex;
    align-items: center;
    gap: 4px;
    cursor: pointer;
    user-select: none;
    padding: 3px 7px;
    border-radius: 5px;
    background: var(--panel-2);
    border: 1px solid var(--border);
    color: var(--text);
  }
  .chk input { margin: 0; accent-color: var(--accent); cursor: pointer; }
  .swatch {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    display: inline-block;
  }

  .canvas-wrap {
    position: relative;
    flex: 1;
    min-height: 350px;
    background: radial-gradient(circle at 50% 42%, #131f38 0%, #080d1a 78%);
    overflow: hidden;
  }
  #canvas3d {
    width: 100%;
    height: 100%;
    display: block;
    cursor: grab;
  }
  #canvas3d:active { cursor: grabbing; }

  .hud-box {
    position: absolute;
    top: 10px;
    left: 12px;
    background: rgba(8, 13, 26, 0.78);
    border: 1px solid rgba(56, 189, 248, 0.35);
    backdrop-filter: blur(4px);
    border-radius: 8px;
    padding: 8px 11px;
    font-family: var(--mono);
    font-size: 12px;
    line-height: 1.5;
    pointer-events: none;
  }
  .hud-title {
    font-size: 10px;
    text-transform: uppercase;
    letter-spacing: 0.7px;
    color: var(--accent);
    margin-bottom: 2px;
  }
  .hud-xyz {
    font-size: 13px;
    font-weight: 600;
    color: #f8fafc;
    font-variant-numeric: tabular-nums;
  }
  .hud-sub { font-size: 11px; color: var(--muted); }
  .hud-hint {
    position: absolute;
    bottom: 8px;
    left: 12px;
    font-size: 11px;
    color: rgba(148, 163, 184, 0.75);
    background: rgba(8, 13, 26, 0.65);
    padding: 3px 8px;
    border-radius: 5px;
    pointer-events: none;
  }
  .hud-motion-badge {
    position: absolute;
    top: 10px;
    right: 12px;
    display: none;
    align-items: center;
    gap: 6px;
    padding: 5px 11px;
    border-radius: 999px;
    font-family: var(--mono);
    font-size: 11.5px;
    font-weight: 700;
    letter-spacing: 0.7px;
    pointer-events: none;
    backdrop-filter: blur(4px);
  }
  .hud-motion-badge.show { display: inline-flex; }
  .hud-motion-badge.holding {
    background: rgba(34, 197, 94, 0.2);
    border: 1px solid rgba(34, 197, 94, 0.65);
    color: #bbf7d0;
    box-shadow: 0 0 12px rgba(34, 197, 94, 0.25);
  }
  .hud-motion-badge.moving {
    background: rgba(56, 189, 248, 0.22);
    border: 1px solid rgba(56, 189, 248, 0.75);
    color: #e0f2fe;
    box-shadow: 0 0 14px rgba(56, 189, 248, 0.35);
  }
  .hud-motion-dot {
    width: 8px;
    height: 8px;
    border-radius: 50%;
    background: currentColor;
  }

  /* Safe Motion Control Panel */
  .ctrl-body {
    display: flex;
    flex-direction: column;
    gap: 9px;
    padding: 10px 12px;
    background: var(--panel);
  }
  .ctrl-row {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 6px;
  }
  .ctrl-sep {
    width: 1px;
    height: 22px;
    background: var(--border);
    margin: 0 2px;
  }
  .btn:disabled {
    opacity: 0.38;
    cursor: not-allowed;
    transform: none;
  }
  .btn-arm-locked {
    background: linear-gradient(180deg, #b45309 0%, #92400e 100%);
    border-color: #f59e0b;
    color: #fffbeb;
    font-weight: 600;
  }
  .btn-arm-locked:hover { background: linear-gradient(180deg, #d97706 0%, #b45309 100%); }
  .btn-arm-unlocked {
    background: linear-gradient(180deg, #15803d 0%, #166534 100%);
    border-color: #22c55e;
    color: #f0fdf4;
    font-weight: 600;
  }
  .btn-arm-unlocked:hover { background: linear-gradient(180deg, #16a34a 0%, #15803d 100%); }
  .btn-danger {
    background: linear-gradient(180deg, #b91c1c 0%, #991b1b 100%);
    border-color: #ef4444;
    color: #fef2f2;
    font-weight: 600;
  }
  .btn-danger:hover { background: linear-gradient(180deg, #dc2626 0%, #b91c1c 100%); border-color: #fca5a5; }
  .btn-warn {
    background: rgba(245, 158, 11, 0.16);
    border-color: rgba(245, 158, 11, 0.55);
    color: #fde68a;
  }
  .btn-warn:hover:not(:disabled) { background: rgba(245, 158, 11, 0.28); border-color: #fbbf24; }
  .seg-group {
    display: inline-flex;
    align-items: center;
    background: var(--bg-elev);
    border: 1px solid var(--border);
    border-radius: 6px;
    padding: 2px;
    gap: 2px;
  }
  .seg-btn {
    appearance: none;
    border: 1px solid transparent;
    background: transparent;
    color: var(--muted);
    padding: 3px 7px;
    border-radius: 4px;
    font-size: 11px;
    font-family: var(--mono);
    cursor: pointer;
  }
  .seg-btn:hover { color: var(--text); }
  .seg-btn.active {
    background: rgba(56, 189, 248, 0.2);
    border-color: rgba(56, 189, 248, 0.55);
    color: #e0f2fe;
    font-weight: 600;
  }
  .jog-row {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    gap: 6px;
    padding-top: 6px;
    border-top: 1px solid rgba(36, 54, 88, 0.65);
  }
  .jog-grid {
    display: grid;
    grid-template-columns: repeat(6, minmax(0, 1fr));
    gap: 6px;
    flex: 1;
    min-width: 420px;
  }
  @media (max-width: 900px) {
    .jog-grid { grid-template-columns: repeat(3, minmax(0, 1fr)); min-width: 0; width: 100%; }
  }
  .jog-cell {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 3px;
    padding: 3px 5px;
    background: var(--bg-elev);
    border: 1px solid var(--border);
    border-radius: 6px;
    font-family: var(--mono);
    font-size: 11px;
  }
  .jog-lbl {
    display: inline-flex;
    align-items: center;
    gap: 4px;
    font-weight: 600;
    color: var(--text);
  }
  .jog-btn {
    appearance: none;
    border: 1px solid var(--border-bright);
    background: var(--panel-2);
    color: var(--text);
    width: 24px;
    height: 22px;
    border-radius: 4px;
    font-size: 13px;
    font-weight: 700;
    line-height: 1;
    cursor: pointer;
    display: inline-flex;
    align-items: center;
    justify-content: center;
  }
  .jog-btn:hover:not(:disabled) { background: #1e3156; border-color: var(--accent); }
  .jog-btn:disabled { opacity: 0.35; cursor: not-allowed; }
  .ctrl-status-bar {
    display: flex;
    flex-wrap: wrap;
    align-items: center;
    justify-content: space-between;
    gap: 8px;
    padding: 6px 10px;
    border-radius: 6px;
    background: var(--bg-elev);
    border: 1px solid var(--border);
    font-family: var(--mono);
    font-size: 11.5px;
  }
  .ctrl-status-main {
    display: inline-flex;
    align-items: center;
    gap: 7px;
    color: var(--text);
    font-weight: 600;
  }
  .ctrl-err-text {
    color: #fca5a5;
    font-weight: 500;
  }
  .ctrl-err-text:empty { display: none; }
  .err-banner {
    display: none;
    padding: 7px 12px;
    background: rgba(239, 68, 68, 0.16);
    border-bottom: 1px solid rgba(239, 68, 68, 0.45);
    color: #fecaca;
    font-size: 12px;
    font-family: var(--mono);
  }
  .err-banner.show { display: block; }

  /* 7-Motor Telemetry Table */
  .telem-wrap {
    overflow-x: auto;
  }
  table.telem {
    width: 100%;
    border-collapse: collapse;
    font-size: 12px;
    font-family: var(--mono);
    font-variant-numeric: tabular-nums;
  }
  table.telem th {
    text-align: left;
    padding: 7px 10px;
    font-weight: 600;
    color: var(--muted);
    background: var(--bg-elev);
    border-bottom: 1px solid var(--border);
    white-space: nowrap;
  }
  table.telem td {
    padding: 6px 10px;
    border-bottom: 1px solid rgba(36, 54, 88, 0.55);
    white-space: nowrap;
  }
  table.telem tr:last-child td { border-bottom: none; }
  table.telem tr:hover td { background: rgba(56, 189, 248, 0.05); }

  .tqe-cell {
    display: flex;
    align-items: center;
    gap: 8px;
  }
  .tqe-bar-track {
    position: relative;
    width: 78px;
    height: 8px;
    border-radius: 4px;
    background: #0a1020;
    border: 1px solid var(--border);
    overflow: hidden;
  }
  .tqe-bar-mid {
    position: absolute;
    left: 50%;
    top: 0;
    bottom: 0;
    width: 1px;
    background: rgba(148, 163, 184, 0.45);
  }
  .tqe-bar-fill {
    position: absolute;
    top: 0;
    bottom: 0;
    background: var(--accent);
  }
  .grav-tag {
    color: var(--muted);
    font-size: 11px;
  }
  .badge {
    display: inline-block;
    padding: 2px 7px;
    border-radius: 999px;
    font-size: 11px;
    font-weight: 600;
  }
  .badge-ok { background: rgba(34, 197, 94, 0.16); color: #86efac; border: 1px solid rgba(34, 197, 94, 0.45); }
  .badge-fault { background: rgba(239, 68, 68, 0.22); color: #fecaca; border: 1px solid rgba(239, 68, 68, 0.65); }
  .badge-mode { background: rgba(56, 189, 248, 0.12); color: #bae6fd; border: 1px solid rgba(56, 189, 248, 0.35); }

  /* Camera Panel */
  .cam-grid {
    display: grid;
    grid-template-columns: 1fr;
    gap: 12px;
    padding: 12px;
    flex: 1;
    align-content: start;
  }
  .cam-grid.grid-2x2 {
    grid-template-columns: repeat(2, minmax(0, 1fr));
  }
  .cam-card {
    background: var(--bg-elev);
    border: 1px solid var(--border);
    border-radius: 8px;
    overflow: hidden;
    display: flex;
    flex-direction: column;
  }
  .cam-hd {
    display: flex;
    align-items: center;
    justify-content: space-between;
    gap: 6px;
    padding: 7px 10px;
    background: rgba(17, 27, 49, 0.9);
    border-bottom: 1px solid var(--border);
    font-size: 11.5px;
  }
  .cam-title {
    display: flex;
    align-items: center;
    gap: 6px;
    font-family: var(--mono);
    overflow: hidden;
    text-overflow: ellipsis;
    white-space: nowrap;
  }
  .cam-actions {
    display: flex;
    align-items: center;
    gap: 6px;
    flex-shrink: 0;
  }
  .cam-link {
    color: var(--accent);
    text-decoration: none;
    font-size: 11px;
    font-family: var(--mono);
  }
  .cam-link:hover { text-decoration: underline; }
  .cam-body {
    position: relative;
    background: #050811;
    aspect-ratio: 4 / 3;
    display: flex;
    align-items: center;
    justify-content: center;
    overflow: hidden;
  }
  .cam-body img {
    width: 100%;
    height: 100%;
    object-fit: contain;
    display: block;
  }
  .cam-overlay {
    position: absolute;
    inset: 0;
    display: none;
    flex-direction: column;
    align-items: center;
    justify-content: center;
    gap: 6px;
    background: rgba(5, 8, 17, 0.84);
    color: #fca5a5;
    font-size: 12px;
    font-family: var(--mono);
    text-align: center;
    padding: 12px;
  }
  .cam-overlay.show { display: flex; }
  .cam-empty {
    padding: 36px 16px;
    text-align: center;
    color: var(--muted);
    font-size: 13px;
  }

  /* Toast */
  #toast {
    position: fixed;
    right: 18px;
    bottom: 18px;
    max-width: 460px;
    background: #0f1f3d;
    border: 1px solid var(--accent);
    color: var(--text);
    padding: 10px 14px;
    border-radius: 8px;
    font-size: 12px;
    font-family: var(--mono);
    box-shadow: 0 8px 28px rgba(0, 0, 0, 0.55);
    opacity: 0;
    transform: translateY(10px);
    transition: opacity 0.2s, transform 0.2s;
    pointer-events: none;
    z-index: 99;
    word-break: break-all;
  }
  #toast.show { opacity: 1; transform: translateY(0); }
</style>
</head>
<body>
<header>
  <div class="brand">
    <div class="brand-logo"></div>
    <div>
      <h1>Panthera-HT 实时 3D 数字孪生 &amp; 多机位监控</h1>
      <div class="brand-sub" id="sessionLabel">Session: loading...</div>
    </div>
  </div>
  <div class="header-right">
    <span class="pill" id="connPill"><span class="pill-dot"></span><span id="connText">CONNECTING...</span></span>
    <span class="pill" id="camCountPill">摄像头: 0 路</span>
    <button class="btn btn-primary" id="btnSnapshot">保存同步快照</button>
  </div>
</header>

<div class="err-banner" id="errBanner"></div>

<main>
  <!-- Left Column (64%): 3D Viewport + 7-Motor Telemetry -->
  <section class="col-left">
    <div class="card viewport-card">
      <div class="card-hd">
        <span>3D 工作空间 &amp; 实时机械臂数字孪生</span>
        <span class="card-hd-sub" id="bboxLabel">BBox: --</span>
      </div>
      <div class="toolbar">
        <div class="btn-group">
          <button class="btn btn-sm" id="viewIso">等轴测</button>
          <button class="btn btn-sm" id="viewXY">俯视 XY</button>
          <button class="btn btn-sm" id="viewXZ">正视 XZ</button>
          <button class="btn btn-sm" id="viewYZ">侧视 YZ</button>
          <button class="btn btn-sm" id="btnClearTrail">清除轨迹</button>
        </div>
        <div class="toggles" id="toggleBar">
          <label class="chk"><input type="checkbox" id="chkGrid" checked />桌面网格 Z=0</label>
          <label class="chk"><input type="checkbox" id="chkTrail" checked />实时轨迹</label>
        </div>
      </div>
      <div class="canvas-wrap">
        <canvas id="canvas3d"></canvas>
        <div class="hud-box">
          <div class="hud-title">Live Gripper TCP (mm)</div>
          <div class="hud-xyz" id="hudXyz">X:   0.0  Y:   0.0  Z:   0.0</div>
          <div class="hud-sub" id="hudZAxis">Z-axis: [0.00, 0.00, 1.00]</div>
        </div>
        <div class="hud-motion-badge" id="hudMotionBadge">
          <span class="hud-motion-dot"></span>
          <span id="hudMotionText">HOLDING</span>
        </div>
        <div class="hud-hint">左键拖拽旋转 · 右键拖拽平移 · 滚轮缩放</div>
      </div>
    </div>

    <div class="card" id="controlCard">
      <div class="card-hd">
        <span>实机安全操控 (Pinocchio 碰撞与桌面高度实时预检)</span>
        <span class="pill" id="ctrlArmPill" style="padding:2px 9px;font-size:11px;">
          <span class="pill-dot" id="ctrlArmDot"></span>
          <span id="ctrlArmPillText">🔒 已锁定（只读）</span>
        </span>
      </div>
      <div class="ctrl-body">
        <div class="ctrl-row">
          <button class="btn btn-sm btn-arm-locked" id="btnArm">🔓 解锁实机操控</button>
          <span class="ctrl-sep"></span>
          <div class="seg-group" id="velGroup" title="运动峰值速度上限 (rad/s)">
            <button class="seg-btn" data-vel="0.08">极慢 0.08</button>
            <button class="seg-btn active" data-vel="0.15">慢速 0.15</button>
            <button class="seg-btn" data-vel="0.25">中速 0.25</button>
          </div>
          <span class="ctrl-sep"></span>
          <button class="btn btn-sm ctrl-arm-req" id="btnUnfold" disabled>安全展开</button>
          <button class="btn btn-sm ctrl-arm-req" id="btnCenter" disabled>回中心位</button>
          <button class="btn btn-sm" id="btnFold" disabled>平稳折回</button>
          <button class="btn btn-sm ctrl-arm-req" id="btnGripOpen" disabled>张开夹爪</button>
          <button class="btn btn-sm ctrl-arm-req" id="btnGripClose" disabled>合拢夹爪</button>
          <button class="btn btn-sm btn-warn" id="btnHoldStop" disabled>⏸ 悬停暂停</button>
          <button class="btn btn-sm btn-danger" id="btnBrake" title="警告：切阻尼会卸力，请确保下方有支撑">🛑 切阻尼</button>
        </div>

        <div class="jog-row">
          <div class="seg-group" id="stepGroup" title="单次点动步长">
            <button class="seg-btn" data-step="2">2°</button>
            <button class="seg-btn active" data-step="5">5°</button>
            <button class="seg-btn" data-step="10">10°</button>
            <button class="seg-btn" data-step="15">15°</button>
          </div>
          <div class="jog-grid" id="jogGrid"></div>
        </div>

        <div class="ctrl-status-bar">
          <span class="ctrl-status-main">
            <span class="pill-dot" id="ctrlStatusDot" style="background:var(--muted);"></span>
            <span id="ctrlStatusText">只读监控中</span>
          </span>
          <span class="ctrl-err-text" id="ctrlErrText"></span>
        </div>
      </div>
    </div>

    <div class="card">
      <div class="card-hd">
        <span>7 轴电机实时遥测 (含 Pinocchio 重力力矩)</span>
        <span class="card-hd-sub" id="telemStamp">--</span>
      </div>
      <div class="telem-wrap">
        <table class="telem">
          <thead>
            <tr>
              <th>电机</th>
              <th>角度 (°)</th>
              <th>弧度 (rad)</th>
              <th>速度 (rad/s)</th>
              <th>实测力矩 / 理论重力 (Nm)</th>
              <th>Mode</th>
              <th>Fault</th>
            </tr>
          </thead>
          <tbody id="motorTableBody"></tbody>
        </table>
      </div>
    </div>
  </section>

  <!-- Right Column (36%): Multi-Camera Panel -->
  <section class="col-right">
    <div class="card" style="flex:1;">
      <div class="card-hd">
        <span>MaixCAM2 实时多机位画面</span>
        <span class="card-hd-sub" id="camLayoutLabel">布局: 自动</span>
      </div>
      <div class="cam-grid" id="camGrid">
        <div class="cam-empty">正在加载摄像头配置...</div>
      </div>
    </div>
  </section>
</main>

<div id="toast"></div>

<script>
(() => {
  const JOINT_COLORS = {
    "1": [239, 68, 68],
    "2": [249, 115, 22],
    "3": [234, 179, 8],
    "4": [34, 197, 94],
    "5": [59, 130, 246],
    "6": [168, 85, 247]
  };
  const ARM_CHAIN = [
    "base_link", "link1", "link2", "link3", "link4", "link5", "link6", "gripper_center_link"
  ];
  const LINK_RADII = [10, 9, 8.5, 7.5, 6.5, 5.5, 4.5];
  const MAX_TRAIL = 260;

  let initData = {
    session_id: "none",
    orbits: {},
    bbox_mm: { min: [-400, -400, 0], max: [400, 400, 600] },
    cameras: [],
    live_mode: false,
    max_torque: [21, 36, 36, 21, 10, 10, 5]
  };
  let liveState = null;
  let trail = [];
  let inFlight = false;
  let toastTimer = null;

  // Visibility flags
  const orbitVis = { "1": true, "2": true, "3": true, "4": true, "5": true, "6": true };
  let showGrid = true;
  let showTrail = true;

  // 3D Camera state
  let center = [0, 0, 240];
  let span = 820;
  let yaw = -0.78;
  let pitch = 0.44;
  let zoom = 1.08;
  let panX = 0;
  let panY = 0;

  const canvas = document.getElementById("canvas3d");
  const ctx = canvas.getContext("2d");

  function showToast(msg, isError = false) {
    const el = document.getElementById("toast");
    el.textContent = msg;
    el.style.borderColor = isError ? "#ef4444" : "#38bdf8";
    el.classList.add("show");
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => el.classList.remove("show"), 4200);
  }

  function resizeCanvas() {
    const rect = canvas.parentElement.getBoundingClientRect();
    const dpr = window.devicePixelRatio || 1;
    const w = Math.max(100, Math.floor(rect.width));
    const h = Math.max(100, Math.floor(rect.height));
    if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
      canvas.width = Math.floor(w * dpr);
      canvas.height = Math.floor(h * dpr);
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    }
  }
  new ResizeObserver(resizeCanvas).observe(canvas.parentElement);
  window.addEventListener("resize", resizeCanvas);

  function project(x, y, z) {
    const w = canvas.clientWidth || 640;
    const h = canvas.clientHeight || 420;
    const dx = x - center[0];
    const dy = y - center[1];
    const dz = z - center[2];
    const cy = Math.cos(yaw), sy = Math.sin(yaw);
    const cp = Math.cos(pitch), sp = Math.sin(pitch);
    const rx = dx * cy - dy * sy;
    const ry = dx * sy + dy * cy;
    const rz = dz;
    const py = ry * cp - rz * sp;
    const pz = ry * sp + rz * cp;
    const dist = span * 2.15;
    const f = (Math.min(w, h) * 0.88 * zoom) / Math.max(140, dist - py);
    return [w * 0.5 + panX + rx * f, h * 0.5 + panY - pz * f, py, f];
  }

  function drawLine3D(a, b, color, width = 1.5, dash = null) {
    const p1 = project(a[0], a[1], a[2]);
    const p2 = project(b[0], b[1], b[2]);
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = width;
    ctx.lineCap = "round";
    if (dash) ctx.setLineDash(dash);
    ctx.beginPath();
    ctx.moveTo(p1[0], p1[1]);
    ctx.lineTo(p2[0], p2[1]);
    ctx.stroke();
    ctx.restore();
  }

  function drawShadedLink(a, b, widthPx, bodyColor, highlightColor) {
    const p1 = project(a[0], a[1], a[2]);
    const p2 = project(b[0], b[1], b[2]);
    const scaleBoost = Math.max(0.65, Math.min(1.6, ((p1[3] + p2[3]) * 0.5) * 1.45));
    const lw = Math.max(2.5, widthPx * scaleBoost);

    ctx.save();
    ctx.lineCap = "round";
    // Outer dark casing
    ctx.strokeStyle = "rgba(5, 9, 20, 0.92)";
    ctx.lineWidth = lw + 3.2;
    ctx.beginPath();
    ctx.moveTo(p1[0], p1[1]);
    ctx.lineTo(p2[0], p2[1]);
    ctx.stroke();

    // Metallic body
    ctx.strokeStyle = bodyColor;
    ctx.lineWidth = lw;
    ctx.beginPath();
    ctx.moveTo(p1[0], p1[1]);
    ctx.lineTo(p2[0], p2[1]);
    ctx.stroke();

    // Specular ridge
    ctx.strokeStyle = highlightColor;
    ctx.lineWidth = Math.max(1.2, lw * 0.28);
    ctx.beginPath();
    ctx.moveTo(p1[0], p1[1]);
    ctx.lineTo(p2[0], p2[1]);
    ctx.stroke();
    ctx.restore();
  }

  function drawBasePedestal() {
    const r = 64, h = 52, segs = 16;
    const bot = [], top = [];
    for (let i = 0; i < segs; i++) {
      const th = (i / segs) * Math.PI * 2;
      const cx = Math.cos(th) * r, cy = Math.sin(th) * r;
      bot.push(project(cx, cy, 0));
      top.push(project(cx * 0.88, cy * 0.88, h));
    }
    ctx.save();
    // Base shadow disc
    ctx.fillStyle = "rgba(3, 6, 14, 0.72)";
    ctx.beginPath();
    bot.forEach((p, i) => (i === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
    ctx.closePath();
    ctx.fill();
    ctx.strokeStyle = "rgba(56, 189, 248, 0.32)";
    ctx.lineWidth = 1.2;
    ctx.stroke();

    // Vertical ribs
    ctx.strokeStyle = "rgba(100, 116, 139, 0.35)";
    ctx.lineWidth = 1;
    for (let i = 0; i < segs; i += 2) {
      ctx.beginPath();
      ctx.moveTo(bot[i][0], bot[i][1]);
      ctx.lineTo(top[i][0], top[i][1]);
      ctx.stroke();
    }

    // Top flange
    ctx.fillStyle = "rgba(30, 41, 59, 0.92)";
    ctx.beginPath();
    top.forEach((p, i) => (i === 0 ? ctx.moveTo(p[0], p[1]) : ctx.lineTo(p[0], p[1])));
    ctx.closePath();
    ctx.fill();
    ctx.strokeStyle = "rgba(148, 163, 184, 0.6)";
    ctx.lineWidth = 1.4;
    ctx.stroke();
    ctx.restore();
  }

  function drawScene() {
    const w = canvas.clientWidth, h = canvas.clientHeight;
    if (!w || !h) return;
    ctx.clearRect(0, 0, w, h);

    // 1. Tabletop Z=0 grid
    if (showGrid) {
      const gStep = 100, gMax = 600;
      for (let v = -gMax; v <= gMax; v += gStep) {
        const col = v === 0 ? "rgba(148,163,184,0.22)" : "rgba(148,163,184,0.09)";
        drawLine3D([v, -gMax, 0], [v, gMax, 0], col, 1);
        drawLine3D([-gMax, v, 0], [gMax, v, 0], col, 1);
      }
      // Concentric reach circles on Z=0
      [250, 500].forEach(rad => {
        ctx.save();
        ctx.strokeStyle = "rgba(56, 189, 248, 0.14)";
        ctx.lineWidth = 1;
        ctx.beginPath();
        for (let i = 0; i <= 48; i++) {
          const th = (i / 48) * Math.PI * 2;
          const p = project(Math.cos(th) * rad, Math.sin(th) * rad, 0);
          if (i === 0) ctx.moveTo(p[0], p[1]);
          else ctx.lineTo(p[0], p[1]);
        }
        ctx.stroke();
        ctx.restore();
      });
    }

    // World origin axes
    drawLine3D([0, 0, 0], [260, 0, 0], "rgba(239,68,68,0.75)", 2);
    drawLine3D([0, 0, 0], [0, 260, 0], "rgba(34,197,94,0.75)", 2);
    drawLine3D([0, 0, 0], [0, 0, 260], "rgba(59,130,246,0.75)", 2);
    [["X", [280, 0, 0], "#f87171"], ["Y", [0, 280, 0], "#4ade80"], ["Z", [0, 0, 280], "#60a5fa"]].forEach(([lbl, pt, col]) => {
      const p = project(pt[0], pt[1], pt[2]);
      ctx.fillStyle = col;
      ctx.font = "bold 11px ui-monospace, monospace";
      ctx.fillText(lbl, p[0] + 3, p[1] + 4);
    });

    // 2. Modeling session 6-axis workspace orbits (semi-transparent)
    for (let j = 1; j <= 6; j++) {
      const k = String(j);
      if (!orbitVis[k]) continue;
      const pts = (initData.orbits && initData.orbits[k]) || [];
      if (pts.length < 2) continue;
      const c = JOINT_COLORS[k];
      ctx.save();
      ctx.strokeStyle = `rgba(${c[0]},${c[1]},${c[2]},0.36)`;
      ctx.lineWidth = 1.8;
      ctx.beginPath();
      for (let i = 0; i < pts.length; i++) {
        const p = project(pts[i][0], pts[i][1], pts[i][2]);
        if (i === 0) ctx.moveTo(p[0], p[1]);
        else ctx.lineTo(p[0], p[1]);
      }
      ctx.stroke();
      ctx.restore();
    }

    // 3. Live gripper trail
    if (showTrail && trail.length >= 2) {
      ctx.save();
      ctx.lineCap = "round";
      for (let i = 1; i < trail.length; i++) {
        const alpha = 0.12 + 0.78 * (i / trail.length);
        const p1 = project(trail[i - 1][0], trail[i - 1][1], trail[i - 1][2]);
        const p2 = project(trail[i][0], trail[i][1], trail[i][2]);
        ctx.strokeStyle = `rgba(56, 189, 248, ${alpha.toFixed(3)})`;
        ctx.lineWidth = 1.4 + 1.6 * (i / trail.length);
        ctx.beginPath();
        ctx.moveTo(p1[0], p1[1]);
        ctx.lineTo(p2[0], p2[1]);
        ctx.stroke();
      }
      ctx.restore();
    }

    // 4. Live Panthera-HT 3D robot arm
    drawBasePedestal();

    if (liveState && liveState.links_mm) {
      const lm = liveState.links_mm;
      const chainPts = ARM_CHAIN.map(name => lm[name]).filter(Boolean);

      // Floor drop-line from TCP to Z=0 for spatial depth perception
      const tcp = lm["gripper_center_link"];
      if (tcp) {
        drawLine3D(tcp, [tcp[0], tcp[1], 0], "rgba(56, 189, 248, 0.28)", 1.2, [4, 4]);
        const gp = project(tcp[0], tcp[1], 0);
        ctx.fillStyle = "rgba(56, 189, 248, 0.55)";
        ctx.beginPath();
        ctx.arc(gp[0], gp[1], 3.2, 0, Math.PI * 2);
        ctx.fill();
      }

      // Draw arm links
      for (let i = 0; i < chainPts.length - 1; i++) {
        const isLast = i === chainPts.length - 2;
        const body = isLast ? "#38bdf8" : (i % 2 === 0 ? "#cbd5e1" : "#94a3b8");
        const hi = isLast ? "#e0f2fe" : "#f8fafc";
        drawShadedLink(chainPts[i], chainPts[i + 1], LINK_RADII[i] || 5, body, hi);
      }

      // Draw gripper palm + parallel jaw fingers (gripper_L_link, gripper_R_link)
      const gL = lm["gripper_L_link"];
      const gR = lm["gripper_R_link"];
      const link6 = lm["link6"];
      if (tcp && gL && gR) {
        const xAxis = (liveState.gripper_axes && liveState.gripper_axes.x) || [1, 0, 0];
        // Modulate visual jaw spread slightly from live gripper motor pos (or use exact L/R links)
        const baseL = [gL[0] - xAxis[0] * 48, gL[1] - xAxis[1] * 48, gL[2] - xAxis[2] * 48];
        const baseR = [gR[0] - xAxis[0] * 48, gR[1] - xAxis[1] * 48, gR[2] - xAxis[2] * 48];
        // Palm bar
        drawShadedLink(baseL, baseR, 5.2, "#64748b", "#e2e8f0");
        // Left & Right fingers to exact Pinocchio gripper_L_link & gripper_R_link
        drawShadedLink(baseL, gL, 4.4, "#22d3ee", "#ecfeff");
        drawShadedLink(baseR, gR, 4.4, "#22d3ee", "#ecfeff");
        // Finger tip markers
        [gL, gR].forEach(fp => {
          const p = project(fp[0], fp[1], fp[2]);
          ctx.fillStyle = "#67e8f9";
          ctx.beginPath();
          ctx.arc(p[0], p[1], 3.4, 0, Math.PI * 2);
          ctx.fill();
        });
      }

      // Draw live gripper orientation triad (including gripper_z_axis)
      if (tcp && liveState.gripper_axes) {
        const ax = liveState.gripper_axes;
        const len = 58;
        const add = (p, v, s) => [p[0] + v[0] * s, p[1] + v[1] * s, p[2] + v[2] * s];
        if (ax.x) drawLine3D(tcp, add(tcp, ax.x, len), "#ef4444", 2.0);
        if (ax.y) drawLine3D(tcp, add(tcp, ax.y, len * 0.8), "#22c55e", 2.0);
        if (ax.z) drawLine3D(tcp, add(tcp, ax.z, len), "#38bdf8", 2.4);
      }

      // Draw glowing joint nodes + J1..J6 & TCP labels
      const labels = [
        ["link1", "J1", "1"],
        ["link2", "J2", "2"],
        ["link3", "J3", "3"],
        ["link4", "J4", "4"],
        ["link5", "J5", "5"],
        ["link6", "J6", "6"],
        ["gripper_center_link", "TCP", null],
      ];
      labels.forEach(([key, lbl, jKey]) => {
        const pt = lm[key];
        if (!pt) return;
        const p = project(pt[0], pt[1], pt[2]);
        const c = jKey ? JOINT_COLORS[jKey] : [56, 189, 248];
        const colStr = `rgb(${c[0]},${c[1]},${c[2]})`;

        ctx.save();
        ctx.shadowColor = colStr;
        ctx.shadowBlur = 11;
        ctx.fillStyle = colStr;
        ctx.beginPath();
        ctx.arc(p[0], p[1], jKey ? 5.2 : 5.8, 0, Math.PI * 2);
        ctx.fill();
        ctx.shadowBlur = 0;

        ctx.strokeStyle = "#0b1120";
        ctx.lineWidth = 1.6;
        ctx.stroke();

        ctx.fillStyle = "#f8fafc";
        ctx.font = "bold 11px ui-monospace, monospace";
        ctx.fillText(lbl, p[0] + 8, p[1] - 6);
        ctx.restore();
      });
    }
  }

  function renderLoop() {
    drawScene();
    requestAnimationFrame(renderLoop);
  }

  // Camera mouse interactions (left-drag orbit, right-drag pan, wheel zoom)
  let dragMode = null;
  let lastX = 0, lastY = 0;
  canvas.addEventListener("contextmenu", e => e.preventDefault());
  canvas.addEventListener("mousedown", e => {
    dragMode = e.button === 2 ? "pan" : "orbit";
    lastX = e.clientX;
    lastY = e.clientY;
  });
  window.addEventListener("mouseup", () => { dragMode = null; });
  window.addEventListener("mousemove", e => {
    if (!dragMode) return;
    const dx = e.clientX - lastX;
    const dy = e.clientY - lastY;
    lastX = e.clientX;
    lastY = e.clientY;
    if (dragMode === "orbit") {
      yaw += dx * 0.008;
      pitch = Math.max(-1.52, Math.min(1.52, pitch + dy * 0.008));
    } else if (dragMode === "pan") {
      panX += dx;
      panY += dy;
    }
  });
  canvas.addEventListener("wheel", e => {
    e.preventDefault();
    zoom = Math.max(0.3, Math.min(5.0, zoom * (e.deltaY > 0 ? 0.9 : 1.11)));
  }, { passive: false });

  // View presets
  document.getElementById("viewIso").onclick = () => { yaw = -0.78; pitch = 0.44; zoom = 1.08; panX = 0; panY = 0; };
  document.getElementById("viewXY").onclick = () => { yaw = 0.0; pitch = 1.52; zoom = 1.05; panX = 0; panY = 0; };
  document.getElementById("viewXZ").onclick = () => { yaw = 0.0; pitch = 0.0; zoom = 1.08; panX = 0; panY = 0; };
  document.getElementById("viewYZ").onclick = () => { yaw = -Math.PI / 2; pitch = 0.0; zoom = 1.08; panX = 0; panY = 0; };
  document.getElementById("btnClearTrail").onclick = () => { trail = []; };
  document.getElementById("chkGrid").onchange = e => { showGrid = e.target.checked; };
  document.getElementById("chkTrail").onchange = e => { showTrail = e.target.checked; };

  // Build J1..J6 orbit checkboxes
  const toggleBar = document.getElementById("toggleBar");
  for (let j = 1; j <= 6; j++) {
    const k = String(j);
    const c = JOINT_COLORS[k];
    const lbl = document.createElement("label");
    lbl.className = "chk";
    lbl.innerHTML = `<input type="checkbox" checked data-joint="${k}" /><span class="swatch" style="background:rgb(${c.join(",")})"></span>J${j}`;
    lbl.querySelector("input").onchange = e => { orbitVis[k] = e.target.checked; };
    toggleBar.appendChild(lbl);
  }

  // Build motor table rows once, update cells smoothly
  function initMotorTable() {
    const tbody = document.getElementById("motorTableBody");
    tbody.innerHTML = "";
    const names = ["J1", "J2", "J3", "J4", "J5", "J6", "Gripper"];
    for (let i = 0; i < 7; i++) {
      const c = JOINT_COLORS[String(i + 1)] || [56, 189, 248];
      const tr = document.createElement("tr");
      tr.id = `m-row-${i}`;
      tr.innerHTML = `
        <td><span class="swatch" style="background:rgb(${c.join(",")});margin-right:6px;"></span><strong>${names[i]}</strong> <span style="color:var(--muted)">#${i + 1}</span></td>
        <td class="m-deg">--</td>
        <td class="m-rad">--</td>
        <td class="m-vel">--</td>
        <td>
          <div class="tqe-cell">
            <span class="m-tqe" style="min-width:58px;display:inline-block;">--</span>
            <div class="tqe-bar-track"><div class="tqe-bar-mid"></div><div class="tqe-bar-fill"></div></div>
            <span class="grav-tag m-grav">G:--</span>
          </div>
        </td>
        <td><span class="badge badge-mode m-mode">--</span></td>
        <td><span class="badge badge-ok m-fault">0x00</span></td>
      `;
      tbody.appendChild(tr);
    }
  }

  function updateMotorTable(state) {
    const motors = state.motors || [];
    const maxTqe = initData.max_torque || [21, 36, 36, 21, 10, 10, 5];
    for (let i = 0; i < Math.min(7, motors.length); i++) {
      const m = motors[i];
      const tr = document.getElementById(`m-row-${i}`);
      if (!tr) continue;
      tr.querySelector(".m-deg").textContent = `${m.pos_deg >= 0 ? "+" : ""}${m.pos_deg.toFixed(1)}°`;
      tr.querySelector(".m-rad").textContent = `${m.pos_rad >= 0 ? "+" : ""}${m.pos_rad.toFixed(3)}`;
      tr.querySelector(".m-vel").textContent = `${m.vel >= 0 ? "+" : ""}${m.vel.toFixed(3)}`;
      tr.querySelector(".m-tqe").textContent = `${m.torque >= 0 ? "+" : ""}${m.torque.toFixed(2)}`;
      tr.querySelector(".m-grav").textContent = i < 6 ? `G:${m.gravity_tqe >= 0 ? "+" : ""}${m.gravity_tqe.toFixed(2)}` : "G:--";

      const limit = Math.max(1.0, maxTqe[i] || 10.0);
      const ratio = Math.max(-1, Math.min(1, m.torque / limit));
      const fill = tr.querySelector(".tqe-bar-fill");
      if (ratio >= 0) {
        fill.style.left = "50%";
        fill.style.width = `${(ratio * 50).toFixed(1)}%`;
        fill.style.background = Math.abs(ratio) > 0.7 ? "#f59e0b" : "#38bdf8";
      } else {
        const pct = Math.abs(ratio) * 50;
        fill.style.left = `${(50 - pct).toFixed(1)}%`;
        fill.style.width = `${pct.toFixed(1)}%`;
        fill.style.background = Math.abs(ratio) > 0.7 ? "#f59e0b" : "#a855f7";
      }

      tr.querySelector(".m-mode").textContent = String(m.mode);
      const fEl = tr.querySelector(".m-fault");
      const fHex = "0x" + Number(m.fault || 0).toString(16).toUpperCase().padStart(2, "0");
      fEl.textContent = fHex;
      fEl.className = "badge m-fault " + (m.fault ? "badge-fault" : "badge-ok");
    }

    const dtStr = state.ts ? new Date(state.ts * 1000).toLocaleTimeString("zh-CN", { hour12: false }) : "--";
    document.getElementById("telemStamp").textContent = `更新: ${dtStr} (${(state.poll_hz || 0).toFixed(1)} Hz)`;
  }

  function updateHeaderAndHud(state) {
    const pill = document.getElementById("connPill");
    const txt = document.getElementById("connText");
    const errEl = document.getElementById("errBanner");
    const hz = (state.poll_hz || 0).toFixed(1);

    if (state.live_mode && state.connected) {
      pill.className = "pill online";
      txt.textContent = `ONLINE · ${state.port || "USB"} · ${hz} Hz`;
      errEl.classList.remove("show");
    } else if (!state.live_mode) {
      pill.className = "pill offline";
      txt.textContent = `OFFLINE SIM · ${hz} Hz`;
      errEl.classList.remove("show");
    } else {
      pill.className = "pill error";
      txt.textContent = `OFFLINE · ${state.port || "NO PORT"} · 0.0 Hz`;
      errEl.textContent = `串口连接异常 (监控保持运行): ${state.error || "未知错误"}`;
      errEl.classList.add("show");
    }

    const xyz = state.gripper_xyz_mm || [0, 0, 0];
    document.getElementById("hudXyz").textContent =
      `X: ${xyz[0].toFixed(1).padStart(6)}  Y: ${xyz[1].toFixed(1).padStart(6)}  Z: ${xyz[2].toFixed(1).padStart(6)}`;
    const zax = state.gripper_z_axis || [0, 0, 1];
    document.getElementById("hudZAxis").textContent =
      `Z-axis: [${zax[0].toFixed(2)}, ${zax[1].toFixed(2)}, ${zax[2].toFixed(2)}]`;

    updateControlPanel(state.control || null);
  }

  let jogStepDeg = 5;
  let lastControl = { armed: false, control_active: false, busy: false, vel_cap: 0.15, status: "只读监控中", last_error: null };

  function initJogGrid() {
    const grid = document.getElementById("jogGrid");
    grid.innerHTML = "";
    for (let j = 1; j <= 6; j++) {
      const c = JOINT_COLORS[String(j)];
      const cell = document.createElement("div");
      cell.className = "jog-cell";
      cell.innerHTML = `
        <span class="jog-lbl"><span class="swatch" style="background:rgb(${c.join(",")})"></span>J${j}</span>
        <span style="display:inline-flex;gap:3px;">
          <button class="jog-btn ctrl-arm-req" data-jog="${j}" data-dir="-1" disabled>−</button>
          <button class="jog-btn ctrl-arm-req" data-jog="${j}" data-dir="1" disabled>+</button>
        </span>
      `;
      grid.appendChild(cell);
    }
    grid.querySelectorAll(".jog-btn").forEach(btn => {
      btn.onclick = () => {
        const j = Number(btn.dataset.jog);
        const dir = Number(btn.dataset.dir);
        sendCmd({ action: "jog", joint: j, delta_deg: dir * jogStepDeg });
      };
    });
  }

  async function sendCmd(payload) {
    try {
      const resp = await fetch("/api/cmd", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(payload),
      });
      const data = await resp.json().catch(() => ({}));
      if (data.control) {
        updateControlPanel(data.control);
      }
      if (!resp.ok || data.ok === false) {
        const msg = data.error || `操控指令被拒绝 (HTTP ${resp.status})`;
        document.getElementById("ctrlErrText").textContent = msg;
        showToast(msg, true);
      } else {
        if (payload.action === "arm") {
          showToast(payload.enabled ? "已解锁实机操控（含 Pinocchio 实时安全预检）" : "已锁定为只读监控（高举姿态将保持悬停）");
        } else if (payload.action === "brake") {
          showToast("已发送切阻尼指令（卸力模式）", true);
        } else if (payload.action === "hold_stop") {
          showToast("已悬停暂停在当前位置");
        }
      }
      return data;
    } catch (err) {
      showToast(`操控请求异常: ${err}`, true);
      return null;
    }
  }

  function updateControlPanel(ctrl) {
    if (!ctrl) return;
    lastControl = ctrl;
    const armed = !!ctrl.armed;
    const active = !!ctrl.control_active;
    const busy = !!ctrl.busy;

    const btnArm = document.getElementById("btnArm");
    const armPill = document.getElementById("ctrlArmPill");
    const armPillText = document.getElementById("ctrlArmPillText");
    if (armed) {
      btnArm.textContent = "🔒 锁定为只读";
      btnArm.title = "点击重新锁定为只读（不会卸力）";
      btnArm.className = "btn btn-sm btn-arm-unlocked";
      armPill.className = "pill online";
      armPillText.textContent = "🔓 操控已解锁";
    } else {
      btnArm.textContent = "🔓 解锁实机操控";
      btnArm.title = "点击解锁实机操控";
      btnArm.className = "btn btn-sm btn-arm-locked";
      armPill.className = "pill";
      armPillText.textContent = "🔒 已锁定（只读）";
    }

    document.querySelectorAll(".ctrl-arm-req").forEach(el => {
      el.disabled = !armed;
    });
    document.getElementById("btnFold").disabled = !(armed || active);
    document.getElementById("btnHoldStop").disabled = !active;

    // Sync active velocity button
    const velVal = Number(ctrl.vel_cap || 0.15);
    document.querySelectorAll("#velGroup .seg-btn").forEach(btn => {
      const bv = Number(btn.dataset.vel);
      btn.classList.toggle("active", Math.abs(bv - velVal) < 0.015);
    });

    // Status bar & error
    const stDot = document.getElementById("ctrlStatusDot");
    const stText = document.getElementById("ctrlStatusText");
    const errText = document.getElementById("ctrlErrText");
    stText.textContent = `${ctrl.status || "只读监控中"} · 速度上限 ${velVal.toFixed(2)} rad/s`;
    if (ctrl.last_error) {
      errText.textContent = `⚠ ${ctrl.last_error}`;
    } else {
      errText.textContent = "";
    }
    if (busy) {
      stDot.style.background = "var(--accent)";
      stDot.style.boxShadow = "0 0 8px var(--accent)";
    } else if (active) {
      stDot.style.background = "var(--green)";
      stDot.style.boxShadow = "0 0 8px var(--green)";
    } else if (ctrl.status === "已切阻尼" || ctrl.last_error) {
      stDot.style.background = "var(--red)";
      stDot.style.boxShadow = "0 0 8px var(--red)";
    } else {
      stDot.style.background = "var(--muted)";
      stDot.style.boxShadow = "none";
    }

    // 3D Canvas HUD badge (HOLDING / MOVING)
    const hudBadge = document.getElementById("hudMotionBadge");
    const hudText = document.getElementById("hudMotionText");
    if (active) {
      hudBadge.className = "hud-motion-badge show " + (busy ? "moving" : "holding");
      hudText.textContent = busy ? "MOVING" : "HOLDING";
    } else {
      hudBadge.className = "hud-motion-badge";
    }
  }

  document.getElementById("btnArm").onclick = () => sendCmd({ action: "arm", enabled: !lastControl.armed });
  document.getElementById("btnUnfold").onclick = () => sendCmd({ action: "unfold" });
  document.getElementById("btnCenter").onclick = () => sendCmd({ action: "center" });
  document.getElementById("btnFold").onclick = () => sendCmd({ action: "fold" });
  document.getElementById("btnGripOpen").onclick = () => sendCmd({ action: "gripper", pos: 0.80 });
  document.getElementById("btnGripClose").onclick = () => sendCmd({ action: "gripper", pos: 0.04 });
  document.getElementById("btnHoldStop").onclick = () => sendCmd({ action: "hold_stop" });
  document.getElementById("btnBrake").onclick = () => {
    if (window.confirm("警告：切阻尼会卸力，高举的机械臂会坠落！请确保下方有支撑，确认切阻尼？")) {
      sendCmd({ action: "brake" });
    }
  };
  document.querySelectorAll("#velGroup .seg-btn").forEach(btn => {
    btn.onclick = () => sendCmd({ action: "set_vel", vel: Number(btn.dataset.vel) });
  });
  document.querySelectorAll("#stepGroup .seg-btn").forEach(btn => {
    btn.onclick = () => {
      jogStepDeg = Number(btn.dataset.step);
      document.querySelectorAll("#stepGroup .seg-btn").forEach(b => b.classList.toggle("active", b === btn));
    };
  });

  function buildCameraGrid(cameras) {
    const grid = document.getElementById("camGrid");
    const countPill = document.getElementById("camCountPill");
    const layoutLbl = document.getElementById("camLayoutLabel");

    countPill.textContent = `摄像头: ${cameras.length} 路启用`;
    grid.classList.toggle("grid-2x2", cameras.length >= 3);
    layoutLbl.textContent = cameras.length >= 3 ? "布局: 2×2 网格" : "布局: 1×2 纵向";

    if (!cameras.length) {
      grid.innerHTML = `<div class="cam-empty">cameras.json 中暂无已启用的 MaixCAM2 摄像头。</div>`;
      return;
    }

    grid.innerHTML = "";
    cameras.forEach(cam => {
      const card = document.createElement("div");
      card.className = "cam-card";
      const directUrl = `http://${cam.ip}:${cam.port}/mjpeg`;
      const proxyUrl = `/api/cam/${encodeURIComponent(cam.id)}/mjpeg`;
      card.innerHTML = `
        <div class="cam-hd">
          <div class="cam-title">
            <span class="pill-dot" id="dot-${cam.id}" style="background:var(--amber);"></span>
            <span title="${cam.id} · ${cam.name} · ${cam.ip}">${cam.id} · ${cam.name} · ${cam.ip}</span>
          </div>
          <div class="cam-actions">
            <a class="cam-link" href="${directUrl}" target="_blank" rel="noopener">MJPEG</a>
            <button class="btn btn-sm" id="reload-${cam.id}">刷新流</button>
          </div>
        </div>
        <div class="cam-body">
          <img id="img-${cam.id}" src="${proxyUrl}" alt="${cam.id}" />
          <div class="cam-overlay" id="ov-${cam.id}">
            <div>画面流中断或摄像头离线</div>
            <div style="color:var(--muted);font-size:11px;">${cam.ip}:${cam.port}</div>
          </div>
        </div>
      `;
      grid.appendChild(card);

      const img = card.querySelector(`#img-${cam.id}`);
      const dot = card.querySelector(`#dot-${cam.id}`);
      const ov = card.querySelector(`#ov-${cam.id}`);
      const reloadBtn = card.querySelector(`#reload-${cam.id}`);

      img.onload = () => {
        dot.style.background = "var(--green)";
        dot.style.boxShadow = "0 0 8px var(--green)";
        ov.classList.remove("show");
      };
      img.onerror = () => {
        dot.style.background = "var(--red)";
        dot.style.boxShadow = "0 0 8px var(--red)";
        ov.classList.add("show");
      };
      reloadBtn.onclick = () => {
        dot.style.background = "var(--amber)";
        dot.style.boxShadow = "none";
        ov.classList.remove("show");
        img.src = `${proxyUrl}?t=${Date.now()}`;
      };
    });
  }

  async function pollState() {
    if (inFlight) return;
    inFlight = true;
    try {
      const resp = await fetch("/api/state", { cache: "no-store" });
      if (!resp.ok) return;
      const st = await resp.json();
      liveState = st;

      if (st.gripper_xyz_mm && st.gripper_xyz_mm.length === 3) {
        const last = trail[trail.length - 1];
        const cur = st.gripper_xyz_mm;
        const dist = last
          ? Math.hypot(cur[0] - last[0], cur[1] - last[1], cur[2] - last[2])
          : 999;
        if (dist >= 1.2) {
          trail.push(cur);
          if (trail.length > MAX_TRAIL) trail.shift();
        }
      }
      updateHeaderAndHud(st);
      updateMotorTable(st);
    } catch (_) {
      // keep silent during transient poll errors
    } finally {
      inFlight = false;
    }
  }

  document.getElementById("btnSnapshot").onclick = async () => {
    const btn = document.getElementById("btnSnapshot");
    btn.disabled = true;
    btn.textContent = "正在保存...";
    try {
      const resp = await fetch("/api/snapshot", { method: "POST" });
      const data = await resp.json();
      if (resp.ok && data.ok) {
        const okCams = Object.values(data.cameras || {}).filter(v => !String(v).startsWith("ERROR:")).length;
        showToast(`已保存同步快照 (${okCams} 路画面 + 3D状态) -> ${data.snapshot_dir}`);
      } else {
        showToast(`快照失败: ${data.error || resp.status}`, true);
      }
    } catch (err) {
      showToast(`快照请求异常: ${err}`, true);
    } finally {
      btn.disabled = false;
      btn.textContent = "保存同步快照";
    }
  };

  async function boot() {
    initJogGrid();
    initMotorTable();
    resizeCanvas();
    try {
      const resp = await fetch("/api/init", { cache: "no-store" });
      initData = await resp.json();
      document.getElementById("sessionLabel").textContent =
        `模型会话: ${initData.session_id || "none"} · ${initData.live_mode ? "实机安全操控模式" : "离线仿真操控模式"}`;

      const bb = initData.bbox_mm || { min: [-400, -400, 0], max: [400, 400, 600] };
      document.getElementById("bboxLabel").textContent =
        `X:[${bb.min[0].toFixed(0)},${bb.max[0].toFixed(0)}] Y:[${bb.min[1].toFixed(0)},${bb.max[1].toFixed(0)}] Z:[${bb.min[2].toFixed(0)},${bb.max[2].toFixed(0)}] mm`;

      center = [
        (bb.min[0] + bb.max[0]) * 0.5,
        (bb.min[1] + bb.max[1]) * 0.5,
        Math.max(120, (bb.min[2] + bb.max[2]) * 0.5),
      ];
      span = Math.max(
        bb.max[0] - bb.min[0],
        bb.max[1] - bb.min[1],
        bb.max[2] - bb.min[2],
        480
      );

      buildCameraGrid(initData.cameras || []);
    } catch (err) {
      showToast(`初始化失败: ${err}`, true);
    }

    await pollState();
    setInterval(pollState, 66); // ~15 Hz
    requestAnimationFrame(renderLoop);
  }

  boot();
})();
</script>
</body>
</html>
"""


# ---------------------------------------------------------------------------
# HTTP Server & Request Handler
# ---------------------------------------------------------------------------
class DashboardServer(ThreadingHTTPServer):
    allow_reuse_address = True
    daemon_threads = True

    def __init__(
        self,
        server_address: Tuple[str, int],
        handler_cls: type,
        worker: RobotTelemetryWorker,
        scene: Dict[str, Any],
        cameras: List[Dict[str, Any]],
        data_root: Path,
        live_mode: bool,
        max_torque: List[float],
    ) -> None:
        self.worker = worker
        self.scene = scene
        self.cameras = cameras
        self.camera_map = {c["id"]: c for c in cameras}
        self.data_root = data_root
        self.live_mode = live_mode
        self.max_torque = max_torque
        self.shutdown_event = threading.Event()
        super().__init__(server_address, handler_cls)


class DashboardHandler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"

    def log_message(self, fmt: str, *args: Any) -> None:
        # Suppress noisy 15 Hz /api/state logs; keep errors visible
        if args and isinstance(args[0], str) and "/api/state" in args[0]:
            return
        sys.stderr.write(f"[HTTP] {self.address_string()} - {fmt % args}\n")

    def _send_json(self, payload: Any, status: int = 200) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _send_html(self, html_text: str) -> None:
        body = html_text.encode("utf-8")
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def _handle_cam_frame(self, cam_id: str) -> None:
        srv: DashboardServer = self.server  # type: ignore[assignment]
        cam = srv.camera_map.get(cam_id)
        if cam is None:
            self._send_json({"error": f"Unknown camera: {cam_id}"}, status=404)
            return
        jpg, err = fetch_camera_jpeg(cam, timeout_s=3.0)
        if jpg is None:
            self._send_json({"error": err or "Camera fetch failed"}, status=502)
            return
        self.send_response(HTTPStatus.OK)
        self.send_header("Content-Type", "image/jpeg")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(jpg)))
        self.end_headers()
        self.wfile.write(jpg)

    def _handle_cam_mjpeg(self, cam_id: str) -> None:
        srv: DashboardServer = self.server  # type: ignore[assignment]
        cam = srv.camera_map.get(cam_id)
        if cam is None:
            self._send_json({"error": f"Unknown camera: {cam_id}"}, status=404)
            return

        url = f"http://{cam['ip']}:{cam['port']}/mjpeg"
        req = urllib.request.Request(url, headers={"User-Agent": "Panthera3D-Dashboard/1.0"})
        upstream = None
        try:
            upstream = NO_PROXY_OPENER.open(req, timeout=5.0)
            ctype = upstream.headers.get("Content-Type") or "multipart/x-mixed-replace; boundary=frame"
            self.send_response(HTTPStatus.OK)
            self.send_header("Content-Type", ctype)
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate")
            self.send_header("Connection", "close")
            self.end_headers()

            while not srv.shutdown_event.is_set():
                chunk = upstream.read(8192)
                if not chunk:
                    break
                self.wfile.write(chunk)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, TimeoutError):
            pass
        except Exception as exc:
            if not self.wfile.closed:
                try:
                    self._send_json({"error": f"MJPEG upstream error: {exc}"}, status=502)
                except Exception:
                    pass
        finally:
            self.close_connection = True
            if upstream is not None:
                try:
                    upstream.close()
                except Exception:
                    pass

    def do_GET(self) -> None:
        srv: DashboardServer = self.server  # type: ignore[assignment]
        path = urllib.parse.urlsplit(self.path).path

        if path == "/" or path == "/index.html":
            self._send_html(DASHBOARD_HTML)
            return

        if path == "/api/init":
            self._send_json(
                {
                    "session_id": srv.scene["session_id"],
                    "orbits": srv.scene["orbits"],
                    "bbox_mm": srv.scene["bbox_mm"],
                    "cameras": srv.cameras,
                    "live_mode": srv.live_mode,
                    "joint_colors": JOINT_COLORS_RGB,
                    "joint_limits": {"lower": project_arm.LO, "upper": project_arm.HI},
                    "max_torque": srv.max_torque,
                }
            )
            return

        if path == "/api/state":
            self._send_json(srv.worker.get_state())
            return

        if path.startswith("/api/cam/"):
            parts = path.strip("/").split("/")
            if len(parts) == 4 and parts[0] == "api" and parts[1] == "cam":
                cam_id = urllib.parse.unquote(parts[2])
                action = parts[3]
                if action == "mjpeg":
                    self._handle_cam_mjpeg(cam_id)
                    return
                if action == "frame.jpg":
                    self._handle_cam_frame(cam_id)
                    return

        self._send_json({"error": f"Not found: {path}"}, status=404)

    def do_POST(self) -> None:
        srv: DashboardServer = self.server  # type: ignore[assignment]
        path = urllib.parse.urlsplit(self.path).path

        # Read request body cleanly for HTTP/1.1 keep-alive
        content_len = int(self.headers.get("Content-Length") or 0)
        raw_body = b""
        if content_len > 0:
            try:
                raw_body = self.rfile.read(min(content_len, 1024 * 64))
            except Exception:
                raw_body = b""

        if path == "/api/cmd":
            try:
                payload = json.loads(raw_body.decode("utf-8")) if raw_body else {}
            except Exception as exc:
                self._send_json({"ok": False, "error": f"无效 JSON 请求体: {exc}"}, status=400)
                return
            status_code, resp_payload = srv.worker.handle_cmd(payload)
            self._send_json(resp_payload, status=status_code)
            return

        if path != "/api/snapshot":
            self._send_json({"error": f"Not found: {path}"}, status=404)
            return

        ts_str = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
        snap_root = srv.data_root / "snapshots"
        snap_dir = snap_root / ts_str
        suffix = 1
        while snap_dir.exists():
            snap_dir = snap_root / f"{ts_str}_{suffix:02d}"
            suffix += 1
        snap_dir.mkdir(parents=True, exist_ok=True)

        state_snapshot = srv.worker.get_state()
        cam_results: Dict[str, str] = {}
        saved_files: List[str] = []

        if srv.cameras:
            with concurrent.futures.ThreadPoolExecutor(max_workers=len(srv.cameras)) as pool:
                fut_map = {
                    pool.submit(fetch_camera_jpeg, cam, 3.0): cam
                    for cam in srv.cameras
                }
                for fut, cam in fut_map.items():
                    cid = cam["id"]
                    try:
                        jpg, err = fut.result(timeout=4.0)
                    except Exception as exc:
                        jpg, err = None, f"{type(exc).__name__}: {exc}"
                    if jpg is not None:
                        img_path = snap_dir / f"{cid}.jpg"
                        img_path.write_bytes(jpg)
                        cam_results[cid] = str(img_path)
                        saved_files.append(str(img_path))
                    else:
                        cam_results[cid] = f"ERROR: {err}"

        state_path = snap_dir / "state.json"
        record = {
            "timestamp": ts_str,
            "session_id": srv.scene["session_id"],
            "cameras": cam_results,
            "state": state_snapshot,
        }
        state_path.write_text(json.dumps(record, ensure_ascii=False, indent=2), encoding="utf-8")
        saved_files.insert(0, str(state_path))

        self._send_json(
            {
                "ok": True,
                "timestamp": ts_str,
                "snapshot_dir": str(snap_dir),
                "state_file": str(state_path),
                "cameras": cam_results,
                "saved_files": saved_files,
            }
        )


# ---------------------------------------------------------------------------
# CLI & main lifecycle
# ---------------------------------------------------------------------------
def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Panthera-HT Real-Time 3D Digital Twin, Dual MaixCAM2 & Safe Motion Dashboard."
    )
    p.add_argument("--host", default="127.0.0.1", help='Bind host (default "127.0.0.1").')
    p.add_argument("--port", type=int, default=8765, help="Bind port (default 8765).")
    p.add_argument(
        "--offline",
        action="store_true",
        help="Simulate the 50 Hz motion engine & Pinocchio FK/collision checks without opening any serial port.",
    )
    p.add_argument(
        "--session",
        default=None,
        help="Session directory or ID containing telemetry.jsonl (default: auto-pick latest under sessions/).",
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
    data_root, cameras = load_camera_config(args.config)
    session_dir = resolve_session_dir(data_root, args.session)
    scene = load_session_scene(session_dir)

    pin_engine = PinocchioEngine(DEFAULT_SDK_DIR)
    worker = RobotTelemetryWorker(
        pin_engine=pin_engine,
        offline=bool(args.offline),
        replay_frames=scene["replay_frames"],
        sdk_dir=DEFAULT_SDK_DIR,
    )
    worker.start()

    server = DashboardServer(
        (args.host, int(args.port)),
        DashboardHandler,
        worker=worker,
        scene=scene,
        cameras=cameras,
        data_root=data_root,
        live_mode=not bool(args.offline),
        max_torque=pin_engine.max_torque,
    )

    shutdown_once = threading.Event()

    def request_shutdown(signum: int = 0, _frame: Any = None) -> None:
        if shutdown_once.is_set():
            return
        shutdown_once.set()
        print(f"\n[Dashboard] Shutting down cleanly (signal={signum})...")
        server.shutdown_event.set()
        threading.Thread(target=server.shutdown, daemon=True).start()

    signal.signal(signal.SIGINT, request_shutdown)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, request_shutdown)

    orbit_counts = {k: len(v) for k, v in scene["orbits"].items()}
    print(
        f"[Dashboard] Panthera-HT 3D Live Monitor & Safe Control ready at http://{args.host}:{args.port}\n"
        f"            mode={'OFFLINE-SIM' if args.offline else 'LIVE-GATED'} "
        f"session={scene['session_id']} orbits={orbit_counts} cameras={[c['id'] for c in cameras]}"
    )

    try:
        server.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        request_shutdown(signal.SIGINT)
    finally:
        server.shutdown_event.set()
        server.server_close()
        worker.stop()
        print("[Dashboard] Clean shutdown complete.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
