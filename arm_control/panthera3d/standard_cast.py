#!/usr/bin/env python3
"""Panthera-HT Standard Parametric Fishing-Line Casting Suite.

Provides three modes:
  1. --generate : Generates the canonical minimum-jerk (quintic) standard cast
     trajectory (100.0%) and a 0.5%-step frequency sweep dataset (default 21
     groups: 95.0%..105.0%) under E:\\Panthera3D\\fishing_dataset\\planned_20groups\\,
     plus root standard_cast_100pct.{json,csv}. Every group is verified with
     Pinocchio FK, Jacobian tip velocity, gravity torques, arm.check() limits,
     non-adjacent collision clearance (>= 8.0 mm), and moving-link tabletop
     clearance (>= 55.0 mm).
  2. --dry-run  : Offline wall-clock-locked 50 Hz execution simulation (no
     serial port opened), non-blocking dual-MaixCAM2 ~4 Hz capture, telemetry
     JSONL, keyframes JSON, and self-contained interactive cast_report.html.
  3. --live     : Real Panthera-HT execution using the VerifiedPanthera pattern
     from arm.py, using live home6[0] as J1, smooth two-stage unfold, wall-clock
     50 Hz tracking, edge-triggered gripper release, per-tick fault/limit
     enforcement, and drop-proof two-stage fold on completion or SIGINT/SIGTERM.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import csv
import datetime as _dt
import html
import json
import math
import os
import shutil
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
DEFAULT_OUTPUT_ROOT = Path(r"E:\Panthera3D\fishing_dataset")

if str(PROJECT_DIR) not in sys.path:
    sys.path.insert(0, str(PROJECT_DIR))
if str(DEFAULT_SDK_DIR / "scripts") not in sys.path:
    sys.path.insert(0, str(DEFAULT_SDK_DIR / "scripts"))

import arm as project_arm  # noqa: E402

# ---------------------------------------------------------------------------
# Canonical trajectory & safety constants
# ---------------------------------------------------------------------------
CONTROL_HZ: float = 50.0
DT: float = 1.0 / CONTROL_HZ  # 0.020 s

DEFAULT_J1_RAD: float = -1.5526
DEFAULT_FOLDED_J2_TO_J6: List[float] = [0.0, 0.0, -0.01, -0.04, 0.03]

READY_J2_TO_J6: List[float] = [1.35, 1.45, 0.00, 0.0, 0.0]
BACK_J2_TO_J6: List[float] = [0.70, 2.05, +0.85, 0.0, 0.0]
FWD_J2_TO_J6: List[float] = [1.68, 1.72, -0.55, 0.0, 0.0]

GRIPPER_CLOSED: float = 0.04
GRIPPER_OPEN: float = 0.80
GRIPPER_SPEED: float = 0.25
GRIPPER_TORQUE: float = 0.20
RELEASE_U: float = 0.42

# Base phase definitions at freq_scale = 1.000 (total = 9.35 s)
BASE_PHASES: List[Dict[str, Any]] = [
    {
        "name": "ready_hold",
        "duration_s": 0.50,
        "start_wp": "ready",
        "end_wp": "ready",
        "gripper_before": GRIPPER_CLOSED,
        "gripper_after": GRIPPER_CLOSED,
        "switch_u": None,
    },
    {
        "name": "backswing",
        "duration_s": 2.40,
        "start_wp": "ready",
        "end_wp": "back",
        "gripper_before": GRIPPER_CLOSED,
        "gripper_after": GRIPPER_CLOSED,
        "switch_u": None,
    },
    {
        "name": "back_pause",
        "duration_s": 0.40,
        "start_wp": "back",
        "end_wp": "back",
        "gripper_before": GRIPPER_CLOSED,
        "gripper_after": GRIPPER_CLOSED,
        "switch_u": None,
    },
    {
        "name": "forward_whip",
        "duration_s": 2.65,
        "start_wp": "back",
        "end_wp": "fwd",
        "gripper_before": GRIPPER_CLOSED,
        "gripper_after": GRIPPER_OPEN,
        "switch_u": RELEASE_U,
    },
    {
        "name": "follow_through",
        "duration_s": 1.00,
        "start_wp": "fwd",
        "end_wp": "fwd",
        "gripper_before": GRIPPER_OPEN,
        "gripper_after": GRIPPER_OPEN,
        "switch_u": None,
    },
    {
        "name": "recover_ready",
        "duration_s": 2.40,
        "start_wp": "fwd",
        "end_wp": "ready",
        "gripper_before": GRIPPER_CLOSED,
        "gripper_after": GRIPPER_CLOSED,
        "switch_u": None,
    },
]

# Safety thresholds (matching live_dashboard.py)
MIN_GAP_MM: float = 8.0
MIN_Z_MM: float = 55.0
UNFOLD_VEL_RAD_S: float = 0.25
FOLD_VEL_RAD_S: float = 0.22
LIVE_MOTOR_VEL_MIN: float = 0.20
LIVE_MOTOR_VEL_MAX: float = 1.20
LIVE_RAMP_VEL_MIN: float = 0.15
LIVE_RAMP_VEL_MAX: float = 0.50

CSV_COLUMNS: List[str] = [
    "t_s",
    "phase",
    "j1_cmd",
    "j2_cmd",
    "j3_cmd",
    "j4_cmd",
    "j5_cmd",
    "j6_cmd",
    "dj1",
    "dj2",
    "dj3",
    "dj4",
    "dj5",
    "dj6",
    "gripper_cmd",
    "tip_x_mm",
    "tip_y_mm",
    "tip_z_mm",
    "tip_vel_ms",
]

# Strictly bypass Windows system HTTP/HTTPS proxy for LAN MaixCAM2 cameras
NO_PROXY_OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


class MotorFaultError(RuntimeError):
    """Raised when a hardware motor reports a fault or invalid feedback."""


# ---------------------------------------------------------------------------
# Quintic (minimum-jerk) trajectory mathematics
# ---------------------------------------------------------------------------
def quintic_blend(u: float) -> Tuple[float, float, float]:
    """Return (s, ds/du, d2s/du2) for normalized u in [0, 1]."""
    u = 0.0 if u < 0.0 else (1.0 if u > 1.0 else float(u))
    u2 = u * u
    u3 = u2 * u
    u4 = u3 * u
    u5 = u4 * u
    s = 10.0 * u3 - 15.0 * u4 + 6.0 * u5
    ds = 30.0 * u2 - 60.0 * u3 + 30.0 * u4
    dds = 60.0 * u - 180.0 * u2 + 120.0 * u3
    return s, ds, dds


def build_waypoints(j1_rad: float) -> Dict[str, List[float]]:
    j1 = float(j1_rad)
    return {
        "ready": [j1] + list(READY_J2_TO_J6),
        "back": [j1] + list(BACK_J2_TO_J6),
        "fwd": [j1] + list(FWD_J2_TO_J6),
    }


def build_phase_schedule(
    j1_rad: float, freq_scale: float
) -> Tuple[List[Dict[str, Any]], float, Dict[str, List[float]]]:
    if freq_scale <= 0.0:
        raise ValueError(f"freq_scale must be positive, got {freq_scale}")
    waypoints = build_waypoints(j1_rad)
    schedule: List[Dict[str, Any]] = []
    t_cursor = 0.0
    for spec in BASE_PHASES:
        dur = float(spec["duration_s"]) / float(freq_scale)
        seg = {
            "name": spec["name"],
            "t_start": t_cursor,
            "t_end": t_cursor + dur,
            "duration_s": dur,
            "q_start": list(waypoints[spec["start_wp"]]),
            "q_end": list(waypoints[spec["end_wp"]]),
            "gripper_before": float(spec["gripper_before"]),
            "gripper_after": float(spec["gripper_after"]),
            "switch_u": spec["switch_u"],
        }
        schedule.append(seg)
        t_cursor += dur
    return schedule, t_cursor, waypoints


def evaluate_schedule(
    schedule: Sequence[Dict[str, Any]], t_s: float
) -> Tuple[str, float, List[float], List[float], List[float], float]:
    """Evaluate exact quintic (phase, u, q, dq, ddq, gripper_cmd) at time t_s."""
    total_dur = schedule[-1]["t_end"]
    t_clamped = 0.0 if t_s <= 0.0 else (total_dur if t_s >= total_dur else float(t_s))

    seg = schedule[-1]
    for cand in schedule:
        if t_clamped < cand["t_end"] - 1e-12:
            seg = cand
            break

    dur = seg["duration_s"]
    u = (t_clamped - seg["t_start"]) / dur if dur > 0.0 else 1.0
    u = 0.0 if u < 0.0 else (1.0 if u > 1.0 else u)
    s, ds, dds = quintic_blend(u)

    q_start = seg["q_start"]
    q_end = seg["q_end"]
    inv_t = 1.0 / dur if dur > 0.0 else 0.0
    inv_t2 = inv_t * inv_t

    q = [q_start[i] + s * (q_end[i] - q_start[i]) for i in range(6)]
    dq = [(ds * inv_t) * (q_end[i] - q_start[i]) for i in range(6)]
    ddq = [(dds * inv_t2) * (q_end[i] - q_start[i]) for i in range(6)]

    switch_u = seg["switch_u"]
    if switch_u is not None and u >= float(switch_u):
        g_cmd = seg["gripper_after"]
    else:
        g_cmd = seg["gripper_before"]

    return str(seg["name"]), u, q, dq, ddq, float(g_cmd)


# ---------------------------------------------------------------------------
# Pinocchio kinematics, dynamics & collision/min-Z safety verifier
# ---------------------------------------------------------------------------
class PinocchioVerifier:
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
        self.tip_fid = self.model.getFrameId("gripper_center_link")
        if self.tip_fid >= len(self.model.frames):
            raise RuntimeError(
                f"Frame 'gripper_center_link' not found in URDF {urdf_path}"
            )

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

    def compute_fk_vel_gravity(
        self, q6: Sequence[float], dq6: Sequence[float]
    ) -> Tuple[List[float], float, List[float]]:
        """Return (tip_xyz_mm, tip_speed_ms, gravity_tqe_nm)."""
        q_arr = np.asarray([float(v) for v in q6[:6]], dtype=float)
        dq_arr = np.asarray([float(v) for v in dq6[:6]], dtype=float)
        pin.forwardKinematics(self.model, self.data, q_arr)
        pin.updateFramePlacements(self.model, self.data)
        t = self.data.oMf[self.tip_fid].translation
        tip_xyz_mm = [
            round(float(t[0]) * 1000.0, 3),
            round(float(t[1]) * 1000.0, 3),
            round(float(t[2]) * 1000.0, 3),
        ]
        jac = pin.computeFrameJacobian(
            self.model,
            self.data,
            q_arr,
            self.tip_fid,
            pin.ReferenceFrame.LOCAL_WORLD_ALIGNED,
        )
        v_lin = jac[:3, :] @ dq_arr
        tip_vel_ms = round(float(np.linalg.norm(v_lin)), 5)
        grav = pin.computeGeneralizedGravity(self.model, self.data, q_arr)
        gravity_tqe_nm = [round(float(g), 4) for g in grav[:6]]
        return tip_xyz_mm, tip_vel_ms, gravity_tqe_nm

    def check_pose_safety(
        self,
        q6: Sequence[float],
        gripper_cmd: float,
        min_gap_mm: float = MIN_GAP_MM,
        min_z_mm: float = MIN_Z_MM,
    ) -> Tuple[float, str, float, str]:
        """Validate arm.check(), non-adjacent collision gap, and moving-link min-Z."""
        q_list = [float(v) for v in q6[:6]]
        project_arm.check(q_list + [float(gripper_cmd)])

        q_arr = np.asarray(q_list, dtype=float)
        pin.computeDistances(
            self.model, self.col_data, self.geom_model, self.geom_data, q_arr
        )
        worst_gap = float("inf")
        worst_pair = ""
        for cp, dr in zip(
            self.geom_model.collisionPairs, self.geom_data.distanceResults
        ):
            gap_mm = float(dr.min_distance) * 1000.0
            if gap_mm < worst_gap:
                worst_gap = gap_mm
                g1 = self.geom_model.geometryObjects[cp.first].name
                g2 = self.geom_model.geometryObjects[cp.second].name
                worst_pair = f"{g1} <-> {g2}"
            if gap_mm < min_gap_mm:
                g1 = self.geom_model.geometryObjects[cp.first].name
                g2 = self.geom_model.geometryObjects[cp.second].name
                raise ValueError(
                    f"Collision clearance violation: {g1} <-> {g2} gap={gap_mm:.2f} mm "
                    f"< {min_gap_mm:.1f} mm at q={np.round(q_arr, 4).tolist()}"
                )

        worst_z = float("inf")
        worst_link = ""
        for idx, pts in self.hull_verts.items():
            M = self.geom_data.oMg[idx]
            zs = M.rotation[2, :] @ pts.T + M.translation[2]
            lz_mm = float(np.min(zs)) * 1000.0
            if lz_mm < worst_z:
                worst_z = lz_mm
                worst_link = self.geom_model.geometryObjects[idx].name
            if lz_mm < min_z_mm:
                lname = self.geom_model.geometryObjects[idx].name
                raise ValueError(
                    f"Tabletop min-Z violation: {lname} z={lz_mm:.2f} mm "
                    f"< {min_z_mm:.1f} mm at q={np.round(q_arr, 4).tolist()}"
                )

        return worst_gap, worst_pair, worst_z, worst_link


# ---------------------------------------------------------------------------
# Trajectory generation & CSV/JSON serialization
# ---------------------------------------------------------------------------
def generate_trajectory(
    verifier: PinocchioVerifier,
    j1_rad: float = DEFAULT_J1_RAD,
    freq_pct: float = 100.0,
    group_id: Optional[str] = None,
) -> Dict[str, Any]:
    """Generate a 50 Hz Pinocchio-verified quintic casting trajectory."""
    freq_pct_r = round(float(freq_pct), 4)
    freq_scale = freq_pct_r / 100.0
    schedule, total_dur, waypoints = build_phase_schedule(j1_rad, freq_scale)

    # Sample at exact 50 Hz (dt = 0.020 s) plus exact terminal timestamp if needed
    times: List[float] = []
    idx = 0
    while True:
        t_val = round(idx * DT, 6)
        if t_val >= total_dur - 1e-9:
            break
        times.append(t_val)
        idx += 1
    if not times or abs(total_dur - times[-1]) > 1e-6:
        times.append(round(total_dur, 6))

    samples: List[Dict[str, Any]] = []
    peak_joint_vel = 0.0
    peak_tip_speed = 0.0
    peak_gravity_tqe = 0.0
    min_gap_mm = float("inf")
    worst_pair = ""
    min_z_mm = float("inf")
    worst_z_link = ""

    release_t_s: Optional[float] = None
    prev_phase: Optional[str] = None
    n_total = len(times)

    for k, t_val in enumerate(times):
        phase, u_local, q, dq, ddq, g_cmd = evaluate_schedule(schedule, t_val)
        # Hard joint & gripper limit check on EVERY sample
        project_arm.check(q + [g_cmd])

        tip_xyz_mm, tip_vel_ms, grav_tqe = verifier.compute_fk_vel_gravity(q, dq)

        j_vel_max = max(abs(v) for v in dq)
        if j_vel_max > peak_joint_vel:
            peak_joint_vel = j_vel_max
        if tip_vel_ms > peak_tip_speed:
            peak_tip_speed = tip_vel_ms
        g_tqe_max = max(abs(g) for g in grav_tqe)
        if g_tqe_max > peak_gravity_tqe:
            peak_gravity_tqe = g_tqe_max

        if (
            release_t_s is None
            and phase == "forward_whip"
            and g_cmd >= GRIPPER_OPEN - 1e-6
        ):
            release_t_s = t_val

        # Pinocchio collision & min-Z check on every 5th frame + endpoints + phase edges
        is_check_frame = (
            (k % 5 == 0)
            or (k == 0)
            or (k == n_total - 1)
            or (phase != prev_phase)
        )
        if is_check_frame:
            gap, pair, lz, zlink = verifier.check_pose_safety(q, g_cmd)
            if gap < min_gap_mm:
                min_gap_mm = gap
                worst_pair = pair
            if lz < min_z_mm:
                min_z_mm = lz
                worst_z_link = zlink
        prev_phase = phase

        samples.append(
            {
                "t_s": round(t_val, 4),
                "phase": phase,
                "phase_u": round(u_local, 5),
                "q_cmd": [round(v, 6) for v in q],
                "dq_cmd": [round(v, 6) for v in dq],
                "ddq_cmd": [round(v, 6) for v in ddq],
                "gripper_cmd": round(g_cmd, 4),
                "fk_tip_xyz_mm": tip_xyz_mm,
                "fk_tip_vel_ms": tip_vel_ms,
                "gravity_tqe_nm": grav_tqe,
            }
        )

    # Analytical release time for metadata
    fw_seg = next(s for s in schedule if s["name"] == "forward_whip")
    exact_release_t_s = fw_seg["t_start"] + RELEASE_U * fw_seg["duration_s"]

    return {
        "schema": "panthera_ht_standard_cast_v1",
        "group_id": group_id or f"freq_{freq_pct_r:.1f}pct",
        "robot_urdf": verifier.urdf_path.name,
        "robot_urdf_path": str(verifier.urdf_path),
        "control_hz": int(round(CONTROL_HZ)),
        "dt_s": DT,
        "j1_rad": round(float(j1_rad), 6),
        "freq_pct": freq_pct_r,
        "freq_scale": round(freq_scale, 6),
        "is_standard": abs(freq_pct_r - 100.0) < 1e-6,
        "duration_s": round(total_dur, 4),
        "n_samples": len(samples),
        "release_u": RELEASE_U,
        "release_t_s": round(exact_release_t_s, 4),
        "first_release_sample_t_s": round(release_t_s, 4) if release_t_s is not None else None,
        "waypoints": {
            "q_ready": [round(v, 6) for v in waypoints["ready"]],
            "q_back": [round(v, 6) for v in waypoints["back"]],
            "q_fwd": [round(v, 6) for v in waypoints["fwd"]],
        },
        "phases": [
            {
                "name": s["name"],
                "t_start": round(s["t_start"], 4),
                "t_end": round(s["t_end"], 4),
                "duration_s": round(s["duration_s"], 4),
            }
            for s in schedule
        ],
        "metrics": {
            "peak_joint_vel_rad_s": round(peak_joint_vel, 5),
            "peak_tip_speed_ms": round(peak_tip_speed, 5),
            "peak_gravity_tqe_nm": round(peak_gravity_tqe, 4),
            "min_gap_mm": round(min_gap_mm, 3),
            "worst_collision_pair": worst_pair,
            "min_z_mm": round(min_z_mm, 3),
            "worst_z_link": worst_z_link,
            "safety_passed": True,
        },
        "samples": samples,
    }


def write_trajectory_csv(path: Path, traj: Dict[str, Any]) -> None:
    with path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(CSV_COLUMNS)
        for s in traj["samples"]:
            q = s["q_cmd"]
            dq = s["dq_cmd"]
            tip = s["fk_tip_xyz_mm"]
            writer.writerow(
                [
                    f"{s['t_s']:.4f}",
                    s["phase"],
                    f"{q[0]:.6f}",
                    f"{q[1]:.6f}",
                    f"{q[2]:.6f}",
                    f"{q[3]:.6f}",
                    f"{q[4]:.6f}",
                    f"{q[5]:.6f}",
                    f"{dq[0]:.6f}",
                    f"{dq[1]:.6f}",
                    f"{dq[2]:.6f}",
                    f"{dq[3]:.6f}",
                    f"{dq[4]:.6f}",
                    f"{dq[5]:.6f}",
                    f"{s['gripper_cmd']:.4f}",
                    f"{tip[0]:.3f}",
                    f"{tip[1]:.3f}",
                    f"{tip[2]:.3f}",
                    f"{s['fk_tip_vel_ms']:.5f}",
                ]
            )


def write_trajectory_json(path: Path, traj: Dict[str, Any]) -> None:
    path.write_text(
        json.dumps(traj, indent=2, ensure_ascii=False), encoding="utf-8"
    )


# ---------------------------------------------------------------------------
# Mode 1: 0.5%-step 21-group dataset generator (--generate)
# ---------------------------------------------------------------------------
def run_generate(
    verifier: PinocchioVerifier,
    output_root: Path,
    start_pct: float,
    step_pct: float,
    count: int,
    j1_rad: float,
) -> int:
    if count <= 0:
        raise ValueError(f"--count must be >= 1, got {count}")
    if step_pct <= 0.0:
        raise ValueError(f"--step-pct must be > 0, got {step_pct}")

    groups_dir = output_root / "planned_20groups"
    groups_dir.mkdir(parents=True, exist_ok=True)

    manifest_groups: List[Dict[str, Any]] = []
    standard_traj_files: Optional[Tuple[Path, Path]] = None

    print(
        f"[standard_cast] Generating {count} groups: "
        f"{start_pct:.1f}% .. {start_pct + (count - 1) * step_pct:.1f}% "
        f"(step {step_pct:.2f}%, J1={j1_rad:.4f} rad)"
    )

    for i in range(count):
        group_num = i + 1
        freq_pct = round(start_pct + i * step_pct, 4)
        group_id = f"group_{group_num:02d}"
        stem = f"{group_id}_{freq_pct:.1f}pct"
        json_name = f"{stem}.json"
        csv_name = f"{stem}.csv"

        traj = generate_trajectory(
            verifier=verifier,
            j1_rad=j1_rad,
            freq_pct=freq_pct,
            group_id=group_id,
        )
        json_path = groups_dir / json_name
        csv_path = groups_dir / csv_name
        write_trajectory_json(json_path, traj)
        write_trajectory_csv(csv_path, traj)

        if abs(freq_pct - 100.0) < 1e-6:
            standard_traj_files = (json_path, csv_path)

        m = traj["metrics"]
        entry = {
            "group_id": group_id,
            "group_index": group_num,
            "is_standard": traj["is_standard"],
            "freq_pct": traj["freq_pct"],
            "freq_scale": traj["freq_scale"],
            "duration_s": traj["duration_s"],
            "n_samples": traj["n_samples"],
            "release_t_s": traj["release_t_s"],
            "peak_joint_vel_rad_s": m["peak_joint_vel_rad_s"],
            "peak_tip_speed_ms": m["peak_tip_speed_ms"],
            "min_gap_mm": m["min_gap_mm"],
            "min_z_mm": m["min_z_mm"],
            "worst_collision_pair": m["worst_collision_pair"],
            "worst_z_link": m["worst_z_link"],
            "json_file": json_name,
            "csv_file": csv_name,
        }
        manifest_groups.append(entry)
        tag = " [STANDARD]" if entry["is_standard"] else ""
        print(
            f"  {group_id} | {freq_pct:5.1f}% | dur={entry['duration_s']:5.2f}s | "
            f"peak_dq={entry['peak_joint_vel_rad_s']:.3f} rad/s | "
            f"peak_tip={entry['peak_tip_speed_ms']:.3f} m/s | "
            f"gap={entry['min_gap_mm']:.1f} mm | minZ={entry['min_z_mm']:.1f} mm{tag}"
        )

    # Write or copy root standard_cast_100pct.{json,csv}
    root_std_json = output_root / "standard_cast_100pct.json"
    root_std_csv = output_root / "standard_cast_100pct.csv"
    if standard_traj_files is not None:
        shutil.copy2(standard_traj_files[0], root_std_json)
        shutil.copy2(standard_traj_files[1], root_std_csv)
    else:
        std_traj = generate_trajectory(
            verifier=verifier,
            j1_rad=j1_rad,
            freq_pct=100.0,
            group_id="standard_100pct",
        )
        write_trajectory_json(root_std_json, std_traj)
        write_trajectory_csv(root_std_csv, std_traj)

    waypoints = build_waypoints(j1_rad)
    manifest = {
        "schema": "panthera_ht_fishing_cast_manifest_v1",
        "generated_at": _dt.datetime.now().isoformat(timespec="seconds"),
        "target_handoff": "GX10 / A Studio",
        "robot_urdf": verifier.urdf_path.name,
        "robot_urdf_path": str(verifier.urdf_path),
        "control_hz": int(round(CONTROL_HZ)),
        "dt_s": DT,
        "release_u": RELEASE_U,
        "gripper_closed_rad": GRIPPER_CLOSED,
        "gripper_open_rad": GRIPPER_OPEN,
        "j1_rad": round(float(j1_rad), 6),
        "waypoints": {
            "q_ready": [round(v, 6) for v in waypoints["ready"]],
            "q_back": [round(v, 6) for v in waypoints["back"]],
            "q_fwd": [round(v, 6) for v in waypoints["fwd"]],
        },
        "base_phases_100pct": [
            {
                "name": p["name"],
                "duration_s": p["duration_s"],
                "start_wp": p["start_wp"],
                "end_wp": p["end_wp"],
                "switch_u": p["switch_u"],
            }
            for p in BASE_PHASES
        ],
        "safety_thresholds": {
            "min_gap_mm": MIN_GAP_MM,
            "min_z_mm": MIN_Z_MM,
            "joint_limits_lo": project_arm.LO,
            "joint_limits_hi": project_arm.HI,
        },
        "sweep": {
            "start_pct": start_pct,
            "step_pct": step_pct,
            "count": count,
        },
        "standard_root_json": str(root_std_json),
        "standard_root_csv": str(root_std_csv),
        "groups": manifest_groups,
    }
    manifest_path = groups_dir / "manifest.json"
    manifest_path.write_text(
        json.dumps(manifest, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    print(f"[standard_cast] Dataset ready ({len(manifest_groups)} groups, all Pinocchio checks PASSED):")
    print(f"  manifest     : {manifest_path}")
    print(f"  standard JSON: {root_std_json}")
    print(f"  standard CSV : {root_std_csv}")
    return 0


# ---------------------------------------------------------------------------
# Non-blocking synchronized MaixCAM2 CameraRig (proxy-free, fail-soft)
# ---------------------------------------------------------------------------
class CameraRig:
    def __init__(
        self,
        cameras: List[Dict[str, Any]],
        timeout_s: float = 0.8,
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
        self, cam: Dict[str, Any], frames_root: Path, idx: int, phase: str
    ) -> Tuple[str, str]:
        cam_id = str(cam.get("id", "cam"))
        ip = str(cam.get("ip", "")).strip()
        port = int(cam.get("port", 8080))
        if not ip:
            return cam_id, "ERROR: empty ip"
        now = time.monotonic()
        if now < self._backoff_until.get(cam_id, 0.0):
            return cam_id, "ERROR: camera unreachable (cooldown)"
        url = f"http://{ip}:{port}/frame.jpg"
        try:
            req = urllib.request.Request(url, headers={"User-Agent": "PantheraCast/1.0"})
            with NO_PROXY_OPENER.open(req, timeout=self.timeout_s) as resp:
                if resp.status != 200:
                    return cam_id, f"ERROR: HTTP {resp.status}"
                payload = resp.read()
            if len(payload) < 100 or payload[:2] != b"\xff\xd8":
                return cam_id, f"ERROR: invalid JPEG ({len(payload)} bytes)"
            cam_dir = frames_root / cam_id
            cam_dir.mkdir(parents=True, exist_ok=True)
            safe_phase = "".join(
                ch if (ch.isalnum() or ch in ("_", "-")) else "_" for ch in phase
            )
            filename = f"{idx:04d}_{safe_phase}.jpg"
            (cam_dir / filename).write_bytes(payload)
            self._backoff_until.pop(cam_id, None)
            return cam_id, f"frames/{cam_id}/{filename}"
        except Exception as exc:
            self._backoff_until[cam_id] = time.monotonic() + self.backoff_s
            return cam_id, f"ERROR: {type(exc).__name__}: {exc}"

    def submit_capture(
        self, frames_root: Path, idx: int, phase: str
    ) -> List[concurrent.futures.Future]:
        if not self.enabled_cameras:
            return []
        return [
            self._executor.submit(self._fetch_one, cam, frames_root, idx, phase)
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


def load_camera_config(config_path: Path) -> List[Dict[str, Any]]:
    if not config_path.exists():
        print(f"[WARN] Camera config not found: {config_path} (continuing without cameras)")
        return []
    data = json.loads(config_path.read_text(encoding="utf-8"))
    return list(data.get("cameras", []))


# ---------------------------------------------------------------------------
# Safe Arm Drivers: DryRunArm & LiveArm (VerifiedPanthera)
# ---------------------------------------------------------------------------
class DryRunArm:
    """Offline 50 Hz simulator (never opens any serial port)."""

    def __init__(
        self, verifier: PinocchioVerifier, j1_rad: float = DEFAULT_J1_RAD
    ) -> None:
        self.verifier = verifier
        self.home6 = [float(j1_rad)] + list(DEFAULT_FOLDED_J2_TO_J6)
        self.q7 = list(self.home6) + [GRIPPER_CLOSED]
        self.v7 = [0.0] * 7
        self.gripper_cmd = GRIPPER_CLOSED

    def get_home6(self) -> List[float]:
        return list(self.home6)

    def get_gripper_pos(self) -> float:
        return float(self.q7[6])

    def set_gripper(self, pos: float) -> None:
        cmd7 = list(self.q7[:6]) + [float(pos)]
        project_arm.check(cmd7)
        self.gripper_cmd = float(pos)
        self.q7[6] = float(pos)

    def step_command(
        self, q_cmd6: Sequence[float], motor_vel: float, dt: float
    ) -> Dict[str, Any]:
        prev6 = list(self.q7[:6])
        cmd7 = [float(v) for v in q_cmd6[:6]] + [float(self.q7[6])]
        project_arm.check(cmd7)
        for i in range(6):
            self.v7[i] = (cmd7[i] - prev6[i]) / dt if dt > 1e-6 else 0.0
            self.q7[i] = cmd7[i]
        self.v7[6] = 0.0
        _, _, grav = self.verifier.compute_fk_vel_gravity(self.q7[:6], self.v7[:6])
        return {
            "q_actual": [round(v, 6) for v in self.q7[:6]],
            "dq_actual": [round(v, 6) for v in self.v7[:6]],
            "torque": [round(g, 4) for g in grav] + [0.0],
            "mode": [0] * 7,
            "fault": [0] * 7,
            "gripper_actual": round(float(self.q7[6]), 4),
        }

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
        init_fb = self._read_checked_initial()
        self.home6 = list(init_fb["q_actual"])
        self.gripper_hold = float(init_fb["gripper_actual"])

    def _poll_states(self) -> List[Any]:
        return list(self.r.get_current_state()) + [self.r.get_current_state_gripper()]

    def _format_and_check_states(self, states: List[Any]) -> Dict[str, Any]:
        if [int(s.ID) for s in states] != list(range(1, 8)):
            raise MotorFaultError(
                f"需要 1-7 号电机和夹爪，实际 ID={[int(s.ID) for s in states]}"
            )
        q7: List[float] = []
        v7: List[float] = []
        tqe7: List[float] = []
        mode7: List[int] = []
        fault7: List[int] = []
        stamps: List[Any] = []
        for s in states:
            fault = int(getattr(s, "fault", 0))
            vel = float(getattr(s, "velocity", 0.0))
            pos = float(getattr(s, "position", 0.0))
            tqe = float(getattr(s, "torque", 0.0))
            mode = int(getattr(s, "mode", 0))
            stamp = getattr(s, "time", 0)
            if fault != 0 or not math.isfinite(vel) or not math.isfinite(pos):
                raise MotorFaultError(
                    f"电机 ID={s.ID} 故障或反馈异常 (fault={fault}, pos={pos}, vel={vel})"
                )
            q7.append(pos)
            v7.append(vel)
            tqe7.append(tqe)
            mode7.append(mode)
            fault7.append(fault)
            stamps.append(stamp)
        project_arm.check(q7)
        return {
            "q_actual": [round(v, 6) for v in q7[:6]],
            "dq_actual": [round(v, 6) for v in v7[:6]],
            "torque": [round(v, 4) for v in tqe7],
            "mode": mode7,
            "fault": fault7,
            "gripper_actual": round(float(q7[6]), 4),
            "stamps": stamps,
        }

    def _read_checked_initial(self) -> Dict[str, Any]:
        deadline = time.monotonic() + 0.6
        stale: List[int] = []
        for _ in range(10):
            self.r.send_get_motor_state_cmd()
            time.sleep(0.04)
            fb = self._format_and_check_states(self._poll_states())
            stamps = fb["stamps"]
            if self.last_stamps is None:
                self.last_stamps = stamps
                continue
            stale = [
                idx + 1
                for idx, (cur, prev) in enumerate(zip(stamps, self.last_stamps))
                if cur == prev
            ]
            if not stale:
                self.last_stamps = stamps
                return fb
            if time.monotonic() > deadline:
                break
        raise MotorFaultError(f"反馈超时，时间戳未更新的电机 ID={stale}，禁止运动")

    def get_home6(self) -> List[float]:
        return list(self.home6)

    def get_gripper_pos(self) -> float:
        return float(self.gripper_hold)

    def set_gripper(self, pos: float, max_tqu: float = GRIPPER_TORQUE) -> None:
        g = float(pos)
        tqe = min(max(float(max_tqu), 0.10), 1.20)
        project_arm.check(list(self.home6) + [g])
        ok = self.r.gripper_control(g, GRIPPER_SPEED, tqe)
        if ok is False:
            raise MotorFaultError(f"SDK 拒绝 gripper_control({g:.2f}) 指令")
        self.gripper_hold = g

    def step_command(
        self, q_cmd6: Sequence[float], motor_vel: float, dt: float
    ) -> Dict[str, Any]:
        cmd6 = [float(v) for v in q_cmd6[:6]]
        project_arm.check(cmd6 + [self.gripper_hold])
        vel_clamped = min(max(float(motor_vel), 0.15), LIVE_MOTOR_VEL_MAX)
        ok = self.r.Joint_Pos_Vel(cmd6, [vel_clamped] * 6, iswait=False)
        if ok is False:
            raise MotorFaultError("SDK 拒绝 Joint_Pos_Vel 指令")
        return self._format_and_check_states(self._poll_states())

    def close(self) -> None:
        pass


# ---------------------------------------------------------------------------
# Self-contained interactive HTML5 cast report generator
# ---------------------------------------------------------------------------
def write_cast_report_html(
    path: Path,
    meta: Dict[str, Any],
    planned: Dict[str, Any],
    cast_records: List[Dict[str, Any]],
    keyframes: List[Dict[str, Any]],
) -> None:
    """Generate a self-contained interactive HTML5 Canvas report."""
    # Downsample slightly only if extremely long (normal cast ~470 ticks needs no loss)
    payload = {
        "meta": meta,
        "phases": planned["phases"],
        "waypoints": planned["waypoints"],
        "release_t_s": planned["release_t_s"],
        "release_u": planned["release_u"],
        "planned_metrics": planned["metrics"],
        "planned_samples": [
            {
                "t": s["t_s"],
                "p": s["phase"],
                "q": [s["q_cmd"][1], s["q_cmd"][2], s["q_cmd"][3]],
                "v": s["fk_tip_vel_ms"],
                "tip": s["fk_tip_xyz_mm"],
                "g": s["gripper_cmd"],
                "gt": [
                    s["gravity_tqe_nm"][1],
                    s["gravity_tqe_nm"][2],
                    s["gravity_tqe_nm"][3],
                ],
            }
            for s in planned["samples"]
        ],
        "actual_samples": [
            {
                "t": r["t_cast"],
                "tw": r["t_wall"],
                "p": r["phase"],
                "qc": [r["q_cmd"][1], r["q_cmd"][2], r["q_cmd"][3]],
                "qa": [r["q_actual"][1], r["q_actual"][2], r["q_actual"][3]],
                "va": r["tip_vel_act_ms"],
                "tip": r["tip_act_mm"],
                "tqe": [r["torque"][1], r["torque"][2], r["torque"][3]],
                "ga": r["gripper_actual"],
            }
            for r in cast_records
        ],
        "keyframes": keyframes,
    }
    data_json = json.dumps(payload, ensure_ascii=False, separators=(",", ":"))
    title = html.escape(
        f"Panthera-HT Cast Report — {meta['mode']} {meta['freq_pct']:.1f}%"
    )

    html_doc = f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<meta name="viewport" content="width=device-width, initial-scale=1" />
<title>{title}</title>
<style>
  :root {{
    --bg: #0b1120;
    --panel: #111827;
    --panel2: #1e293b;
    --border: #273449;
    --text: #e2e8f0;
    --muted: #94a3b8;
    --accent: #38bdf8;
    --ok: #22c55e;
    --warn: #f59e0b;
    --bad: #ef4444;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    margin: 0; padding: 20px; background: var(--bg); color: var(--text);
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", Roboto, "Microsoft YaHei", sans-serif;
  }}
  header {{
    display: flex; flex-wrap: wrap; justify-content: space-between; align-items: baseline;
    gap: 12px; border-bottom: 1px solid var(--border); padding-bottom: 12px; margin-bottom: 16px;
  }}
  h1 {{ margin: 0; font-size: 20px; color: #f8fafc; }}
  .sub {{ color: var(--muted); font-size: 13px; }}
  .badge {{
    display: inline-block; padding: 3px 10px; border-radius: 999px; font-size: 12px; font-weight: 600;
    background: #1d4ed8; color: #eff6ff;
  }}
  .badge.ok {{ background: #14532d; color: #bbf7d0; }}
  .badge.bad {{ background: #7f1d1d; color: #fecaca; }}
  .kpis {{
    display: grid; grid-template-columns: repeat(auto-fit, minmax(175px, 1fr));
    gap: 12px; margin-bottom: 18px;
  }}
  .kpi {{
    background: var(--panel); border: 1px solid var(--border); border-radius: 10px; padding: 12px 14px;
  }}
  .kpi .lbl {{ font-size: 11px; color: var(--muted); text-transform: uppercase; letter-spacing: .04em; }}
  .kpi .val {{ font-size: 20px; font-weight: 700; margin-top: 4px; color: #f8fafc; }}
  .kpi .hint {{ font-size: 11px; color: var(--muted); margin-top: 2px; }}
  .grid {{
    display: grid; grid-template-columns: repeat(auto-fit, minmax(520px, 1fr));
    gap: 16px; margin-bottom: 18px;
  }}
  .card {{
    background: var(--panel); border: 1px solid var(--border); border-radius: 12px; padding: 14px;
  }}
  .card-head {{
    display: flex; justify-content: space-between; align-items: center; gap: 8px; margin-bottom: 10px;
  }}
  .card h2 {{ margin: 0; font-size: 15px; color: #f1f5f9; }}
  .legend {{ display: flex; flex-wrap: wrap; gap: 10px; font-size: 11px; color: var(--muted); }}
  .leg-item {{ display: inline-flex; align-items: center; gap: 5px; }}
  .swatch {{ width: 14px; height: 3px; display: inline-block; border-radius: 2px; }}
  .swatch.dash {{ border-top: 2px dashed; height: 0; background: transparent !important; }}
  canvas {{ width: 100%; height: 290px; display: block; background: #090e1a; border-radius: 8px; }}
  .btn-group button {{
    background: var(--panel2); color: var(--text); border: 1px solid var(--border);
    padding: 4px 10px; border-radius: 6px; font-size: 12px; cursor: pointer;
  }}
  .btn-group button.active {{ background: #0284c7; border-color: #38bdf8; color: #fff; }}
  .kf-controls {{
    display: flex; flex-wrap: wrap; align-items: center; gap: 12px; margin-bottom: 12px;
    background: var(--panel2); padding: 10px 12px; border-radius: 8px;
  }}
  .kf-controls input[type=range] {{ flex: 1; min-width: 220px; }}
  .kf-stage {{
    display: grid; grid-template-columns: repeat(auto-fit, minmax(300px, 1fr)); gap: 12px; margin-bottom: 12px;
  }}
  .cam-box {{
    background: #090e1a; border: 1px solid var(--border); border-radius: 8px; padding: 8px; text-align: center;
  }}
  .cam-box .cam-title {{ font-size: 12px; color: var(--accent); margin-bottom: 6px; text-align: left; }}
  .cam-box img {{ max-width: 100%; max-height: 300px; border-radius: 6px; display: block; margin: 0 auto; }}
  .cam-err {{ padding: 48px 12px; color: var(--muted); font-size: 12px; }}
  .strip {{
    display: flex; gap: 8px; overflow-x: auto; padding-bottom: 6px;
  }}
  .thumb {{
    flex: 0 0 132px; background: #090e1a; border: 1px solid var(--border); border-radius: 8px;
    padding: 6px; cursor: pointer; font-size: 11px; color: var(--muted);
  }}
  .thumb.active {{ border-color: var(--accent); background: #0f253f; color: #f8fafc; }}
  .thumb img {{ width: 100%; height: 74px; object-fit: cover; border-radius: 4px; display: block; margin-bottom: 4px; }}
</style>
</head>
<body>
<header>
  <div>
    <h1>Panthera-HT 标准甩竿抛投执行报告</h1>
    <div class="sub" id="subline"></div>
  </div>
  <div>
    <span class="badge" id="modeBadge"></span>
    <span class="badge ok" id="statusBadge"></span>
  </div>
</header>

<section class="kpis" id="kpiRow"></section>

<section class="grid">
  <div class="card">
    <div class="card-head">
      <h2>J2 / J3 / J4 关节角跟踪（规划虚线 vs 实测实线）</h2>
      <div class="legend">
        <span class="leg-item"><span class="swatch" style="background:#f97316"></span>J2</span>
        <span class="leg-item"><span class="swatch" style="background:#eab308"></span>J3</span>
        <span class="leg-item"><span class="swatch" style="background:#22c55e"></span>J4</span>
        <span class="leg-item"><span class="swatch dash" style="border-color:#94a3b8"></span>规划</span>
        <span class="leg-item"><span class="swatch" style="background:#ef4444"></span>放线 u=0.42</span>
      </div>
    </div>
    <canvas id="cJoints" width="900" height="320"></canvas>
  </div>

  <div class="card">
    <div class="card-head">
      <h2>末端悬臂线速度曲线 (m/s)</h2>
      <div class="legend">
        <span class="leg-item"><span class="swatch dash" style="border-color:#94a3b8"></span>规划速度</span>
        <span class="leg-item"><span class="swatch" style="background:#38bdf8"></span>实测速度</span>
        <span class="leg-item"><span class="swatch" style="background:#ef4444"></span>放线时刻</span>
      </div>
    </div>
    <canvas id="cSpeed" width="900" height="320"></canvas>
  </div>

  <div class="card">
    <div class="card-head">
      <h2>关节力矩曲线 (Nm: 实测实线 vs Pinocchio 重力估计虚线)</h2>
      <div class="legend">
        <span class="leg-item"><span class="swatch" style="background:#f97316"></span>J2</span>
        <span class="leg-item"><span class="swatch" style="background:#eab308"></span>J3</span>
        <span class="leg-item"><span class="swatch" style="background:#22c55e"></span>J4</span>
      </div>
    </div>
    <canvas id="cTorque" width="900" height="320"></canvas>
  </div>

  <div class="card">
    <div class="card-head">
      <h2>2D 抛投弧线叠合 (mm)</h2>
      <div class="btn-group">
        <button id="btnYZ" class="active" onclick="setArcPlane('YZ')">Y-Z 平面</button>
        <button id="btnXZ" onclick="setArcPlane('XZ')">X-Z 平面</button>
        <button id="btnRZ" onclick="setArcPlane('RZ')">R-Z 甩竿面</button>
      </div>
    </div>
    <canvas id="cArc" width="900" height="320"></canvas>
  </div>
</section>

<section class="card">
  <div class="card-head">
    <h2>双目同步关键帧回放 (cam1 / cam2)</h2>
    <div class="sub" id="kfInfo"></div>
  </div>
  <div class="kf-controls">
    <button onclick="stepKf(-1)">◀ 上一帧</button>
    <input type="range" id="kfSlider" min="0" max="0" value="0" oninput="selectKf(+this.value)" />
    <button onclick="stepKf(1)">下一帧 ▶</button>
    <span id="kfMeta" class="sub"></span>
  </div>
  <div class="kf-stage" id="kfStage"></div>
  <div class="strip" id="kfStrip"></div>
</section>

<script>
const DATA = {data_json};
let arcPlane = 'YZ';
let curKf = 0;

function initHeaderAndKPIs() {{
  const m = DATA.meta;
  const pm = DATA.planned_metrics;
  document.getElementById('subline').textContent =
    `Session: ${{m.session_id}} | J1=${{m.j1_rad.toFixed(4)}} rad | 频率倍率=${{m.freq_pct.toFixed(1)}}% | 50 Hz 墙钟锁定`;
  document.getElementById('modeBadge').textContent = m.mode.toUpperCase();
  const sb = document.getElementById('statusBadge');
  sb.textContent = m.fault_aborted ? 'FAULT ABORTED' : 'SAFE COMPLETE';
  sb.className = 'badge ' + (m.fault_aborted ? 'bad' : 'ok');

  const kpis = [
    ['抛投总时长', `${{m.actual_cast_duration_s.toFixed(3)}} s`, `规划 ${{m.planned_duration_s.toFixed(3)}} s`],
    ['峰值关节角速度', `${{m.peak_actual_joint_vel_rad_s.toFixed(3)}} rad/s`, `规划 ${{pm.peak_joint_vel_rad_s.toFixed(3)}} rad/s`],
    ['末端峰值线速度', `${{m.peak_actual_tip_speed_ms.toFixed(3)}} m/s`, `规划 ${{pm.peak_tip_speed_ms.toFixed(3)}} m/s`],
    ['峰值实测力矩', `${{m.peak_actual_torque_nm.toFixed(2)}} Nm`, `重力峰值 ${{pm.peak_gravity_tqe_nm.toFixed(2)}} Nm`],
    ['Pinocchio 碰撞间隙', `${{pm.min_gap_mm.toFixed(1)}} mm`, `安全线 ≥ 8.0 mm`],
    ['运动连杆最低高度', `${{pm.min_z_mm.toFixed(1)}} mm`, `安全线 ≥ 55.0 mm`],
    ['放线时刻 (u=0.42)', `${{DATA.release_t_s.toFixed(2)}} s`, `采样帧数 ${{m.cast_ticks}} ticks`],
    ['同步相机关键帧', `${{DATA.keyframes.length}} 组`, `目标采集 ${{m.capture_hz.toFixed(1)}} Hz`],
  ];
  const row = document.getElementById('kpiRow');
  row.innerHTML = kpis.map(([l, v, h]) =>
    `<div class="kpi"><div class="lbl">${{l}}</div><div class="val">${{v}}</div><div class="hint">${{h}}</div></div>`
  ).join('');
}}

function setupCtx(id) {{
  const c = document.getElementById(id);
  const ctx = c.getContext('2d');
  ctx.clearRect(0, 0, c.width, c.height);
  return {{ c, ctx, W: c.width, H: c.height }};
}}

function drawTimeAxes(ctx, W, H, tMax, yMin, yMax, yUnit) {{
  const pad = {{ l: 58, r: 22, t: 20, b: 32 }};
  const pw = W - pad.l - pad.r;
  const ph = H - pad.t - pad.b;
  const sx = t => pad.l + (t / Math.max(tMax, 1e-6)) * pw;
  const sy = y => pad.t + (1 - (y - yMin) / Math.max(yMax - yMin, 1e-6)) * ph;

  ctx.strokeStyle = '#1e293b';
  ctx.lineWidth = 1;
  ctx.font = '11px monospace';
  ctx.fillStyle = '#94a3b8';

  for (let i = 0; i <= 5; i++) {{
    const yv = yMin + (i / 5) * (yMax - yMin);
    const py = sy(yv);
    ctx.beginPath(); ctx.moveTo(pad.l, py); ctx.lineTo(W - pad.r, py); ctx.stroke();
    ctx.fillText(yv.toFixed(2), 6, py + 4);
  }}
  const stepT = tMax > 10 ? 2 : 1;
  for (let t = 0; t <= tMax + 1e-6; t += stepT) {{
    const px = sx(t);
    ctx.beginPath(); ctx.moveTo(px, pad.t); ctx.lineTo(px, H - pad.b); ctx.stroke();
    ctx.fillText(t.toFixed(0) + 's', px - 8, H - 10);
  }}

  // Phase boundaries
  ctx.save();
  ctx.setLineDash([3, 4]);
  ctx.strokeStyle = '#334155';
  for (const phs of DATA.phases) {{
    const px = sx(phs.t_start);
    ctx.beginPath(); ctx.moveTo(px, pad.t); ctx.lineTo(px, H - pad.b); ctx.stroke();
    ctx.fillStyle = '#64748b';
    ctx.fillText(phs.name, px + 3, pad.t + 11);
  }}
  // Release line
  const rx = sx(DATA.release_t_s);
  ctx.strokeStyle = '#ef4444';
  ctx.lineWidth = 1.5;
  ctx.beginPath(); ctx.moveTo(rx, pad.t); ctx.lineTo(rx, H - pad.b); ctx.stroke();
  ctx.fillStyle = '#fca5a5';
  ctx.fillText('RELEASE', rx + 4, H - pad.b - 6);
  ctx.restore();

  ctx.fillStyle = '#cbd5e1';
  ctx.fillText(yUnit, 8, 14);
  return {{ sx, sy, pad }};
}}

function plotLine(ctx, pts, sx, sy, color, dashed = false, width = 2) {{
  if (!pts.length) return;
  ctx.save();
  ctx.strokeStyle = color;
  ctx.lineWidth = width;
  if (dashed) ctx.setLineDash([6, 4]);
  ctx.beginPath();
  pts.forEach(([x, y], i) => {{
    const px = sx(x), py = sy(y);
    if (i === 0) ctx.moveTo(px, py); else ctx.lineTo(px, py);
  }});
  ctx.stroke();
  ctx.restore();
}}

function drawJointsChart() {{
  const {{ ctx, W, H }} = setupCtx('cJoints');
  const tMax = Math.max(DATA.meta.planned_duration_s, DATA.meta.actual_cast_duration_s, 1);
  const {{ sx, sy }} = drawTimeAxes(ctx, W, H, tMax, -1.0, 2.4, 'rad');
  const cols = ['#f97316', '#eab308', '#22c55e'];
  for (let j = 0; j < 3; j++) {{
    plotLine(ctx, DATA.planned_samples.map(s => [s.t, s.q[j]]), sx, sy, cols[j], true, 1.5);
    plotLine(ctx, DATA.actual_samples.map(s => [s.t, s.qa[j]]), sx, sy, cols[j], false, 2.2);
  }}
}}

function drawSpeedChart() {{
  const {{ ctx, W, H }} = setupCtx('cSpeed');
  const tMax = Math.max(DATA.meta.planned_duration_s, DATA.meta.actual_cast_duration_s, 1);
  const maxV = Math.max(
    0.5,
    ...DATA.planned_samples.map(s => s.v),
    ...DATA.actual_samples.map(s => s.va)
  ) * 1.15;
  const {{ sx, sy }} = drawTimeAxes(ctx, W, H, tMax, 0, maxV, 'm/s');
  plotLine(ctx, DATA.planned_samples.map(s => [s.t, s.v]), sx, sy, '#94a3b8', true, 1.8);
  plotLine(ctx, DATA.actual_samples.map(s => [s.t, s.va]), sx, sy, '#38bdf8', false, 2.4);
}}

function drawTorqueChart() {{
  const {{ ctx, W, H }} = setupCtx('cTorque');
  const tMax = Math.max(DATA.meta.planned_duration_s, DATA.meta.actual_cast_duration_s, 1);
  let yMin = -2, yMax = 2;
  for (const s of DATA.planned_samples) for (const v of s.gt) {{ yMin = Math.min(yMin, v); yMax = Math.max(yMax, v); }}
  for (const s of DATA.actual_samples) for (const v of s.tqe) {{ yMin = Math.min(yMin, v); yMax = Math.max(yMax, v); }}
  const padY = Math.max(0.5, (yMax - yMin) * 0.12);
  const {{ sx, sy }} = drawTimeAxes(ctx, W, H, tMax, yMin - padY, yMax + padY, 'Nm');
  const cols = ['#f97316', '#eab308', '#22c55e'];
  for (let j = 0; j < 3; j++) {{
    plotLine(ctx, DATA.planned_samples.map(s => [s.t, s.gt[j]]), sx, sy, cols[j], true, 1.4);
    plotLine(ctx, DATA.actual_samples.map(s => [s.t, s.tqe[j]]), sx, sy, cols[j], false, 2.2);
  }}
}}

function projectArc(tip) {{
  const [x, y, z] = tip;
  if (arcPlane === 'YZ') return [y, z];
  if (arcPlane === 'XZ') return [x, z];
  const j1 = DATA.meta.j1_rad;
  return [x * Math.cos(j1) + y * Math.sin(j1), z];
}}

function setArcPlane(p) {{
  arcPlane = p;
  for (const id of ['YZ', 'XZ', 'RZ']) {{
    document.getElementById('btn' + id).classList.toggle('active', id === p);
  }}
  drawArcChart();
}}

function drawArcChart() {{
  const {{ ctx, W, H }} = setupCtx('cArc');
  const pPts = DATA.planned_samples.map(s => projectArc(s.tip));
  const aPts = DATA.actual_samples.map(s => projectArc(s.tip));
  const all = pPts.concat(aPts);
  let xMin = Infinity, xMax = -Infinity, zMin = 0, zMax = 650;
  for (const [x, z] of all) {{
    xMin = Math.min(xMin, x); xMax = Math.max(xMax, x);
    zMin = Math.min(zMin, z); zMax = Math.max(zMax, z);
  }}
  const margin = 50;
  xMin -= margin; xMax += margin; zMin = Math.min(0, zMin - 30); zMax += margin;

  const pad = {{ l: 58, r: 22, t: 20, b: 32 }};
  const pw = W - pad.l - pad.r, ph = H - pad.t - pad.b;
  const scale = Math.min(pw / Math.max(xMax - xMin, 1), ph / Math.max(zMax - zMin, 1));
  const ox = pad.l + (pw - (xMax - xMin) * scale) / 2;
  const oy = pad.t + (ph - (zMax - zMin) * scale) / 2;
  const sx = x => ox + (x - xMin) * scale;
  const sy = z => oy + (zMax - z) * scale;

  ctx.strokeStyle = '#1e293b'; ctx.lineWidth = 1; ctx.font = '11px monospace'; ctx.fillStyle = '#94a3b8';
  for (let z = 0; z <= zMax; z += 100) {{
    const py = sy(z);
    if (py >= pad.t && py <= H - pad.b) {{
      ctx.beginPath(); ctx.moveTo(pad.l, py); ctx.lineTo(W - pad.r, py); ctx.stroke();
      ctx.fillText(z.toFixed(0), 10, py + 4);
    }}
  }}
  // Tabletop Z=55mm safety threshold
  ctx.save();
  ctx.setLineDash([5, 4]);
  ctx.strokeStyle = '#f59e0b';
  ctx.beginPath(); ctx.moveTo(pad.l, sy(55)); ctx.lineTo(W - pad.r, sy(55)); ctx.stroke();
  ctx.fillStyle = '#fbbf24';
  ctx.fillText('Min-Z Safety (55mm)', pad.l + 6, sy(55) - 5);
  ctx.restore();

  plotLine(ctx, pPts, sx, sy, '#94a3b8', true, 2.0);
  plotLine(ctx, aPts, sx, sy, '#38bdf8', false, 2.4);

  // Highlight key poses
  const findPhase = name => DATA.planned_samples.find(s => s.p === name);
  const relSample = DATA.planned_samples.find(s => s.p === 'forward_whip' && s.g >= 0.79);
  const markers = [
    ['ready', findPhase('ready_hold'), '#22c55e'],
    ['back', findPhase('back_pause'), '#f97316'],
    ['release', relSample, '#ef4444'],
    ['fwd', findPhase('follow_through'), '#a855f7'],
  ];
  for (const [label, s, col] of markers) {{
    if (!s) continue;
    const [mx, mz] = projectArc(s.tip);
    ctx.fillStyle = col;
    ctx.beginPath(); ctx.arc(sx(mx), sy(mz), 5, 0, Math.PI * 2); ctx.fill();
    ctx.fillStyle = '#f8fafc';
    ctx.fillText(label, sx(mx) + 7, sy(mz) + 4);
  }}
  ctx.fillStyle = '#cbd5e1';
  ctx.fillText(arcPlane + ' (mm)', 8, 14);
}}

function renderKeyframes() {{
  const kfs = DATA.keyframes || [];
  const slider = document.getElementById('kfSlider');
  document.getElementById('kfInfo').textContent = `${{kfs.length}} 个同步关键帧`;
  if (!kfs.length) {{
    document.getElementById('kfStage').innerHTML = '<div class="cam-err">无可用相机关键帧</div>';
    return;
  }}
  slider.max = String(kfs.length - 1);
  const strip = document.getElementById('kfStrip');
  strip.innerHTML = kfs.map((kf, i) => {{
    const imgPath = Object.values(kf.images || {{}}).find(v => typeof v === 'string' && !v.startsWith('ERROR:'));
    const imgHtml = imgPath ? `<img src="${{imgPath}}" loading="lazy" />` : `<div style="height:74px;display:flex;align-items:center;justify-content:center;color:#64748b">无图</div>`;
    const tc = kf.t_cast != null ? `t=${{kf.t_cast.toFixed(2)}}s` : `tw=${{kf.t_wall.toFixed(2)}}s`;
    return `<div class="thumb" id="th_${{i}}" onclick="selectKf(${{i}})">${{imgHtml}}<div>#${{kf.idx}} ${{kf.phase}}</div><div>${{tc}} | ${{kf.tip_vel_act_ms.toFixed(2)}}m/s</div></div>`;
  }}).join('');
  selectKf(0);
}}

function selectKf(i) {{
  const kfs = DATA.keyframes || [];
  if (!kfs.length) return;
  curKf = Math.max(0, Math.min(kfs.length - 1, i));
  document.getElementById('kfSlider').value = String(curKf);
  const kf = kfs[curKf];
  const tc = kf.t_cast != null ? `t_cast=${{kf.t_cast.toFixed(2)}}s` : `t_wall=${{kf.t_wall.toFixed(2)}}s`;
  document.getElementById('kfMeta').textContent =
    `#${{kf.idx}} | ${{kf.phase}} | ${{tc}} | tip=[${{kf.tip_act_mm.map(v => v.toFixed(0)).join(', ')}}]mm | v=${{kf.tip_vel_act_ms.toFixed(3)}} m/s | gripper=${{kf.gripper_actual.toFixed(2)}}`;

  const cams = Object.entries(kf.images || {{}});
  const stage = document.getElementById('kfStage');
  if (!cams.length) {{
    stage.innerHTML = '<div class="cam-err">未配置启用相机</div>';
  }} else {{
    stage.innerHTML = cams.map(([cid, val]) => {{
      const ok = typeof val === 'string' && !val.startsWith('ERROR:');
      const body = ok
        ? `<img src="${{val}}" alt="${{cid}}" />`
        : `<div class="cam-err">${{val}}</div>`;
      return `<div class="cam-box"><div class="cam-title">${{cid}}</div>${{body}}</div>`;
    }}).join('');
  }}
  document.querySelectorAll('.thumb').forEach((el, idx) => el.classList.toggle('active', idx === curKf));
}}

function stepKf(delta) {{ selectKf(curKf + delta); }}

initHeaderAndKPIs();
drawJointsChart();
drawSpeedChart();
drawTorqueChart();
drawArcChart();
renderKeyframes();
</script>
</body>
</html>
"""
    path.write_text(html_doc, encoding="utf-8")


# ---------------------------------------------------------------------------
# Mode 2 & 3: Wall-clock-locked 50 Hz Executor (--dry-run / --live)
# ---------------------------------------------------------------------------
def run_execute(
    verifier: PinocchioVerifier,
    live_mode: bool,
    freq_pct: float,
    j1_rad: float,
    config_path: Path,
    output_root: Path,
    capture_hz: float,
    hold_rod: bool = True,
    rod_cal_path: Path = Path(r"E:\Panthera3D\rod_grip_calibration.json"),
) -> int:
    rod_cal = None
    if hold_rod and rod_cal_path.exists():
        rod_cal = json.loads(rod_cal_path.read_text(encoding="utf-8"))
    hold_cmd_rad = float(rod_cal["hold_cmd_rad"]) if rod_cal else GRIPPER_CLOSED
    hold_tqe_nm = float(rod_cal["hold_torque_nm"]) if rod_cal else GRIPPER_TORQUE
    mode_tag = "live" if live_mode else "dry-run"
    ts_str = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    session_id = f"{ts_str}_{mode_tag}_{freq_pct:.1f}pct"
    session_dir = output_root / "runs" / session_id
    frames_dir = session_dir / "frames"
    session_dir.mkdir(parents=True, exist_ok=True)
    frames_dir.mkdir(parents=True, exist_ok=True)

    planned_path = session_dir / "planned.json"
    telemetry_path = session_dir / "executed_telemetry.jsonl"
    keyframes_path = session_dir / "keyframes.json"
    report_path = session_dir / "cast_report.html"

    cameras = load_camera_config(config_path)
    cam_rig = CameraRig(cameras)

    robot: Any = LiveArm() if live_mode else DryRunArm(verifier, j1_rad=j1_rad)
    home6 = robot.get_home6()
    effective_j1 = float(home6[0]) if live_mode else float(j1_rad)

    # Generate & Pinocchio-verify full trajectory BEFORE any motion
    planned = generate_trajectory(
        verifier=verifier,
        j1_rad=effective_j1,
        freq_pct=freq_pct,
        group_id=f"{mode_tag}_{freq_pct:.1f}pct",
    )
    write_trajectory_json(planned_path, planned)

    schedule, total_cast_dur, waypoints = build_phase_schedule(
        effective_j1, planned["freq_scale"]
    )
    q_ready = list(waypoints["ready"])
    peak_planned_jvel = float(planned["metrics"]["peak_joint_vel_rad_s"])
    cast_motor_vel = min(
        max(peak_planned_jvel * 1.25, LIVE_MOTOR_VEL_MIN), LIVE_MOTOR_VEL_MAX
    )

    print(
        f"[standard_cast] Session {session_id} | mode={mode_tag} | "
        f"J1={effective_j1:.4f} rad | freq={freq_pct:.1f}% | dur={total_cast_dur:.2f}s | "
        f"motor_vel={cast_motor_vel:.3f} rad/s"
    )

    # Signal handling for drop-proof fold on SIGINT / SIGTERM
    stop_requested = False

    def _on_signal(signum: int, _frame: Any) -> None:
        nonlocal stop_requested
        stop_requested = True
        print(
            f"\n[WARN] Caught signal {signum}; interrupting cast for safe fold...",
            file=sys.stderr,
        )

    prev_sigint = signal.signal(signal.SIGINT, _on_signal)
    prev_sigterm = None
    if hasattr(signal, "SIGTERM"):
        prev_sigterm = signal.signal(signal.SIGTERM, _on_signal)

    q_cmd = list(home6)
    last_gripper_cmd: Optional[float] = None
    fault_aborted = False

    keyframes: List[Dict[str, Any]] = []
    pending_kf_futures: List[Tuple[int, List[concurrent.futures.Future]]] = []
    cast_records: List[Dict[str, Any]] = []

    t_run_start = time.perf_counter()
    capture_period = 1.0 / max(float(capture_hz), 0.1)
    actual_cast_dur = 0.0
    peak_actual_jvel = 0.0
    peak_actual_tip_speed = 0.0
    peak_actual_torque = 0.0

    telemetry_fh = telemetry_path.open("w", encoding="utf-8")

    def maybe_set_gripper(g_target: float) -> None:
        nonlocal last_gripper_cmd
        eff_g = hold_cmd_rad if hold_rod else float(g_target)
        eff_t = hold_tqe_nm if hold_rod else GRIPPER_TORQUE
        if last_gripper_cmd is None or abs(eff_g - last_gripper_cmd) > 1e-6:
            if live_mode:
                robot.set_gripper(eff_g, max_tqu=eff_t)
            else:
                robot.set_gripper(eff_g)
            last_gripper_cmd = eff_g

    def log_tick(
        phase: str,
        t_wall: float,
        t_cast: Optional[float],
        q_c: Sequence[float],
        dq_c: Sequence[float],
        g_cmd: float,
        fb: Dict[str, Any],
    ) -> Dict[str, Any]:
        nonlocal peak_actual_jvel, peak_actual_tip_speed, peak_actual_torque
        tip_cmd_mm, tip_vel_cmd_ms, grav_tqe = verifier.compute_fk_vel_gravity(
            q_c, dq_c
        )
        tip_act_mm, tip_vel_act_ms, _ = verifier.compute_fk_vel_gravity(
            fb["q_actual"], fb["dq_actual"]
        )
        rec = {
            "t_wall": round(t_wall, 4),
            "t_cast": round(t_cast, 4) if t_cast is not None else None,
            "phase": phase,
            "q_cmd": [round(float(v), 6) for v in q_c],
            "q_actual": fb["q_actual"],
            "dq_actual": fb["dq_actual"],
            "torque": fb["torque"],
            "mode": fb["mode"],
            "fault": fb["fault"],
            "gripper_cmd": round(float(g_cmd), 4),
            "gripper_actual": fb["gripper_actual"],
            "tip_cmd_mm": tip_cmd_mm,
            "tip_act_mm": tip_act_mm,
            "tip_vel_cmd_ms": tip_vel_cmd_ms,
            "tip_vel_act_ms": tip_vel_act_ms,
            "gravity_tqe_nm": grav_tqe,
        }
        telemetry_fh.write(json.dumps(rec, ensure_ascii=False) + "\n")
        if t_cast is not None:
            cast_records.append(rec)
            peak_actual_jvel = max(
                peak_actual_jvel, max(abs(v) for v in fb["dq_actual"])
            )
            peak_actual_tip_speed = max(peak_actual_tip_speed, tip_vel_act_ms)
            peak_actual_torque = max(
                peak_actual_torque, max(abs(v) for v in fb["torque"][:6])
            )
        return rec

    def trigger_keyframe(rec: Dict[str, Any]) -> None:
        kf_idx = len(keyframes)
        futs = cam_rig.submit_capture(frames_dir, kf_idx, rec["phase"])
        keyframes.append(
            {
                "idx": kf_idx,
                "t_wall": rec["t_wall"],
                "t_cast": rec["t_cast"],
                "phase": rec["phase"],
                "q_cmd": rec["q_cmd"],
                "q_actual": rec["q_actual"],
                "gripper_cmd": rec["gripper_cmd"],
                "gripper_actual": rec["gripper_actual"],
                "tip_cmd_mm": rec["tip_cmd_mm"],
                "tip_act_mm": rec["tip_act_mm"],
                "tip_vel_act_ms": rec["tip_vel_act_ms"],
                "images": {},
            }
        )
        pending_kf_futures.append((kf_idx, futs))

    def execute_cosine_ramp(
        q_target: Sequence[float],
        vel_rad_s: float,
        phase: str,
        allow_interrupt: bool = True,
    ) -> None:
        nonlocal q_cmd
        q_start = list(q_cmd)
        q_end = [float(v) for v in q_target[:6]]
        max_delta = max(abs(q_end[i] - q_start[i]) for i in range(6))
        if max_delta < 1e-4:
            q_cmd = list(q_end)
            return

        # Cosine ramp peak velocity is (pi/2) * delta / T => T = (pi/2) * max_delta / vel
        dur = max(DT, (0.5 * math.pi * max_delta) / max(vel_rad_s, 0.05))
        n_steps = max(1, int(math.ceil(dur / DT)))
        ramp_motor_vel = min(
            max(vel_rad_s * 1.25, LIVE_RAMP_VEL_MIN), LIVE_RAMP_VEL_MAX
        )
        t_seg_start = time.perf_counter()

        for step in range(1, n_steps + 1):
            if allow_interrupt and stop_requested:
                return
            u = step / float(n_steps)
            s = 0.5 * (1.0 - math.cos(math.pi * u))
            ds_dt = (0.5 * math.pi * math.sin(math.pi * u)) / (n_steps * DT)
            q_cmd = [q_start[i] + s * (q_end[i] - q_start[i]) for i in range(6)]
            dq_cmd = [ds_dt * (q_end[i] - q_start[i]) for i in range(6)]
            fb = robot.step_command(q_cmd, ramp_motor_vel, DT)
            g_cur = last_gripper_cmd if last_gripper_cmd is not None else GRIPPER_CLOSED
            log_tick(phase, time.perf_counter() - t_run_start, None, q_cmd, dq_cmd, g_cur, fb)
            if live_mode:
                next_t = t_seg_start + step * DT
                rem = next_t - time.perf_counter()
                if rem > 0.0:
                    time.sleep(rem)
        q_cmd = list(q_end)

    def safe_fold() -> None:
        """Drop-proof smooth fold: q_cmd -> q_ready -> Stage 1 (J2,J4..6->home) -> Stage 2 (J3->home)."""
        print("[standard_cast] Executing drop-proof smooth fold to home...")
        already_j2_456_home = (
            abs(q_cmd[1] - home6[1]) < 0.05
            and max(abs(q_cmd[i] - home6[i]) for i in (0, 3, 4, 5)) < 0.05
        )
        if already_j2_456_home:
            execute_cosine_ramp(home6, FOLD_VEL_RAD_S, "fold_j3", allow_interrupt=False)
        else:
            execute_cosine_ramp(q_ready, FOLD_VEL_RAD_S, "fold_ready", allow_interrupt=False)
            q_stage1 = [
                home6[0],
                home6[1],
                q_ready[2],
                home6[3],
                home6[4],
                home6[5],
            ]
            execute_cosine_ramp(q_stage1, FOLD_VEL_RAD_S, "fold_j2_456", allow_interrupt=False)
            execute_cosine_ramp(home6, FOLD_VEL_RAD_S, "fold_j3", allow_interrupt=False)

        # Brief settle hold at home6 in live mode
        if live_mode:
            for _ in range(int(round(0.4 * CONTROL_HZ))):
                fb = robot.step_command(home6, LIVE_RAMP_VEL_MIN, DT)
                g_cur = last_gripper_cmd if last_gripper_cmd is not None else GRIPPER_CLOSED
                log_tick("fold_hold", time.perf_counter() - t_run_start, None, home6, [0.0] * 6, g_cur, fb)
                time.sleep(DT)

    try:
        # Smooth two-stage unfold: home6 -> [home6[0], home6[1], 1.45, home6[3..5]] -> q_ready
        maybe_set_gripper(GRIPPER_CLOSED)
        q_unfold1 = list(home6)
        q_unfold1[2] = q_ready[2]
        print(f"[standard_cast] Unfold Stage 1: J3 -> {q_ready[2]:.2f} rad ({UNFOLD_VEL_RAD_S} rad/s)")
        execute_cosine_ramp(q_unfold1, UNFOLD_VEL_RAD_S, "unfold_j3", allow_interrupt=True)

        if not stop_requested:
            print(f"[standard_cast] Unfold Stage 2: -> q_ready ({UNFOLD_VEL_RAD_S} rad/s)")
            execute_cosine_ramp(q_ready, UNFOLD_VEL_RAD_S, "unfold_ready", allow_interrupt=True)

        if not stop_requested:
            print(f"[standard_cast] Starting wall-clock-locked 50 Hz cast ({total_cast_dur:.2f}s)...")
            t_cast_start = time.perf_counter()
            tick_idx = 0
            next_capture_t = 0.0
            prev_phase: Optional[str] = None
            prev_g_cmd: Optional[float] = None

            while not stop_requested:
                now = time.perf_counter()
                t_now = now - t_cast_start
                is_final = t_now >= total_cast_dur
                t_eval = total_cast_dur if is_final else t_now

                phase, _u, q_eval, dq_eval, _ddq, g_cmd = evaluate_schedule(
                    schedule, t_eval
                )
                q_cmd = list(q_eval)

                # Edge-triggered gripper command ONLY on state transition
                maybe_set_gripper(g_cmd)

                fb = robot.step_command(q_cmd, cast_motor_vel, DT)
                rec = log_tick(
                    phase=phase,
                    t_wall=time.perf_counter() - t_run_start,
                    t_cast=t_eval,
                    q_c=q_cmd,
                    dq_c=dq_eval,
                    g_cmd=g_cmd,
                    fb=fb,
                )

                # Synchronized non-blocking dual-camera capture at ~capture_hz + key events
                phase_changed = phase != prev_phase
                gripper_changed = prev_g_cmd is not None and abs(g_cmd - prev_g_cmd) > 1e-6
                if (
                    t_eval >= next_capture_t - 1e-6
                    or phase_changed
                    or gripper_changed
                    or is_final
                ):
                    trigger_keyframe(rec)
                    while next_capture_t <= t_eval + 1e-6:
                        next_capture_t += capture_period

                prev_phase = phase
                prev_g_cmd = g_cmd
                actual_cast_dur = t_eval

                if is_final:
                    break

                tick_idx += 1
                next_wake = t_cast_start + tick_idx * DT
                sleep_s = next_wake - time.perf_counter()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)

            actual_cast_dur = time.perf_counter() - t_cast_start
            print(
                f"[standard_cast] Cast finished: wall_dur={actual_cast_dur:.3f}s "
                f"(planned {total_cast_dur:.3f}s), cast_ticks={len(cast_records)}, "
                f"peak_tip={peak_actual_tip_speed:.3f} m/s, keyframes={len(keyframes)}"
            )

    except MotorFaultError as exc:
        fault_aborted = True
        print(f"[ERROR] Hardware safety abort: {exc}", file=sys.stderr)
    except KeyboardInterrupt:
        print("\n[WARN] KeyboardInterrupt; proceeding to safe fold...", file=sys.stderr)
    except Exception as exc:
        print(f"[ERROR] Cast error: {type(exc).__name__}: {exc}", file=sys.stderr)
    finally:
        if not fault_aborted:
            try:
                safe_fold()
            except Exception as fold_exc:
                print(
                    f"[ERROR] Safe fold failed: {type(fold_exc).__name__}: {fold_exc}",
                    file=sys.stderr,
                )
        telemetry_fh.close()
        for kf_idx, futs in pending_kf_futures:
            keyframes[kf_idx]["images"] = cam_rig.resolve_capture(futs)
        cam_rig.close()
        robot.close()
        signal.signal(signal.SIGINT, prev_sigint)
        if prev_sigterm is not None:
            signal.signal(signal.SIGTERM, prev_sigterm)

    keyframes_path.write_text(
        json.dumps(keyframes, indent=2, ensure_ascii=False), encoding="utf-8"
    )

    meta = {
        "session_id": session_id,
        "mode": mode_tag,
        "j1_rad": round(effective_j1, 6),
        "freq_pct": round(float(freq_pct), 4),
        "freq_scale": planned["freq_scale"],
        "planned_duration_s": planned["duration_s"],
        "actual_cast_duration_s": round(actual_cast_dur, 4),
        "cast_ticks": len(cast_records),
        "capture_hz": float(capture_hz),
        "cast_motor_vel_rad_s": round(cast_motor_vel, 4),
        "peak_actual_joint_vel_rad_s": round(peak_actual_jvel, 5),
        "peak_actual_tip_speed_ms": round(peak_actual_tip_speed, 5),
        "peak_actual_torque_nm": round(peak_actual_torque, 4),
        "fault_aborted": fault_aborted,
    }
    write_cast_report_html(report_path, meta, planned, cast_records, keyframes)

    ok_cam_counts: Dict[str, int] = {}
    for kf in keyframes:
        for cid, val in kf.get("images", {}).items():
            if isinstance(val, str) and not val.startswith("ERROR:"):
                ok_cam_counts[cid] = ok_cam_counts.get(cid, 0) + 1

    print(f"[standard_cast] Session artifacts written to {session_dir}:")
    print(f"  planned   : {planned_path}")
    print(f"  telemetry : {telemetry_path} ({len(cast_records)} cast ticks)")
    print(f"  keyframes : {keyframes_path} ({len(keyframes)} keyframes, captured={ok_cam_counts})")
    print(f"  report    : {report_path}")
    return 1 if fault_aborted else 0


# ---------------------------------------------------------------------------
# CLI entrypoint
# ---------------------------------------------------------------------------
def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description=(
            "Panthera-HT standard parametric fishing-line casting trajectory "
            "generator, 0.5%-step dataset exporter, and 50 Hz safe executor."
        )
    )
    mode = p.add_mutually_exclusive_group(required=True)
    mode.add_argument(
        "--generate",
        action="store_true",
        help="Generate 0.5%-step frequency sweep dataset and standard 100% baseline.",
    )
    mode.add_argument(
        "--dry-run",
        action="store_true",
        help="Run offline wall-clock-locked 50 Hz cast simulation with camera capture.",
    )
    mode.add_argument(
        "--live",
        action="store_true",
        help="Execute wall-clock-locked 50 Hz cast on real Panthera-HT hardware.",
    )
    p.add_argument("--start-pct", type=float, default=95.0, help="Sweep start percent (default: 95.0)")
    p.add_argument("--step-pct", type=float, default=0.5, help="Sweep step percent (default: 0.5)")
    p.add_argument("--count", type=int, default=21, help="Number of sweep groups (default: 21)")
    p.add_argument("--j1-rad", type=float, default=DEFAULT_J1_RAD, help="Base J1 angle in rad (default: -1.5526)")
    p.add_argument("--freq-pct", type=float, default=100.0, help="Execution frequency percent (default: 100.0)")
    p.add_argument("--config", type=Path, default=DEFAULT_CONFIG_PATH, help="Camera config JSON path")
    p.add_argument("--capture-hz", type=float, default=4.0, help="Target dual-camera capture Hz (default: 4.0)")
    p.add_argument("--output-root", type=Path, default=DEFAULT_OUTPUT_ROOT, help="Output root directory")
    p.add_argument("--release-line", action="store_true", help="Allow opening gripper mid-cast (ONLY when NOT holding a real rod)")
    p.add_argument("--rod-cal", type=Path, default=Path(r"E:\Panthera3D\rod_grip_calibration.json"), help="Rod grip calibration JSON path")
    return p


def main(argv: Optional[Sequence[str]] = None) -> int:
    args = build_arg_parser().parse_args(argv)
    verifier = PinocchioVerifier()

    if args.generate:
        return run_generate(
            verifier=verifier,
            output_root=args.output_root,
            start_pct=args.start_pct,
            step_pct=args.step_pct,
            count=args.count,
            j1_rad=args.j1_rad,
        )

    return run_execute(
        verifier=verifier,
        live_mode=bool(args.live),
        freq_pct=args.freq_pct,
        j1_rad=args.j1_rad,
        config_path=args.config,
        output_root=args.output_root,
        capture_hz=args.capture_hz,
        hold_rod=not bool(args.release_line),
        rod_cal_path=args.rod_cal,
    )


if __name__ == "__main__":
    raise SystemExit(main())
