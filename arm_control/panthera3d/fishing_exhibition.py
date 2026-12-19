"""Automated, long-running Panthera-HT fishing-rod casting exhibition program.

Drives Panthera-HT smoothly through live_dashboard.py (default http://127.0.0.1:8765)
so visitors can watch both the physical robot and the live 3D Digital Twin + Dual
MaixCAM2 monitor simultaneously.

Safety design:
- Strictly bypasses Windows system HTTP/HTTPS proxy for localhost API traffic.
- Continuous 50 ms safety supervisor: motor faults, arm joint |torque| > 18.0 Nm,
  and 5-consecutive-poll gripper slip detection when holding a real rod.
- Drop-proof SIGINT/SIGTERM and finally handler: smoothly folds home at 0.22 rad/s,
  waits until control_active == False, resets vel_cap to 0.15 rad/s and disarms,
  while NEVER opening the gripper when hold_rod=True.
"""

from __future__ import annotations

import argparse
import datetime as _dt
import json
import math
import signal
import threading
import sys
import time
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple

DEFAULT_URL = "http://127.0.0.1:8765"
CAL_PATH = Path(__file__).resolve().with_name("rod_grip_calibration.json")
LOG_DIR = CAL_PATH.parent / "fishing_dataset" / "exhibition_logs"

DEFAULT_ROD_CAL: Dict[str, float] = {
    "hold_cmd_rad": 0.0,
    "hold_torque_nm": 0.75,
    "settled_pos_rad": 0.02,
    "slip_warn_delta_rad": 0.12,
}

# Safety & motion constants
POLL_INTERVAL_S = 0.05
ARM_TORQUE_LIMIT_NM = 18.0
SLIP_CONSECUTIVE_LIMIT = 5
J1_MIN_RAD = -2.5
J1_MAX_RAD = 2.5
FOLDED_J3_THRESHOLD = 0.35

# Exhibition choreography joint targets (J2..J6 in radians)
Q_READY_2_6 = [1.35, 1.45, 0.0, 0.0, 0.0]
Q_BACK_2_6 = [0.90, 1.90, 0.65, 0.0, 0.0]
Q_CAST_2_6 = [1.62, 1.72, -0.45, 0.0, 0.0]
Q_BOBBER_UP_2_6 = [1.62, 1.72, -0.32, 0.0, 0.0]
Q_HOOK_2_6 = [1.38, 1.95, 0.35, 0.0, 0.0]
Q_TUG_DOWN_2_6 = [1.54, 1.80, -0.20, 0.0, 0.0]
Q_TUG_UP_2_6 = [1.40, 1.94, 0.30, 0.0, 0.0]


class StopRequested(Exception):
    """Raised internally when SIGINT/SIGTERM requests a clean drop-proof shutdown."""


def clamp(val: float, lo: float, hi: float) -> float:
    return min(max(val, lo), hi)


def load_rod_calibration(cal_path: Path = CAL_PATH) -> Tuple[Dict[str, float], bool]:
    """Load rod grip calibration JSON if present, else return safe defaults."""
    cal = dict(DEFAULT_ROD_CAL)
    if cal_path.exists():
        raw = json.loads(cal_path.read_text(encoding="utf-8"))
        for key in DEFAULT_ROD_CAL:
            if key in raw and raw[key] is not None:
                cal[key] = float(raw[key])
        return cal, True
    return cal, False


def valid_mode(state, offline):
    if offline:
        return (state.get("live_mode") is False and state.get("connected") is False
                and state.get("port") == "OFFLINE-SIM")
    return state.get("live_mode") is True and state.get("connected") is True


def folded(state):
    ctrl = state["control"]
    return (ctrl["control_active"] is False and ctrl["busy"] is False
            and abs(float(state["motors"][2]["pos_rad"])) < FOLDED_J3_THRESHOLD)


def validate_feedback(state):
    now = time.time()
    def fresh(stamp):
        return isinstance(stamp, (int, float)) and -0.25 <= now - stamp <= 0.5
    if not fresh(state.get("ts")):
        raise RuntimeError("仪表盘状态过期或时钟不同步")
    motors = state.get("motors", [])
    if len(motors) != 7:
        raise RuntimeError("需要七路电机反馈")
    for index, motor in enumerate(motors, 1):
        if not fresh(motor.get("stamp")):
            raise RuntimeError(f"电机 {index} 反馈时间异常")
        if motor.get("id") != index or not isinstance(motor.get("fault"), int):
            raise RuntimeError(f"电机 {index} 编号或故障字段异常")
        for key in ("pos_rad", "vel", "torque"):
            value = motor.get(key)
            if not isinstance(value, (int, float)) or not math.isfinite(value):
                raise RuntimeError(f"电机 {index} 反馈异常 {key}")
    ctrl = state.get("control", {})
    if any(type(ctrl.get(k)) is not bool for k in ("busy", "control_active")):
        raise RuntimeError("控制状态缺失")


class DashboardClient:
    """HTTP JSON client for live_dashboard.py bypassing Windows proxy settings."""

    def __init__(self, base_url: str) -> None:
        self.expect_offline = False
        self.base_url = base_url.rstrip("/")
        self._opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def request(
        self,
        method: str,
        path: str,
        body: Optional[Dict[str, Any]] = None,
        timeout: float = 8.0,
    ) -> Dict[str, Any]:
        data = json.dumps(body).encode("utf-8") if body is not None else None
        headers = {"Content-Type": "application/json"} if data is not None else {}
        req = urllib.request.Request(
            self.base_url + path, data=data, headers=headers, method=method
        )
        try:
            with self._opener.open(req, timeout=timeout) as resp:
                return json.loads(resp.read().decode("utf-8"))
        except urllib.error.HTTPError as exc:
            detail = ""
            try:
                err_body = exc.read().decode("utf-8", errors="replace")
                parsed = json.loads(err_body)
                detail = parsed.get("error") or err_body
            except Exception:
                detail = str(exc)
            raise RuntimeError(f"HTTP {exc.code} {method} {path}: {detail}") from exc
        except urllib.error.URLError as exc:
            raise RuntimeError(
                f"无法连接实时监控服务 {self.base_url} ({exc.reason})"
            ) from exc

    def get_state(self) -> Dict[str, Any]:
        return self.request("GET", "/api/state", timeout=8.0)

    def cmd(self, payload: Dict[str, Any], timeout: float = 8.0) -> Dict[str, Any]:
        payload = dict(payload, expect_offline=self.expect_offline)
        res = self.request("POST", "/api/cmd", payload, timeout=timeout)
        if not res.get("ok"):
            raise RuntimeError(
                f"指令 {payload.get('action')} 被拒绝: {res.get('error', res)}"
            )
        return res

    def arm(self, enabled: bool) -> Dict[str, Any]:
        return self.cmd({"action": "arm", "enabled": bool(enabled)})

    def set_vel(self, vel: float) -> Dict[str, Any]:
        return self.cmd({"action": "set_vel", "vel": float(vel)})

    def gripper(self, pos: float, vel: float = 0.15, max_tqu: float = 0.75) -> Dict[str, Any]:
        return self.cmd(
            {
                "action": "gripper",
                "pos": float(pos),
                "vel": float(vel),
                "max_tqu": float(max_tqu),
            }
        )

    def unfold(self) -> Dict[str, Any]:
        return self.cmd({"action": "unfold"})

    def fold(self) -> Dict[str, Any]:
        return self.cmd({"action": "fold"})

    def goto(self, q_rad: List[float]) -> Dict[str, Any]:
        return self.cmd({"action": "goto", "q_rad": [float(v) for v in q_rad]})

    def snapshot(self) -> Dict[str, Any]:
        return self.request("POST", "/api/snapshot", body={}, timeout=12.0)


class ExhibitionRunner:
    """Long-running exhibition fishing-rod casting controller with safety supervisor."""

    def __init__(
        self,
        client: DashboardClient,
        args: argparse.Namespace,
        rod_cal: Dict[str, float],
        log_path: Path,
    ) -> None:
        self.client = client
        self.args = args
        self.hold_rod = not bool(args.release_line)
        self.offline_ok = bool(args.offline_ok)
        self.client.expect_offline = self.offline_ok
        self.hold_cmd_rad = float(rod_cal["hold_cmd_rad"])
        self.hold_torque_nm = float(rod_cal["hold_torque_nm"])
        self.settled_pos_rad = float(rod_cal["settled_pos_rad"])
        self.slip_warn_delta_rad = float(rod_cal["slip_warn_delta_rad"])
        self.log_path = log_path

        self.stop_requested = False
        self._stop_signal_printed = False
        self._slip_streak = 0
        self._last_grip_stamp = None
        self.j1_base = 0.0
        self.completed_cycles = 0

    def handle_stop_signal(self, signum: int, _frame: Any) -> None:
        self.stop_requested = True
        if not self._stop_signal_printed:
            self._stop_signal_printed = True
            sig_name = signal.Signals(signum).name
            print(
                f"\n[STOP] 收到 {sig_name} 停止信号，将在当前动作平稳完成后安全收竿折回（夹爪保持夹持）...",
                flush=True,
            )

    def _check_stop(self) -> None:
        if self.stop_requested:
            raise StopRequested()

    def _interruptible_sleep(self, seconds: float, step: float = POLL_INTERVAL_S) -> None:
        if seconds <= 0.0:
            self._check_stop()
            return
        deadline = time.monotonic() + seconds
        while True:
            self._check_stop()
            rem = deadline - time.monotonic()
            if rem <= 0.0:
                return
            self._check_safety(self.client.get_state(), "pause")
            time.sleep(min(step, rem))

    def _check_safety(
        self, state: Dict[str, Any], label: str, check_slip: bool = True
    ) -> Tuple[float, float]:
        """Validate connection, faults, arm joint torques, and gripper slip.

        Returns (instant_max_arm_vel, instant_max_arm_torque).
        """
        if not valid_mode(state, self.offline_ok):
            raise RuntimeError(f"机械臂在 {label} 期间断开连接")

        validate_feedback(state)
        motors = state["motors"]

        inst_vel = 0.0
        inst_tqe = 0.0
        for idx, m in enumerate(motors):
            fault = int(m.get("fault", 0))
            if fault != 0:
                raise RuntimeError(
                    f"电机 ID {m.get('id', idx + 1)} ({m.get('name', '')}) "
                    f"在 {label} 期间发生故障 fault={fault}"
                )
            if idx < 6:
                vel = abs(float(m.get("vel", 0.0)))
                tqe = abs(float(m.get("torque", 0.0)))
                inst_vel = max(inst_vel, vel)
                inst_tqe = max(inst_tqe, tqe)
                if tqe > ARM_TORQUE_LIMIT_NM:
                    raise RuntimeError(
                        f"关节 {m.get('name', f'J{idx + 1}')} 力矩超限 "
                        f"({float(m['torque']):+.2f} Nm, 阈值 {ARM_TORQUE_LIMIT_NM:.1f} Nm) 于 {label}"
                    )

        if check_slip and self.hold_rod and motors[6]["stamp"] != self._last_grip_stamp:
            self._last_grip_stamp = motors[6]["stamp"]
            g7_pos = float(motors[6].get("pos_rad", 0.0))
            delta = abs(g7_pos - self.settled_pos_rad)
            if delta > self.slip_warn_delta_rad:
                self._slip_streak += 1
                if self._slip_streak == 1:
                    print(
                        f"  [WARN] {label} 检测到夹爪偏移: {g7_pos:.4f} rad "
                        f"(标定 {self.settled_pos_rad:.4f} rad, |Δ|={delta:.4f} > {self.slip_warn_delta_rad:.3f})",
                        flush=True,
                    )
                if self._slip_streak >= SLIP_CONSECUTIVE_LIMIT:
                    raise RuntimeError("检测到夹爪滑移，中止展示，需核实现场状态")
            else:
                self._slip_streak = 0

        return inst_vel, inst_tqe

    def wait_idle(
        self,
        label: str,
        timeout: float = 35.0,
        track_tip_speed: bool = False,
        release_line_at_s: Optional[float] = None,
    ) -> Tuple[Dict[str, Any], float, float, float, float]:
        """Poll /api/state every 50 ms until control.busy is False.

        Returns (last_state, elapsed_s, peak_tip_ms, peak_j_vel, peak_tqe).
        """
        t0 = time.monotonic()
        prev_tip: Optional[List[float]] = None
        prev_t: Optional[float] = None
        peak_tip_ms = 0.0
        peak_j_vel = 0.0
        peak_tqe = 0.0
        released = False

        while time.monotonic() - t0 < timeout:
            state = self.client.get_state()
            inst_vel, inst_tqe = self._check_safety(
                state, label, check_slip=self.hold_rod
            )
            peak_j_vel = max(peak_j_vel, inst_vel)
            peak_tqe = max(peak_tqe, inst_tqe)

            if track_tip_speed:
                tip = state.get("gripper_xyz_mm")
                now_ts = float(state.get("ts", 0.0))
                if tip is not None and prev_tip is not None and now_ts > (prev_t or 0.0):
                    dist_m = (
                        math.sqrt(sum((a - b) ** 2 for a, b in zip(tip, prev_tip)))
                        / 1000.0
                    )
                    spd = dist_m / (now_ts - prev_t)
                    if spd < 5.0:
                        peak_tip_ms = max(peak_tip_ms, spd)
                prev_tip, prev_t = tip, now_ts

            elapsed = time.monotonic() - t0
            if (
                release_line_at_s is not None
                and (not self.hold_rod)
                and (not released)
                and elapsed >= release_line_at_s
            ):
                self.client.gripper(0.80, vel=0.25, max_tqu=0.20)
                released = True

            ctrl = state.get("control", {})
            if not ctrl.get("busy", False):
                return state, elapsed, peak_tip_ms, peak_j_vel, peak_tqe

            time.sleep(POLL_INTERVAL_S)

        raise RuntimeError(f"等待 {label} 完成超时 ({timeout:.1f}s)")

    def goto(
        self,
        q_rad: List[float],
        vel: float,
        label: str,
        track_tip_speed: bool = False,
        timeout: float = 35.0,
        release_line_at_s: Optional[float] = None,
    ) -> Tuple[Dict[str, Any], float, float, float, float]:
        self._check_stop()
        self.client.set_vel(vel)
        self.client.goto(q_rad)
        return self.wait_idle(
            label,
            timeout=timeout,
            track_tip_speed=track_tip_speed,
            release_line_at_s=release_line_at_s,
        )

    def enforce_rod_clamp(self) -> None:
        if self.hold_rod:
            self.client.gripper(
                self.hold_cmd_rad, vel=0.15, max_tqu=self.hold_torque_nm
            )
        else:
            self.client.gripper(0.04, vel=0.20, max_tqu=0.25)

    def check_start(self, state):
        self._check_safety(state, "preflight", check_slip=False)
        if not folded(state) or state["control"].get("armed") is not False:
            raise RuntimeError("启动前需要机械臂已折回且控制面板已上锁")
        self.check_grip(state)

    def check_grip(self, state):
        if self.hold_rod and not self.offline_ok:
            pos = state["motors"][6]["pos_rad"]
            delta = abs(pos - self.settled_pos_rad)
            if not math.isfinite(delta) or not delta <= self.slip_warn_delta_rad:
                raise RuntimeError(f"夹爪角度 {pos:.4f} rad 偏离持竿标定，禁止展开")

    def supervised_snapshot(self):
        done = threading.Event()
        result = {}
        def capture():
            try:
                result["data"] = self.client.snapshot()
            except Exception as exc:
                result["error"] = str(exc)
            finally:
                done.set()
        threading.Thread(target=capture, daemon=True).start()
        deadline = time.monotonic() + 13
        while not done.wait(POLL_INTERVAL_S):
            self._check_stop()
            self._check_safety(self.client.get_state(), "snapshot")
            if time.monotonic() >= deadline:
                raise RuntimeError("抓拍等待超时")
        self._check_stop()
        self._check_safety(self.client.get_state(), "snapshot")
        if "error" in result:
            print("[WARN] 抓拍失败", result["error"], flush=True)
            return None
        return result["data"].get("snapshot_dir")

    def unfold_to_ready(self, is_initial: bool = False) -> Dict[str, Any]:
        self._check_stop()
        state = self.client.get_state()
        self._check_safety(state, "preflight", check_slip=False)
        self.check_grip(state)
        self.client.arm(True)
        self.enforce_rod_clamp()
        self.client.set_vel(0.26)
        self.client.unfold()
        state, _, _, _, _ = self.wait_idle("unfold", timeout=45.0)
        if is_initial:
            self.j1_base = clamp(
                float(state["motors"][0]["pos_rad"]), J1_MIN_RAD, J1_MAX_RAD
            )
        return state

    def fold_for_rest(self) -> Dict[str, Any]:
        self.client.set_vel(0.24)
        self.client.fold()
        t0 = time.monotonic()
        while time.monotonic() - t0 < 60.0:
            state = self.client.get_state()
            self._check_safety(state, "periodic_fold", check_slip=self.hold_rod)
            ctrl = state.get("control", {})
            if folded(state):
                return state
            time.sleep(POLL_INTERVAL_S)
        raise RuntimeError("周期冷却折回超时 (60.0s)")

    def rest_cooldown(self, rest_sec: float) -> None:
        if rest_sec <= 0.0:
            return
        deadline = time.monotonic() + rest_sec
        last_print_sec = -1
        last_state_check = 0.0
        while True:
            self._check_stop()
            now = time.monotonic()
            rem = deadline - now
            if rem <= 0.0:
                break

            rem_ceil = int(math.ceil(rem))
            should_print = (
                last_print_sec < 0
                or rem_ceil <= 3
                or (rem_ceil % 5 == 0 and rem_ceil != last_print_sec)
            )
            if should_print and rem_ceil != last_print_sec:
                last_print_sec = rem_ceil
                print(
                    f"  [冷却] 冷却休息中，保持夹持鱼竿... 剩余 {rem_ceil}s",
                    flush=True,
                )

            if now - last_state_check >= POLL_INTERVAL_S * 0.99:
                last_state_check = now
                state = self.client.get_state()
                self._check_safety(state, "rest_cooldown", check_slip=self.hold_rod)

            time.sleep(min(POLL_INTERVAL_S, rem))

    def _append_log(self, entry: Dict[str, Any]) -> None:
        self.log_path.parent.mkdir(parents=True, exist_ok=True)
        with self.log_path.open("a", encoding="utf-8") as fh:
            fh.write(json.dumps(entry, ensure_ascii=False) + "\n")
            fh.flush()

    def run_cycle(self, k: int) -> Dict[str, Any]:
        cycle_t0 = time.monotonic()
        sway_deg = float(self.args.sway_deg)
        sway_pattern = [-sway_deg, 0.0, +sway_deg, 0.0]
        sway = sway_pattern[(k - 1) % 4]
        j1 = clamp(self.j1_base + math.radians(sway), J1_MIN_RAD, J1_MAX_RAD)

        cycle_peak_tqe = 0.0
        cycle_peak_j_vel = 0.0

        # If running empty-handed --release-line, re-close before next cast
        if not self.hold_rod:
            self.client.gripper(0.04, vel=0.20, max_tqu=0.25)

        # 1. Aim Yaw (选点瞄准)
        _, _, _, v1, t1 = self.goto(
            [j1] + Q_READY_2_6, vel=0.30, label=f"cycle#{k}:aim_yaw"
        )
        cycle_peak_j_vel = max(cycle_peak_j_vel, v1)
        cycle_peak_tqe = max(cycle_peak_tqe, t1)

        # 2. Backswing (蓄力后拉)
        _, _, _, v2, t2 = self.goto(
            [j1] + Q_BACK_2_6, vel=0.30, label=f"cycle#{k}:backswing"
        )
        cycle_peak_j_vel = max(cycle_peak_j_vel, v2)
        cycle_peak_tqe = max(cycle_peak_tqe, t2)
        self._interruptible_sleep(0.40)

        # 3. Forward Cast (连续甩竿抛钩)
        cast_vel = float(self.args.cast_vel)
        release_at_s: Optional[float] = None
        if not self.hold_rod:
            max_delta = max(abs(a - b) for a, b in zip(Q_CAST_2_6, Q_BACK_2_6))
            est_cast_t = max(0.35, 1.875 * max_delta / cast_vel)
            release_at_s = min(0.85, 0.55 * est_cast_t)

        _, cast_dt, cast_tip_ms, cast_jvel, cast_tqe = self.goto(
            [j1] + Q_CAST_2_6,
            vel=cast_vel,
            label=f"cycle#{k}:forward_cast",
            track_tip_speed=True,
            release_line_at_s=release_at_s,
        )
        cycle_peak_j_vel = max(cycle_peak_j_vel, cast_jvel)
        cycle_peak_tqe = max(cycle_peak_tqe, cast_tqe)

        snapshot_dir: Optional[str] = None
        if self.args.snap_every > 0 and (k % self.args.snap_every == 0):
            snapshot_dir = self.supervised_snapshot()

        # 4. Bobber Watch (观漂微动)
        self._interruptible_sleep(0.80)
        _, _, _, vb1, tb1 = self.goto(
            [j1] + Q_BOBBER_UP_2_6, vel=0.25, label=f"cycle#{k}:bobber_up"
        )
        cycle_peak_j_vel = max(cycle_peak_j_vel, vb1)
        cycle_peak_tqe = max(cycle_peak_tqe, tb1)

        _, _, _, vb2, tb2 = self.goto(
            [j1] + Q_CAST_2_6, vel=0.25, label=f"cycle#{k}:bobber_down"
        )
        cycle_peak_j_vel = max(cycle_peak_j_vel, vb2)
        cycle_peak_tqe = max(cycle_peak_tqe, tb2)
        self._interruptible_sleep(0.80)

        # 5. Hook-Set & Reel-In (中鱼扬竿 + 遛鱼轻挑)
        hook_vel = float(self.args.hook_vel)
        _, hook_dt, hook_tip_ms, hook_jvel, hook_tqe = self.goto(
            [j1] + Q_HOOK_2_6,
            vel=hook_vel,
            label=f"cycle#{k}:hook_set",
            track_tip_speed=True,
        )
        cycle_peak_j_vel = max(cycle_peak_j_vel, hook_jvel)
        cycle_peak_tqe = max(cycle_peak_tqe, hook_tqe)

        _, _, _, vt1, tt1 = self.goto(
            [j1] + Q_TUG_DOWN_2_6, vel=0.55, label=f"cycle#{k}:tug_down"
        )
        cycle_peak_j_vel = max(cycle_peak_j_vel, vt1)
        cycle_peak_tqe = max(cycle_peak_tqe, tt1)

        _, _, _, vt2, tt2 = self.goto(
            [j1] + Q_TUG_UP_2_6, vel=0.75, label=f"cycle#{k}:tug_up"
        )
        cycle_peak_j_vel = max(cycle_peak_j_vel, vt2)
        cycle_peak_tqe = max(cycle_peak_tqe, tt2)

        # 6. Return Ready (平稳回位待命)
        state_end, _, _, vr, tr = self.goto(
            [self.j1_base] + Q_READY_2_6,
            vel=0.35,
            label=f"cycle#{k}:return_ready",
        )
        cycle_peak_j_vel = max(cycle_peak_j_vel, vr)
        cycle_peak_tqe = max(cycle_peak_tqe, tr)

        cycle_dt = time.monotonic() - cycle_t0
        g7 = state_end["motors"][6]
        g7_pos = float(g7.get("pos_rad", 0.0))
        g7_tqe = float(g7.get("torque", 0.0))

        entry: Dict[str, Any] = {
            "timestamp": _dt.datetime.now().isoformat(timespec="seconds"),
            "cycle": k,
            "sway_deg": round(sway, 2),
            "j1_rad": round(j1, 4),
            "cast_vel_cmd": round(cast_vel, 3),
            "hook_vel_cmd": round(hook_vel, 3),
            "cast_dt_s": round(cast_dt, 3),
            "cast_peak_tip_ms": round(cast_tip_ms, 3),
            "cast_peak_j_vel_rad_s": round(cast_jvel, 3),
            "cast_peak_torque_nm": round(cast_tqe, 3),
            "hook_dt_s": round(hook_dt, 3),
            "hook_peak_tip_ms": round(hook_tip_ms, 3),
            "hook_peak_j_vel_rad_s": round(hook_jvel, 3),
            "hook_peak_torque_nm": round(hook_tqe, 3),
            "cycle_peak_j_vel_rad_s": round(cycle_peak_j_vel, 3),
            "cycle_peak_torque_nm": round(cycle_peak_tqe, 3),
            "cycle_dt_s": round(cycle_dt, 3),
            "gripper_pos_rad": round(g7_pos, 4),
            "gripper_torque_nm": round(g7_tqe, 4),
            "hold_rod": self.hold_rod,
            "offline_mode": not bool(state_end.get("connected", False)),
            "fault_free": True,
            "snapshot_dir": snapshot_dir,
        }
        self._append_log(entry)
        self.completed_cycles = k

        print(
            f"[循环 #{k}] 甩竿 {cast_tip_ms:.2f} m/s | 扬竿 {hook_tip_ms:.2f} m/s | "
            f"峰值力矩 {cycle_peak_tqe:.1f} Nm | 夹爪 {g7_pos:.3f} rad ({g7_tqe:+.2f} Nm) | 无故障",
            flush=True,
        )
        return entry

    def safe_shutdown(self) -> bool:
        """Drop-proof fold + disarm sequence. Never opens the gripper."""
        ok = False
        try:
            state = self.client.get_state()
            self._check_safety(state, "shutdown", check_slip=False)
            needs_fold = not folded(state)
            if needs_fold:
                print(
                    "[SAFE-EXIT] 正在平稳收竿折回初始位 (0.22 rad/s)，夹爪保持当前夹持状态...",
                    flush=True,
                )
                self.client.set_vel(0.22)
                self.client.fold()
                t0 = time.monotonic()
                last_state = state
                while time.monotonic() - t0 < 60.0:
                    last_state = self.client.get_state()
                    self._check_safety(last_state, "shutdown", check_slip=False)
                    if folded(last_state):
                        break
                    time.sleep(POLL_INTERVAL_S)
                else:
                    raise RuntimeError("60 秒内未确认折回")
                g7 = last_state.get("motors", [{}] * 7)[6]
                print(
                    f"[SAFE-EXIT] 收竿折回完成! status={last_state.get('control', {}).get('status')}, "
                    f"gripper={float(g7.get('pos_rad', 0.0)):.3f} rad ({float(g7.get('torque', 0.0)):+.2f} Nm)",
                    flush=True,
                )
            else:
                print("[SAFE-EXIT] 机械臂已处于安全折叠位，无需重复折回。", flush=True)
            ok = True
        except Exception as exc:
            print(f"[SAFE-EXIT][WARN] 安全折回流程返回异常: {exc}", flush=True)
        finally:
            try:
                self.client.set_vel(0.15)
            except Exception as exc:
                ok = False
                print(f"[SAFE-EXIT][WARN] 恢复默认速度失败: {exc}", flush=True)
            try:
                self.client.arm(False)
                print(
                    "[EXIT] 已发送上锁指令。",
                    flush=True,
                )
            except Exception as exc:
                ok = False
                print(f"[SAFE-EXIT][WARN] 重新上锁失败: {exc}", flush=True)

        return ok


def build_arg_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        description="Panthera-HT 自动长时钓鱼流水线展示程序（通过 live_dashboard.py 驱动）。"
    )
    p.add_argument(
        "--url",
        default=DEFAULT_URL,
        help=f"live_dashboard.py 地址（默认 {DEFAULT_URL}）",
    )
    p.add_argument(
        "--cycles",
        type=int,
        default=0,
        help="展示循环次数（0 表示无限循环直至 Ctrl+C；N>0 运行 N 次后安全收竿）",
    )
    p.add_argument(
        "--cast-vel",
        type=float,
        default=1.05,
        help="正向甩竿速度 rad/s（默认 1.05，限幅 0.25..1.20）",
    )
    p.add_argument(
        "--hook-vel",
        type=float,
        default=1.05,
        help="中鱼扬竿速度 rad/s（默认 1.05，限幅 0.25..1.20）",
    )
    p.add_argument(
        "--sway-deg",
        type=float,
        default=10.0,
        help="J1 扇形扫水摆幅（度，默认 10.0，限幅 0.0..25.0，循环序列 [-sway, 0, +sway, 0]）",
    )
    p.add_argument(
        "--pause-sec",
        type=float,
        default=2.0,
        help="每轮循环结束后在待命位的停顿秒数（默认 2.0）",
    )
    p.add_argument(
        "--rest-every",
        type=int,
        default=5,
        help="每隔 N 轮平稳折回初始位为 J2/J3 冷却休息（0 禁用，默认 5）",
    )
    p.add_argument(
        "--rest-sec",
        type=float,
        default=15.0,
        help="周期冷却休息时长（秒，默认 15.0）",
    )
    p.add_argument(
        "--snap-every",
        type=int,
        default=5,
        help="每隔 N 轮触发 /api/snapshot 双目抓拍（0 禁用，默认 5）",
    )
    p.add_argument(
        "--release-line",
        action="store_true",
        help="仅限未夹持真实鱼竿的空载演示！默认全程紧握鱼竿绝不松爪",
    )
    p.add_argument(
        "--yes",
        action="store_true",
        help="跳过交互式安全确认（用于自动化/批处理启动）",
    )
    p.add_argument(
        "--offline-ok",
        action="store_true",
        help="仅允许连接 --offline 离线模拟仪表盘（connected=False）",
    )
    return p


def prompt_safety_confirmation(
    args: argparse.Namespace, rod_cal: Dict[str, float], cal_loaded: bool
) -> bool:
    mode_label = (
        "持续紧握鱼竿模式（全程绝不松爪）"
        if not args.release_line
        else "空载放线模式（--release-line，严禁夹持真实鱼竿！）"
    )
    cycles_label = "无限循环（按 Ctrl+C 平稳收竿停止）" if args.cycles == 0 else f"{args.cycles} 轮"
    rest_label = (
        f"每 {args.rest_every} 轮折回冷却 {args.rest_sec:.1f}s"
        if args.rest_every > 0
        else "已禁用"
    )
    cal_source = str(CAL_PATH) if cal_loaded else "内置安全默认值"

    print("=" * 68)
    print("  Panthera-HT 自动钓鱼流水线展示 — 启动前安全检查清单")
    print("=" * 68)
    print(f"  仪表盘地址 : {args.url}")
    print(f"  夹爪模式   : {mode_label}")
    print(
        f"  夹爪参数   : hold_cmd={rod_cal['hold_cmd_rad']:.3f} rad, "
        f"max_tqu={rod_cal['hold_torque_nm']:.2f} Nm, "
        f"settled={rod_cal['settled_pos_rad']:.4f} rad, "
        f"slip_warn={rod_cal['slip_warn_delta_rad']:.3f} rad ({cal_source})"
    )
    print(
        f"  运动参数   : 甩竿 {args.cast_vel:.2f} rad/s | 扬竿 {args.hook_vel:.2f} rad/s | "
        f"扫水 ±{args.sway_deg:.1f}° | 停顿 {args.pause_sec:.1f}s"
    )
    print(f"  展示计划   : {cycles_label} | 冷却策略: {rest_label}")
    print("-" * 68)
    print("  请逐项确认以下现场安全条件：")
    print("    [1] 空载 / 鱼竿已夹稳，夹爪与杆柄无松动")
    print("    [2] 机械臂周边半径 >= 1.5 m 范围内人员已清空")
    print("    [3] 机械臂后方及上方无障碍物（后拉蓄力空间充足）")
    print("    [4] 硬件急停按钮触手可及、已就绪")
    print("    [5] 长时运行期间，请定时手测 7 号夹爪与 J2/J3 电机温升")
    print("=" * 68)
    try:
        answer = input("确认以上全部条件后，请输入 START 并回车开始（直接回车安全取消）: ").strip()
    except (EOFError, KeyboardInterrupt):
        print("\n[CANCEL] 已取消启动，未解锁机械臂。")
        return False
    if answer != "START":
        print("[CANCEL] 未输入 START，已安全取消，未解锁机械臂。")
        return False
    return True


def main() -> int:
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
        sys.stderr.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    parser = build_arg_parser()
    args = parser.parse_args()

    if args.cycles < 0:
        parser.error("--cycles 必须 >= 0")
    if args.rest_every < 0:
        parser.error("--rest-every 必须 >= 0")
    if args.snap_every < 0:
        parser.error("--snap-every 必须 >= 0")
    if args.pause_sec < 0.0:
        parser.error("--pause-sec 必须 >= 0")
    if args.rest_sec < 0.0:
        parser.error("--rest-sec 必须 >= 0")

    args.url = args.url.rstrip("/")
    args.cast_vel = clamp(float(args.cast_vel), 0.25, 1.20)
    args.hook_vel = clamp(float(args.hook_vel), 0.25, 1.20)
    args.sway_deg = clamp(float(args.sway_deg), 0.0, 25.0)

    rod_cal, cal_loaded = load_rod_calibration(CAL_PATH)
    client = DashboardClient(args.url)

    # Startup preflight check
    try:
        s0 = client.get_state()
    except Exception as exc:
        print(f"[PREFLIGHT][ERR] {exc}", file=sys.stderr, flush=True)
        return 1

    connected = bool(s0.get("connected", False))
    if not valid_mode(s0, args.offline_ok):
        print(
            f"[PREFLIGHT][ERR] 仪表盘模式不符或未连接 (connected={connected}, port={s0.get('port')}, "
            f"error={s0.get('error')})。若需离线测试请添加 --offline-ok。",
            file=sys.stderr,
            flush=True,
        )
        return 1

    try:
        validate_feedback(s0)
    except RuntimeError as exc:
        print(f"[PREFLIGHT][ERR] {exc}", file=sys.stderr)
        return 1
    motors0 = s0["motors"]
    for idx, m in enumerate(motors0):
        fault = int(m.get("fault", 0))
        if fault != 0:
            print(
                f"[PREFLIGHT][ERR] 电机 ID {m.get('id', idx + 1)} ({m.get('name', '')}) "
                f"存在未清除故障 fault={fault}，禁止启动！",
                file=sys.stderr,
                flush=True,
            )
            return 1

    if connected and not args.release_line and not cal_loaded:
        print("[PREFLIGHT] 缺少持竿标定文件", file=sys.stderr)
        return 1
    if not args.yes:
        if not prompt_safety_confirmation(args, rod_cal, cal_loaded):
            return 0

    run_ts = _dt.datetime.now().strftime("%Y%m%d_%H%M%S")
    log_path = LOG_DIR / f"exhibition_{run_ts}.jsonl"
    runner = ExhibitionRunner(client, args, rod_cal, log_path)

    # Install drop-proof signal handlers right before taking control of the arm
    signal.signal(signal.SIGINT, runner.handle_stop_signal)
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, runner.handle_stop_signal)

    mode_tag = "OFFLINE-SIM" if not connected else str(s0.get("port", "LIVE"))
    print(
        f"[START] Panthera-HT 钓鱼展示启动 ({mode_tag}) | hold_rod={runner.hold_rod} | "
        f"cast={args.cast_vel:.2f} hook={args.hook_vel:.2f} sway=±{args.sway_deg:.1f}° | "
        f"log={log_path}",
        flush=True,
    )

    exit_code = 0
    started_control = False
    try:
        runner.check_start(client.get_state())
        started_control = True
        print("[INIT] 夹爪锁定鱼竿并平稳展开至持竿待命位 (0.26 rad/s)...", flush=True)
        runner.unfold_to_ready(is_initial=True)
        print(
            f"[INIT] 展开就绪! j1_base={runner.j1_base:+.3f} rad "
            f"({math.degrees(runner.j1_base):+.1f}°)",
            flush=True,
        )

        k = 0
        while True:
            runner._check_stop()
            if args.cycles > 0 and k >= args.cycles:
                break
            k += 1

            runner.run_cycle(k)

            is_final_cycle = args.cycles > 0 and k >= args.cycles
            if is_final_cycle or runner.stop_requested:
                break

            # Pause in ready pose between cycles
            runner._interruptible_sleep(args.pause_sec)

            # Periodic cool-down rest fold
            if args.rest_every > 0 and (k % args.rest_every == 0):
                print(
                    f"[冷却] 已完成 {k} 轮，平稳折回初始位进行 {args.rest_sec:.1f}s 冷却休息（保持夹持鱼竿）...",
                    flush=True,
                )
                runner.fold_for_rest()
                runner.rest_cooldown(args.rest_sec)
                runner._check_stop()
                print("[恢复] 冷却结束，重新展开至持竿待命位继续展示...", flush=True)
                runner.unfold_to_ready(is_initial=False)

    except StopRequested:
        print(
            f"[STOP] 展示已按停止信号优雅退出（已完成 {runner.completed_cycles} 轮）。",
            flush=True,
        )
        exit_code = 0
    except Exception as exc:
        print(f"[ERR] 运行中止: {exc}", file=sys.stderr, flush=True)
        exit_code = 1
    finally:
        if started_control:
            if not runner.safe_shutdown():
                exit_code = 1

    print(
        f"[SUMMARY] 总完成循环: {runner.completed_cycles} 轮 | 日志: {log_path}",
        flush=True,
    )
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
