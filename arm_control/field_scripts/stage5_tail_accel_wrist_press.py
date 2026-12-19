import json
import math
import os
import sys
import time
import urllib.request

sys.stdout.reconfigure(encoding="utf-8")
OP = urllib.request.build_opener(urllib.request.ProxyHandler({}))
BASE = "http://127.0.0.1:8765"
OUT = os.path.dirname(os.path.abspath(__file__))

SLIP_TOL = 0.12
TORQUE_LIM = 18.0

Q_READY_2_6      = [1.35, 1.45,  0.00, 0.0, 0.0]
Q_BACK_2_6       = [0.90, 1.90,  0.68, 0.0, 0.0]
Q_CAST_MID_2_6   = [1.28, 1.81,  0.18, 0.0, 0.0]
Q_CAST_PRESS_2_6 = [1.62, 1.72, -0.78, 0.0, 0.0]
Q_BOBBER_UP_2_6  = [1.62, 1.72, -0.50, 0.0, 0.0]
Q_HOOK_UP_2_6    = [1.38, 1.95,  0.42, 0.0, 0.0]
Q_HOOK_PRESS_2_6 = [1.38, 1.95,  0.05, 0.0, 0.0]
Q_TUG_DOWN_2_6   = [1.54, 1.80, -0.35, 0.0, 0.0]
Q_TUG_UP_2_6     = [1.40, 1.94,  0.30, 0.0, 0.0]
Q_TUG_PRESS_2_6  = [1.40, 1.94, -0.05, 0.0, 0.0]

def get_state():
    return json.loads(OP.open(BASE + "/api/state", timeout=3.0).read().decode("utf-8"))

def post_cmd(payload):
    data = json.dumps(payload).encode("utf-8")
    req = urllib.request.Request(
        BASE + "/api/cmd", data=data, headers={"Content-Type": "application/json"}, method="POST"
    )
    with OP.open(req, timeout=8.0) as r:
        return r.status, json.loads(r.read().decode("utf-8"))

def snap_cams(prefix):
    for cid, url in [
        ("cam1", os.environ.get("CAM1_URL", "http://<CAM1_IP>:8080")),
        ("cam2", os.environ.get("CAM2_URL", "http://<CAM2_IP>:8080")),
        ("cam3", os.environ.get("CAM3_URL", "http://<CAM3_IP>:8080")),
    ]:
        try:
            jpg = OP.open(url + "/frame.jpg", timeout=3.0).read()
            with open(os.path.join(OUT, f"{prefix}_{cid}.jpg"), "wb") as f:
                f.write(jpg)
        except Exception as e:
            print(f"  snap {prefix}_{cid} err: {e}")
    print(f"  [SNAP] {prefix} captured (cam1/cam2/cam3)")

def wait_idle(label, grip_ref, timeout_s=45.0):
    t0 = time.time()
    max_tqe = 0.0
    max_vel = 0.0
    max_j4_vel = 0.0
    min_grip = 9.0
    max_grip = -9.0
    while time.time() - t0 < timeout_s:
        s = get_state()
        ctrl = s["control"]
        motors = s["motors"]
        faults = [m["id"] for m in motors if m["fault"] != 0]
        arm_tqe = max(abs(m["torque"]) for m in motors[:6])
        arm_vel = max(abs(m["vel"]) for m in motors[:6])
        j4_vel = abs(motors[3]["vel"])
        grip = motors[6]
        slip = abs(grip["pos_rad"] - grip_ref)
        max_tqe = max(max_tqe, arm_tqe)
        max_vel = max(max_vel, arm_vel)
        max_j4_vel = max(max_j4_vel, j4_vel)
        min_grip = min(min_grip, grip["pos_rad"])
        max_grip = max(max_grip, grip["pos_rad"])
        if faults:
            post_cmd({"action": "hold_stop"})
            raise RuntimeError(f"{label}: motor fault {faults}!")
        if arm_tqe > TORQUE_LIM:
            post_cmd({"action": "hold_stop"})
            raise RuntimeError(f"{label}: torque limit exceeded ({arm_tqe:.2f} Nm)!")
        if slip > SLIP_TOL:
            post_cmd({"action": "hold_stop"})
            raise RuntimeError(f"{label}: GRIP SLIP! pos={grip['pos_rad']:+.4f} vs ref={grip_ref:+.4f}")
        if not ctrl["busy"] and time.time() - t0 >= 0.25:
            dt = time.time() - t0
            j4_deg = motors[3]["pos_deg"]
            print(
                f"  [{label:<14}] DONE in {dt:4.2f}s | peakVel={max_vel:.2f} (J4={max_j4_vel:.2f}) rad/s | "
                f"peakTqe={max_tqe:.2f} Nm | J4end={j4_deg:+6.1f} deg | grip={grip['pos_rad']:+.4f} rad tqe={grip['torque']:+.2f} Nm"
            )
            return s, max_vel, max_tqe
        time.sleep(0.03)
    post_cmd({"action": "hold_stop"})
    raise RuntimeError(f"{label}: timeout ({timeout_s}s)")

def goto(label, q_rad, vel, grip_ref, timeout_s=35.0):
    post_cmd({"action": "set_vel", "vel": vel})
    st, res = post_cmd({"action": "goto", "q_rad": q_rad})
    if not res.get("ok"):
        raise RuntimeError(f"{label} rejected ({st}): {res}")
    return wait_idle(label, grip_ref, timeout_s=timeout_s)

s0 = get_state()
assert s0["connected"], "Arm not connected"
assert all(m["fault"] == 0 for m in s0["motors"]), "Motor fault present"
j1 = s0["motors"][0]["pos_rad"]
grip_ref = s0["motors"][6]["pos_rad"]
print(f"START ROUND 3: faster lift + tail acceleration + wrist press (j1={j1:+.4f}, grip_ref={grip_ref:+.4f})")

try:
    post_cmd({"action": "arm", "enabled": True})
    post_cmd({"action": "gripper", "pos": 0.0, "vel": 0.15, "max_tqu": 0.75})
    post_cmd({"action": "set_vel", "vel": 0.35})
    st, res = post_cmd({"action": "unfold"})
    assert res.get("ok"), f"unfold failed: {res}"
    wait_idle("unfold_fast", grip_ref, timeout_s=45.0)

    goto("ready_start", [j1] + Q_READY_2_6, vel=0.40, grip_ref=grip_ref)
    # Faster lift up to backswing (0.30 -> 0.50 rad/s)
    goto("back_lift", [j1] + Q_BACK_2_6, vel=0.50, grip_ref=grip_ref)
    snap_cams("r3_back")
    time.sleep(0.35)

    # 2-stage forward cast: steady launch -> fast tail whip + wrist press (-0.78 rad = -44.7 deg)
    goto("cast_drive", [j1] + Q_CAST_MID_2_6, vel=0.60, grip_ref=grip_ref)
    goto("cast_whip",  [j1] + Q_CAST_PRESS_2_6, vel=1.02, grip_ref=grip_ref)
    snap_cams("r3_cast_press")

    # Bobber watch
    time.sleep(0.60)
    goto("bobber_up",   [j1] + Q_BOBBER_UP_2_6,  vel=0.35, grip_ref=grip_ref)
    goto("bobber_down", [j1] + Q_CAST_PRESS_2_6, vel=0.35, grip_ref=grip_ref)
    time.sleep(0.60)

    # Fast lift hook-set (0.95 rad/s) + crisp end wrist press (+0.42 -> +0.05 rad)
    goto("hook_lift",  [j1] + Q_HOOK_UP_2_6,    vel=0.95, grip_ref=grip_ref)
    snap_cams("r3_hook_up")
    goto("hook_press", [j1] + Q_HOOK_PRESS_2_6, vel=0.95, grip_ref=grip_ref)
    snap_cams("r3_hook_press")

    # Tug sequence with tail wrist press
    goto("tug_down",  [j1] + Q_TUG_DOWN_2_6,  vel=0.65, grip_ref=grip_ref)
    goto("tug_up",    [j1] + Q_TUG_UP_2_6,    vel=0.78, grip_ref=grip_ref)
    goto("tug_press", [j1] + Q_TUG_PRESS_2_6, vel=0.85, grip_ref=grip_ref)

    # Return ready
    goto("ready_end", [j1] + Q_READY_2_6, vel=0.38, grip_ref=grip_ref)
    print("ROUND 3 COMPLETE! Folding back smoothly while keeping rod gripped...")

finally:
    try:
        post_cmd({"action": "set_vel", "vel": 0.26})
        post_cmd({"action": "fold"})
        t0 = time.time()
        while time.time() - t0 < 50.0:
            s = get_state()
            ctrl = s["control"]
            j3 = s["motors"][2]["pos_rad"]
            if not ctrl["busy"] and j3 < 0.35:
                print(
                    f"  [safe_fold    ] DONE in {time.time()-t0:4.2f}s | j3={j3:+.4f} rad | "
                    f"grip={s['motors'][6]['pos_rad']:+.4f} rad ({s['motors'][6]['torque']:+.2f} Nm) | "
                    f"status={ctrl['status']}"
                )
                break
            time.sleep(0.1)
        post_cmd({"action": "arm", "enabled": False})
        print("  [lock         ] Locked back to read-only (rod stays clamped).")
    except Exception as e:
        print(f"  [safe_fold ERR] {e}")
    snap_cams("r3_folded")
