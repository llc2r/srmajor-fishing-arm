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

GRIP_REF = 0.3852
SLIP_TOL = 0.12
TORQUE_LIM = 18.0

Q_READY_2_6 = [1.35, 1.45, 0.0, 0.0, 0.0]
Q_BACK_2_6 = [0.90, 1.90, 0.65, 0.0, 0.0]
Q_CAST_2_6 = [1.62, 1.72, -0.45, 0.0, 0.0]
Q_BOBBER_UP_2_6 = [1.62, 1.72, -0.32, 0.0, 0.0]
Q_HOOK_2_6 = [1.38, 1.95, 0.35, 0.0, 0.0]
Q_TUG_DOWN_2_6 = [1.54, 1.80, -0.20, 0.0, 0.0]
Q_TUG_UP_2_6 = [1.40, 1.94, 0.30, 0.0, 0.0]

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
            p = os.path.join(OUT, f"{prefix}_{cid}.jpg")
            with open(p, "wb") as f:
                f.write(jpg)
        except Exception as e:
            print(f"  snap {prefix}_{cid} err: {e}")
    print(f"  [SNAP] {prefix} captured (cam1/cam2/cam3)")

def wait_idle(label, timeout_s=30.0):
    t0 = time.time()
    max_tqe = 0.0
    max_vel = 0.0
    min_grip = 9.0
    max_grip = -9.0
    while time.time() - t0 < timeout_s:
        s = get_state()
        ctrl = s["control"]
        motors = s["motors"]
        faults = [m["id"] for m in motors if m["fault"] != 0]
        arm_tqe = max(abs(m["torque"]) for m in motors[:6])
        arm_vel = max(abs(m["vel"]) for m in motors[:6])
        grip = motors[6]
        slip = abs(grip["pos_rad"] - GRIP_REF)
        max_tqe = max(max_tqe, arm_tqe)
        max_vel = max(max_vel, arm_vel)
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
            raise RuntimeError(f"{label}: GRIP SLIP! pos={grip['pos_rad']:+.4f} vs ref={GRIP_REF:+.4f}")
        if not ctrl["busy"] and time.time() - t0 >= 0.25:
            dt = time.time() - t0
            print(
                f"  [{label:<14}] DONE in {dt:4.2f}s | peakVel={max_vel:.2f} rad/s | "
                f"peakTqe={max_tqe:.2f} Nm | grip={grip['pos_rad']:+.4f} rad "
                f"[{min_grip:+.4f}..{max_grip:+.4f}] tqe={grip['torque']:+.2f} Nm"
            )
            return s, max_vel, max_tqe
        time.sleep(0.05)
    post_cmd({"action": "hold_stop"})
    raise RuntimeError(f"{label}: timeout ({timeout_s}s)")

def goto(label, q_rad, vel, timeout_s=30.0):
    post_cmd({"action": "set_vel", "vel": vel})
    st, res = post_cmd({"action": "goto", "q_rad": q_rad})
    if not res.get("ok"):
        raise RuntimeError(f"{label} rejected ({st}): {res}")
    return wait_idle(label, timeout_s=timeout_s)

s0 = get_state()
assert s0["connected"] and s0["control"]["armed"]
j1 = s0["motors"][0]["pos_rad"]
print(f"START FULL CAST CYCLE (gentle speed 0.55 rad/s, j1={j1:+.4f} rad, grip={s0['motors'][6]['pos_rad']:+.4f} rad)")

try:
    # 1. Backswing (蓄力后拉)
    goto("backswing", [j1] + Q_BACK_2_6, vel=0.30)
    snap_cams("cast_back")
    time.sleep(0.4)

    # 2. Forward cast (甩竿抛钩)
    goto("forward_cast", [j1] + Q_CAST_2_6, vel=0.55)
    snap_cams("cast_fwd")

    # 3. Bobber watch (观漂微动)
    time.sleep(0.6)
    goto("bobber_up", [j1] + Q_BOBBER_UP_2_6, vel=0.25)
    goto("bobber_down", [j1] + Q_CAST_2_6, vel=0.25)
    time.sleep(0.6)

    # 4. Hook-set (中鱼扬竿)
    goto("hook_set", [j1] + Q_HOOK_2_6, vel=0.55)
    snap_cams("cast_hook")

    # 5. Tug / reel-in (遛鱼轻挑)
    goto("tug_down", [j1] + Q_TUG_DOWN_2_6, vel=0.45)
    goto("tug_up", [j1] + Q_TUG_UP_2_6, vel=0.50)

    # 6. Return ready (平稳回待命位)
    goto("ready_end", [j1] + Q_READY_2_6, vel=0.30)
    print("FULL CAST CYCLE COMPLETE! Safely folding back while keeping rod clamped...")

finally:
    # Always fold back smoothly while keeping rod gripped!
    try:
        post_cmd({"action": "set_vel", "vel": 0.22})
        post_cmd({"action": "fold"})
        t0 = time.time()
        while time.time() - t0 < 50.0:
            s = get_state()
            ctrl = s["control"]
            j3 = s["motors"][2]["pos_rad"]
            if not ctrl["busy"] and j3 < 0.35:
                print(f"  [safe_fold    ] DONE in {time.time()-t0:4.2f}s | j3={j3:+.4f} rad | grip={s['motors'][6]['pos_rad']:+.4f} rad ({s['motors'][6]['torque']:+.2f} Nm) | status={ctrl['status']}")
                break
            time.sleep(0.1)
        post_cmd({"action": "arm", "enabled": False})
        print("  [lock         ] Dashboard locked back to read-only (rod stays clamped).")
    except Exception as e:
        print(f"  [safe_fold ERR] {e}")
    snap_cams("cast_folded")
