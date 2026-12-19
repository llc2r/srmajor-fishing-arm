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

GRIP_REF = 0.4354
SLIP_TOL = 0.12
TORQUE_LIM = 18.0
Q_READY_2_6 = [1.35, 1.45, 0.0, 0.0, 0.0]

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
            print(f"  saved {p} ({len(jpg)}B)")
        except Exception as e:
            print(f"  snap {cid} err: {e}")

def wait_idle(label, timeout_s=45.0):
    t0 = time.time()
    last_print = 0.0
    max_tqe = 0.0
    while time.time() - t0 < timeout_s:
        s = get_state()
        ctrl = s["control"]
        motors = s["motors"]
        faults = [m["id"] for m in motors if m["fault"] != 0]
        arm_tqe = max(abs(m["torque"]) for m in motors[:6])
        max_tqe = max(max_tqe, arm_tqe)
        grip = motors[6]
        slip = abs(grip["pos_rad"] - GRIP_REF)
        if faults:
            post_cmd({"action": "hold_stop"})
            raise RuntimeError(f"{label}: motor fault {faults}!")
        if arm_tqe > TORQUE_LIM:
            post_cmd({"action": "hold_stop"})
            raise RuntimeError(f"{label}: torque limit exceeded ({arm_tqe:.2f} Nm)!")
        if slip > SLIP_TOL:
            post_cmd({"action": "hold_stop"})
            raise RuntimeError(f"{label}: GRIP SLIP detected! grip={grip['pos_rad']:+.4f} vs ref={GRIP_REF:+.4f} (delta={slip:.4f})")
        now = time.time()
        if now - last_print >= 1.0 or not ctrl["busy"]:
            last_print = now
            qdeg = [round(m["pos_deg"], 1) for m in motors[:6]]
            print(f"  [{label}] t={now-t0:4.1f}s busy={ctrl['busy']} status={ctrl['status']} q={qdeg} maxTqe={arm_tqe:.2f}Nm grip={grip['pos_rad']:+.4f}rad({grip['torque']:+.2f}Nm)")
        if not ctrl["busy"] and now - t0 >= 0.6:
            return s, max_tqe
        time.sleep(0.08)
    post_cmd({"action": "hold_stop"})
    raise RuntimeError(f"{label}: timeout ({timeout_s}s)")

s0 = get_state()
assert s0["connected"], "Not connected"
j1_base = s0["motors"][0]["pos_rad"]
print(f"PRE-UNFOLD: j1={j1_base:+.4f} ({math.degrees(j1_base):+.1f} deg), grip={s0['motors'][6]['pos_rad']:+.4f} rad ({s0['motors'][6]['torque']:+.2f} Nm)")
assert abs(s0["motors"][6]["pos_rad"] - GRIP_REF) <= 0.05, "Grip shifted before unfold!"

# Ensure armed + keep grip clamped
post_cmd({"action": "arm", "enabled": True})
post_cmd({"action": "gripper", "pos": 0.0, "vel": 0.15, "max_tqu": 0.75})
post_cmd({"action": "set_vel", "vel": 0.22})
st, res = post_cmd({"action": "unfold"})
print("UNFOLD CMD:", st, res.get("ok"), res.get("error"))
assert res.get("ok"), res

s1, t1 = wait_idle("unfold", timeout_s=45.0)
print(f"UNFOLD DONE (peak arm torque {t1:.2f} Nm). Moving to Q_READY...")

# Move to Q_READY keeping j1_base
q_ready = [j1_base] + Q_READY_2_6
post_cmd({"action": "set_vel", "vel": 0.25})
st, res = post_cmd({"action": "goto", "q_rad": q_ready})
print("Q_READY CMD:", st, res.get("ok"), res.get("error"), res.get("metrics"))
assert res.get("ok"), res

s2, t2 = wait_idle("Q_READY", timeout_s=30.0)
print(f"Q_READY DONE (peak arm torque {t2:.2f} Nm).")
print("  FINAL:", [round(m["pos_rad"], 4) for m in s2["motors"]], "grip_tqe=", s2["motors"][6]["torque"])
snap_cams("ready")
