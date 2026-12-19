import json
import os
import sys
import time
import urllib.request

sys.stdout.reconfigure(encoding="utf-8")
OP = urllib.request.build_opener(urllib.request.ProxyHandler({}))
BASE = "http://127.0.0.1:8765"
OUT = os.path.dirname(os.path.abspath(__file__))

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

s0 = get_state()
assert s0["connected"], f"Not connected: {s0.get('error')}"
assert all(m["fault"] == 0 for m in s0["motors"]), f"Motor fault detected: {s0['motors']}"
print(f"BEFORE GRIP: J1..J6={[round(m['pos_rad'],3) for m in s0['motors'][:6]]} | Gripper={s0['motors'][6]['pos_rad']:+.4f} rad tqe={s0['motors'][6]['torque']:+.3f} Nm")

st, res = post_cmd({"action": "arm", "enabled": True})
print("ARM:", st, res.get("ok"), res.get("error"))
assert res.get("ok"), res

st, res = post_cmd({"action": "gripper", "pos": 0.0, "vel": 0.15, "max_tqu": 0.75})
print("GRIPPER CMD:", st, res)
assert res.get("ok"), res

print("=== MONITORING GRIPPER CLOSE ===")
t0 = time.time()
stable_ticks = 0
last_pos = s0["motors"][6]["pos_rad"]
while time.time() - t0 < 12.0:
    time.sleep(0.5)
    s = get_state()
    m6 = s["motors"][6]
    faults = [m["id"] for m in s["motors"] if m["fault"] != 0]
    dp = m6["pos_rad"] - last_pos
    last_pos = m6["pos_rad"]
    print(f"  t={time.time()-t0:4.1f}s | pos={m6['pos_rad']:+.4f} rad ({m6['pos_deg']:+6.2f} deg) | vel={m6['vel']:+.4f} | tqe={m6['torque']:+.3f} Nm | mode={m6['mode']} | faults={faults}")
    if faults:
        print("FAULT! Locking read-only.")
        post_cmd({"action": "arm", "enabled": False})
        raise SystemExit(1)
    if time.time() - t0 >= 2.0 and abs(dp) < 0.004 and abs(m6["vel"]) < 0.03:
        stable_ticks += 1
        if stable_ticks >= 3:
            print("GRIPPER SETTLED.")
            break
    else:
        stable_ticks = 0

sf = get_state()
print(f"AFTER GRIP: J1..J6={[round(m['pos_rad'],3) for m in sf['motors'][:6]]} | Gripper={sf['motors'][6]['pos_rad']:+.4f} rad tqe={sf['motors'][6]['torque']:+.3f} Nm")
snap_cams("grip")
