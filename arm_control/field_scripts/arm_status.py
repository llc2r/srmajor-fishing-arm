import json
import sys
import time
import urllib.request

sys.stdout.reconfigure(encoding="utf-8")
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

def fetch_state():
    return json.loads(opener.open("http://127.0.0.1:8765/api/state", timeout=3.0).read().decode("utf-8"))

s1 = fetch_state()
time.sleep(0.5)
s2 = fetch_state()
print(f"connected: {s2.get('connected')} | port: {s2.get('port')} | error: {s2.get('error')}")
print(f"ts: {s2.get('ts')} | age_s: {time.time() - float(s2.get('ts') or 0):.3f}")
print(f"control: {json.dumps(s2.get('control'), ensure_ascii=False)}")
for m1, m2 in zip(s1.get("motors", []), s2.get("motors", [])):
    print(
        f"  ID{m2['id']} {m2['name']:<7} pos={m2['pos_rad']:+.4f} ({m2['pos_deg']:+6.2f} deg) "
        f"vel={m2['vel']:+.4f} tqe={m2['torque']:+.3f} mode={m2['mode']} fault={m2['fault']} "
        f"dStamp={m2['stamp'] - m1['stamp']:+.3f}"
    )
