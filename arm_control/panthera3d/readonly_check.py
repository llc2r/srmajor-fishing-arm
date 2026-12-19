"""Read-only local telemetry and camera health check. GET requests only."""
import datetime
import json
import time
import urllib.request
from pathlib import Path
from fishing_exhibition import DEFAULT_URL, validate_feedback, valid_mode, folded

ROOT = Path(__file__).resolve().parent
opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def read(url):
    with opener.open(url, timeout=2) as response:
        return json.load(response)


def main():
    cameras = json.loads((ROOT / "cameras.json").read_text(encoding="utf8"))["cameras"]
    cameras = [c for c in cameras if c["enabled"]]
    report = dict(checked_at=datetime.datetime.now().astimezone().isoformat(), cameras={},
                  samples=0, max_age_s=0, max_torque_nm=0, faults=[], errors=[])
    for phase in ("first", "last"):
        for c in cameras:
            try:
                data = read("http://{}:{}/health".format(c["ip"], c["port"]))
                assert data["ok"]
                report["cameras"].setdefault(c["id"], {})[phase] = data["seq"]
            except Exception as exc:
                report["errors"].append(f"{c['id']}: {exc!r}")
        if phase == "last":
            break
        stamps = [set() for _ in range(7)]
        for _ in range(60):
            try:
                state = read(DEFAULT_URL + "/api/state")
                if not valid_mode(state, False):
                    raise RuntimeError("Live telemetry unavailable")
                validate_feedback(state)
                report["samples"] += 1
                report.update(port=state["port"], armed=state["control"]["armed"],
                              folded=folded(state), gripper_rad=state["motors"][6]["pos_rad"],
                              poll_hz=state["poll_hz"])
                for i, m in enumerate(state["motors"]):
                    stamps[i].add(m["stamp"])
                    report["max_age_s"] = max(report["max_age_s"], round(time.time()-m["stamp"], 3))
                    if i < 6:
                        report["max_torque_nm"] = max(report["max_torque_nm"], abs(m["torque"]))
                    if m["fault"]:
                        report["faults"].append([m["id"], m["fault"]])
            except Exception as exc:
                report["errors"].append(repr(exc))
                break
            time.sleep(.05)
        report["distinct_motor_stamps"] = list(map(len, stamps))
    for name, data in report["cameras"].items():
        if data.get("last", 0) <= data.get("first", 0):
            report["errors"].append(name + " frame counter stalled")
    out = json.dumps(report, indent=2, ensure_ascii=False)
    print(out)
    (ROOT / "readonly_status.json").write_text(out, encoding="utf8")
    return int(bool(report["errors"] or report["faults"]))


if __name__ == "__main__":
    raise SystemExit(main())
