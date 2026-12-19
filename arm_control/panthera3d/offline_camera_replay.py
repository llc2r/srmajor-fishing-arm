"""Replay two archived JPEGs during a single simulated cycle on isolated loopback."""
import json
import sys
import tempfile
import threading
from pathlib import Path
from unittest.mock import patch
import live_dashboard as d
import fishing_exhibition as f


def main():
    root = d.DEFAULT_DATA_ROOT
    photos = root / "snapshots" / "20261219_115938"
    frames = {key: (photos / (key + ".jpg")).read_bytes() for key in ("cam1", "cam2")}
    scene = d.load_session_scene(d.resolve_session_dir(root, None))
    engine = d.PinocchioEngine()
    worker = d.RobotTelemetryWorker(engine, True, scene["replay_frames"])
    with tempfile.TemporaryDirectory() as tmp, d.DashboardServer(
        ("127.0.0.1", 0), d.DashboardHandler, worker=worker, scene=scene,
        cameras=[dict(id=k) for k in frames], data_root=Path(tmp), live_mode=False,
        max_torque=engine.max_torque
    ) as server:
        worker.start()
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        try:
            url = f"http://127.0.0.1:{server.server_port}"
            args = ["demo", "--url", url, "--offline-ok", "--yes", "--cycles", "1", "--snap-every", "1"]
            with patch.object(sys, "argv", args), patch.object(f, "LOG_DIR", Path(tmp)), patch.object(
                d, "fetch_camera_jpeg", lambda cam, timeout: (frames[cam["id"]], None)
            ):
                if f.main() != 0:
                    raise RuntimeError("Simulation failed")
            row = json.loads(next(Path(tmp).glob("*.jsonl")).read_text(encoding="utf8"))
            assert row["offline_mode"] and row["fault_free"]
            folder = Path(row["snapshot_dir"])
            for key, raw in frames.items():
                assert (folder / (key + ".jpg")).read_bytes() == raw
            state = worker.get_state()
            assert f.folded(state) and not state["control"]["armed"]
            print("PASS: 1 simulated cycle, 2 archived frames verified, folded and locked")
        finally:
            server.shutdown()
            thread.join()
            worker.stop()


if __name__ == "__main__":
    main()
