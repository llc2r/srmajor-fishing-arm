"""Loopback smoke test with a real worker thread, no attached devices."""
import threading
import live_dashboard as d
import fishing_exhibition as f


def main():
    root, _ = d.load_camera_config(d.DEFAULT_CONFIG_PATH)
    assert root == d.DEFAULT_DATA_ROOT
    scene = d.load_session_scene(d.resolve_session_dir(root, None))
    engine = d.PinocchioEngine()
    worker = d.RobotTelemetryWorker(engine, True, scene["replay_frames"])
    with d.DashboardServer(("127.0.0.1", 0), d.DashboardHandler, worker=worker,
                           scene=scene, cameras=[], data_root=root, live_mode=False,
                           max_torque=engine.max_torque) as server:
        worker.start()
        thread = threading.Thread(target=server.serve_forever)
        thread.start()
        try:
            client = f.DashboardClient(f"http://127.0.0.1:{server.server_port}")
            state = client.get_state()
            assert f.valid_mode(state, True)
            f.validate_feedback(state)
            client.expect_offline = True
            client.arm(True)
            client.gripper(0)
            client.arm(False)
            assert client.get_state()["control"]["armed"] is False
            print("HTTP offline OK")
        finally:
            server.shutdown()
            thread.join()
            worker.stop()


if __name__ == "__main__":
    main()
