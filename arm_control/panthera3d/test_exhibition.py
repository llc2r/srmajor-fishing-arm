"""Deterministic offline integration checks. No serial, HTTP or camera access."""
import json
import sys
import tempfile
import unittest
from unittest.mock import patch, Mock
from pathlib import Path
import live_dashboard as dash
import fishing_exhibition as app


class Clock:
    now = 1000.
    due = 1000.

    def monotonic(self):
        return self.now

    time = perf_counter = monotonic

    def sleep(self, delay):
        end = self.now + delay
        while self.due <= end:
            self.now = self.due
            _, step = next(self.frames)
            self.due += step
        self.now = end


class ExhibitionTests(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        for module in (app, dash):
            p = patch.object(module, 'time', self.clock)
            p.start()
            self.addCleanup(p.stop)
        root = dash.DEFAULT_DATA_ROOT
        if not hasattr(type(self), "scene"):
            type(self).scene = dash.load_session_scene(dash.resolve_session_dir(root, None))
        scene = self.scene
        self.worker = dash.RobotTelemetryWorker(dash.PinocchioEngine(), True, scene['replay_frames'])
        self.worker._wake_event.set = self.worker._drain_hw_ops_offline
        self.clock.frames = self.worker.offline_ticks()
        self.clock.sleep(0)
        self.actions = []
        self.client = app.DashboardClient('offline')
        self.client.request = self.dispatch
        args = app.build_arg_parser().parse_args(['--offline-ok'])
        self.runner = app.ExhibitionRunner(self.client, args, app.load_rod_calibration()[0], root/'unused')

    def dispatch(self, method, path, body=None, **kwargs):
        if path == '/api/state':
            return self.worker.get_state()
        self.assertEqual(path, '/api/cmd')
        self.actions.append(body.copy())
        return self.worker.handle_cmd(body)[1]

    def test_cycles(self):
        with tempfile.TemporaryDirectory() as tmp, patch.object(app, 'LOG_DIR', Path(tmp)), \
                patch.object(app, 'DashboardClient', return_value=self.client), \
                patch.object(sys, 'argv', ['demo','--offline-ok','--yes','--cycles','12','--snap-every','0']), \
                patch.object(app.signal, 'signal'):
            self.assertEqual(app.main(), 0)
            log = next(Path(tmp).glob('*.jsonl'))
            rows = [json.loads(line) for line in log.read_text(encoding='utf8').splitlines()]
            self.assertEqual([r['cycle'] for r in rows], list(range(1,13)))
            self.assertTrue(all(r['fault_free'] and r['offline_mode'] for r in rows))
            for action in ['fold','unfold']:
                self.assertEqual(sum(a['action']==action for a in self.actions), 3)
            self.assertFalse(any(a['action']=='gripper' and a['pos']>0 for a in self.actions))
            state = self.worker.get_state()
            self.assertTrue(app.folded(state))
            self.assertFalse(state['control']['armed'])
            self.assertEqual(state['control']['vel_cap'], .15)
            print('SIM seconds', round(self.clock.now-1000,2), 'peak rad/s', max(r['cycle_peak_j_vel_rad_s'] for r in rows))

    def test_stale(self):
        state = self.worker.get_state()
        state['motors'][2]['stamp'] -= 1
        with self.assertRaises(RuntimeError):
            self.runner.check_start(state)

    def test_open_gripper(self):
        state = self.worker.get_state()
        state.update(connected=True, live_mode=True, port="COM3")
        state['motors'][6]['pos_rad'] = 1.1982
        self.runner.offline_ok = False
        with self.assertRaisesRegex(RuntimeError, "持竿"):
            self.runner.check_start(state)
        self.assertFalse(self.actions)

    def test_snapshot_fault(self):
        gate = app.threading.Event()
        self.client.snapshot = lambda: (gate.wait(2), {})[1]
        self.worker.get_state()['motors'][3]['fault'] = 1
        try:
            with self.assertRaisesRegex(RuntimeError, 'fault=1'):
                self.runner.supervised_snapshot()
        finally:
            gate.set()

    def test_mode(self):
        live = dict(live_mode=True, connected=True)
        self.assertFalse(app.valid_mode(live, True))
        self.assertFalse(app.valid_mode(self.worker.get_state(), False))
        self.assertTrue(app.valid_mode(live, False))
        self.assertFalse(app.valid_mode(dict(live_mode=True, connected=False), True))

    def test_fault_during_pause(self):
        self.worker.get_state()['motors'][1]['fault'] = 1
        with self.assertRaises(RuntimeError):
            self.runner._interruptible_sleep(1)

    def test_overload(self):
        self.worker.get_state()['motors'][0]['torque'] = -18.1
        with self.assertRaises(RuntimeError):
            self.runner.rest_cooldown(1)

    def test_slip(self):
        state = self.worker.get_state()
        state['motors'][6]['pos_rad'] = .5
        for _ in range(6):
            self.runner._check_safety(state, 'test')
        self.assertEqual(self.runner._slip_streak, 1)
        for _ in range(3):
            state['motors'][6]['stamp'] -= .01
            self.runner._check_safety(state, 'test')
        state['motors'][6]['stamp'] -= .01
        with self.assertRaises(RuntimeError):
            self.runner._check_safety(state, 'test')

    def test_missing_feedback(self):
        state = self.worker.get_state()
        del state['motors'][0]['fault']
        with self.assertRaises(RuntimeError):
            self.runner._check_safety(state, 'test')

    def test_wrong_server(self):
        status, _ = self.worker.handle_cmd(dict(action='arm', enabled=True, expect_offline=False))
        self.assertEqual(status, 409)
        self.assertFalse(self.worker.get_state()['control']['armed'])

    def test_interrupt(self):
        self.runner.unfold_to_ready(True)
        self.runner.handle_stop_signal(app.signal.SIGINT, None)
        with self.assertRaises(app.StopRequested):
            self.runner._interruptible_sleep(1)
        self.assertTrue(self.runner.safe_shutdown())
        self.assertTrue(app.folded(self.worker.get_state()))

    def test_timeout(self):
        self.clock.due = float('inf')
        def refresh():
            state["ts"] = self.clock.now
            for m in state["motors"]:
                m["stamp"] = self.clock.now
            return state
        state = self.worker.get_state()
        state['control']['busy'] = True
        self.runner.client = Mock()
        self.runner.client.get_state.side_effect = refresh
        self.assertFalse(self.runner.safe_shutdown())
        self.runner.client.arm.assert_called_with(False)


if __name__ == '__main__':
    unittest.main(verbosity=2)

