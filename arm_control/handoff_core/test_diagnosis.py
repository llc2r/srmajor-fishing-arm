"""Offline diagnostic tests for Panthera-HT unfold failure. No serial access."""
import json, math, unittest
from pathlib import Path
from unittest.mock import Mock
import numpy as np, pinocchio as pin
from arm import ROOT, SDK
from clearance import gap, screen
from lift import stage

TWO_PI = 6.28318530717

class DiagnosisTests(unittest.TestCase):
    def test_cpp_int16_quantization_nonzero(self):
        self.assertEqual(int(0.04 / TWO_PI * 10000.0), 63)
        self.assertEqual(int(0.04 / TWO_PI * 4000.0), 25)
        self.assertEqual(int(0.0057 / TWO_PI * 10000.0), 9)
        self.assertAlmostEqual(21 * TWO_PI / 4000.0, 0.03299, places=4)
        self.assertAlmostEqual(28 * TWO_PI / 4000.0, 0.04398, places=4)

    def test_static_gravity_vs_recorded_zero_torque(self):
        last = json.loads((ROOT / 'motor_check_20261218_205448.jsonl').read_text(encoding='utf8').splitlines()[-1])['motors']
        q = np.array([m['pos'] for m in last[:6]], dtype=float)
        model = pin.buildModelFromUrdf(str(next(SDK.rglob('*follower.urdf'))))
        g_tqe = pin.computeGeneralizedGravity(model, model.createData(), q)
        self.assertGreater(g_tqe[1], 2.0)
        self.assertGreater(g_tqe[2], 4.0)
        self.assertTrue(all(abs(m['torque']) < 0.15 for m in last))
        self.assertTrue(all(m['mode'] == 15 and m['fault'] == 0 for m in last))

    def test_folded_clearance_guard_and_opening(self):
        q0 = [-1.47718, -0.00126, 0.0, -0.00565, -0.04398, 0.03393, 0.01]
        q1 = q0.copy()
        q1[2] = 0.04
        self.assertAlmostEqual(gap(q0)[0], 0.0, places=3)
        self.assertGreater(gap(q1)[0], 7.0)
        with self.assertRaisesRegex(ValueError, '1 mm'):
            screen(q0, q1)

    def test_lift_single_shot_command_then_state_polling(self):
        a = Mock()
        a.vel = [0.0] * 7
        q0 = [0.0] * 7
        q1 = [0.0, 0.0, 0.04, 0.0, 0.0, 0.0, 0.0]
        a.read.side_effect = [q0] * 5 + [q1] * 4
        stage(a, q0, q1, 'UP', lambda *_: 'UP', log=Mock())
        a.r.Joint_Pos_Vel.assert_called_once_with(q1[:6], [0.04] * 6, iswait=False)
        self.assertEqual(a.read.call_count, 9)

if __name__ == '__main__':
    unittest.main()
