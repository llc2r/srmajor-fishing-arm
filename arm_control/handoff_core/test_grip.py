from unittest.mock import Mock,patch
import unittest
from grip import cycle,OPEN,CLOSE,SPEED,TORQUE,confirmed_input
from arm import Arm
from types import SimpleNamespace

class Feedback(unittest.TestCase):
    def setUp(self):
        self.arm=Arm.__new__(Arm)
        self.arm.r=Mock()
        self.arm.last=[1]*7
        self.states=[SimpleNamespace(ID=i+1,time=2,velocity=0,position=.01,fault=0) for i in range(7)]
        self.arm.r.get_current_state.return_value=self.states[:6]
        self.states[6].time=1
        self.arm.r.get_current_state_gripper.return_value=self.states[6]
    def test_delayed(self):
        self.arm.r.get_current_state_gripper.side_effect=[self.states[6],SimpleNamespace(ID=7,time=2,velocity=0,position=.01,fault=0)]
        self.arm.read()
        self.assertEqual(self.arm.r.send_get_motor_state_cmd.call_count,2)
    def test_stalled(self):
        with self.assertRaisesRegex(RuntimeError,'7'):self.arm.step(6,1)
        self.arm.r.gripper_control.assert_not_called()
    def test_fault(self):
        self.states[3].fault=1
        with self.assertRaisesRegex(RuntimeError,'故障'):self.arm.read()
        self.arm.r.send_get_motor_state_cmd.assert_called_once()
    def test_wait(self):
        refresh=Mock()
        with patch('sys.stdin.isatty',return_value=True),patch('msvcrt.kbhit',side_effect=[False,False]+[True]*5),patch('msvcrt.getwch',side_effect=list('OPEN\r')):
            self.assertEqual(confirmed_input('test ',refresh),'OPEN')
        self.assertEqual(refresh.call_count,3)

class TestGrab(unittest.TestCase):
    def fake(self,positions):
        a=Mock()
        a.vel=[0]*7
        a.read.side_effect=[[0]*6+[v] for v in positions]
        return a
    def test_cycle(self):
        a=self.fake([.01]*5+[OPEN]*6+[CLOSE]*5+[OPEN])
        cycle(a,Mock(side_effect=['OPEN','GRIP','RELEASE']))
        self.assertEqual([c.args for c in a.r.gripper_control.call_args_list],[(x,SPEED,TORQUE) for x in (OPEN,CLOSE,OPEN)])
        a.r.Joint_Pos_Vel.assert_not_called()
    def test_cancel(self):
        a=self.fake([.01])
        cycle(a,lambda _:'')
        a.r.gripper_control.assert_not_called()
    def test_stuck(self):
        a=self.fake([.01]*6)
        with patch('grip.time.monotonic',side_effect=[0,2]),self.assertRaises(RuntimeError):
            cycle(a,lambda _:'OPEN')
        self.assertEqual(a.r.gripper_control.call_count,1)
    def test_no_close(self):
        a=self.fake([.01]*5+[OPEN])
        cycle(a,Mock(side_effect=['OPEN','']))
        self.assertEqual(a.r.gripper_control.call_count,1)
    @patch('grip.ROOT')
    @patch('grip.time.sleep')
    def test_moving(self,sleep,root):
        a=self.fake([.01]*40)
        a.vel[2]=-.08
        with self.assertRaisesRegex(RuntimeError,'静止检查'):
            cycle(a,lambda _:'OPEN')
        a.r.gripper_control.assert_not_called()
        root.__truediv__.assert_called_once_with('grip_diagnostic.log')
    @patch('grip.ROOT')
    @patch('grip.time.sleep')
    def test_spike_requires_confirmation(self,sleep,root):
        a=self.fake([])
        samples=iter([0,.04,0,0,0,0])
        def read():
            a.vel[6]=next(samples)
            return [0]*7
        a.read.side_effect=read
        with self.assertRaisesRegex(RuntimeError,'已取消'):
            cycle(a,Mock(side_effect=['OPEN','']))
        a.r.gripper_control.assert_not_called()
if __name__=='__main__':unittest.main()
