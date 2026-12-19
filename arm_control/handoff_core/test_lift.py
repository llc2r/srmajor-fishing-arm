import unittest
from unittest.mock import Mock,patch
from lift import stage as run_stage,plan
def stage(*args):
    return run_stage(*args,log=Mock())
class Tests(unittest.TestCase):
    def setUp(self):
        self.a=Mock()
        self.a.vel=[0]*7
        self.q=[0.]*7
        self.u=self.q.copy()
        self.u[2]=.04
    def test_return(self):
        self.a.read.side_effect=[self.q]*5+[self.u]*9+[self.q]*4
        x=stage(self.a,self.q,self.u,'UP',lambda *_:'UP')
        self.assertEqual(stage(self.a,x,self.q,'BACK',lambda *_:'BACK'),self.q)
        self.assertEqual(self.a.r.Joint_Pos_Vel.call_count,2)
        self.a.r.gripper_control.assert_not_called()
    def test_cancel(self):
        self.a.read.return_value=self.q
        with self.assertRaises(RuntimeError):stage(self.a,self.q,self.u,'UP',lambda *_:'BACK')
        self.a.r.Joint_Pos_Vel.assert_not_called()
    def test_drift(self):
        self.a.read.return_value=self.u
        with self.assertRaises(RuntimeError):stage(self.a,self.q,self.u,'UP',lambda *_:'UP')
        self.a.r.Joint_Pos_Vel.assert_not_called()
    def test_down(self):
        with self.assertRaises(ValueError):plan(self.q,lambda q:[0,0,-q[2]])
    def test_timeout(self):
        self.a.read.return_value=self.q
        with patch('lift.time.monotonic',side_effect=[0,.1,4]),self.assertRaisesRegex(RuntimeError,'未确认到位'):
            stage(self.a,self.q,self.u,'UP',lambda *_:'UP')
        self.a.r.Joint_Pos_Vel.assert_called_once()
    def test_recovered_before_prompt(self):
        samples=iter([-.0408,0,0,0,0,0,0,0,0,0])
        def read():
            self.a.vel[4]=next(samples)
            return self.q if self.a.read.call_count<=6 else self.u
        self.a.read.side_effect=read
        ask=Mock(return_value='UP')
        stage(self.a,self.q,self.u,'UP',ask)
        ask.assert_called_once()
        self.a.r.Joint_Pos_Vel.assert_called_once()
    def test_spike_at_confirmation(self):
        self.a.read.return_value=self.q
        def ask(prompt,observe):
            self.a.vel[4]=-.0408
            observe()
            self.a.vel[4]=0
            return 'UP'
        with self.assertRaisesRegex(RuntimeError,'反馈不稳定'):
            stage(self.a,self.q,self.u,'UP',ask)
        self.a.r.Joint_Pos_Vel.assert_not_called()
    def test_persistent_motion(self):
        self.a.read.return_value=self.q
        self.a.vel[4]=-.0408
        with patch('lift.time.perf_counter',side_effect=[0,6,6]),self.assertRaisesRegex(RuntimeError,'ID 5'):
            stage(self.a,self.q,self.u,'UP',Mock())
        self.a.r.Joint_Pos_Vel.assert_not_called()
if __name__=='__main__':unittest.main()
