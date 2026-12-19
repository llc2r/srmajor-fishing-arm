import unittest, tempfile, tkinter as tk, time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch,Mock
import arm,panel,vision
import numpy as np
class Tests(unittest.TestCase):
    def test_button_confirmation(self):
        w=tk.Tk()
        w.withdraw()
        p=panel.Panel(w)
        p.arm=Mock()
        p.arm.read.return_value=p.q.copy()
        p.arm.step.return_value=arm.target(p.q,0,1)
        p.rec=time.monotonic()
        box=p.lines[0][0].master
        buttons=[b for b in box.winfo_children() if isinstance(b,panel.ttk.Button)]
        self.assertEqual(len(buttons),14)
        for n,b in enumerate(buttons):
            b.invoke()
            self.assertEqual(p.pending[:2],(n//2,1 if n%2 else -1))
            p.cancel()
        buttons[1].invoke()
        p.pending=(0,1,0)
        p.go.invoke()
        p.arm.step.assert_not_called()
        buttons[1].invoke()
        p.go.invoke()
        p.go.invoke()
        p.arm.step.assert_called_once_with(0,1)
        p.rec=None
        p.last-=2
        p.tick()
        self.assertTrue(p.locked)
        w.destroy()
    def test_limits(self):
        for i in range(7):
            for q,d in [(arm.HI,1),(arm.LO,-1)]:
                with self.assertRaises(ValueError):arm.target(q,i,d)
        with self.assertRaises(ValueError):arm.check([float('nan')]*7)
    def test_feedback(self):
        states=[SimpleNamespace(ID=i+1,time=2,position=0,velocity=0,fault=0) for i in range(7)]
        self.assertEqual(arm.validate(states,[1]*7),[0]*7)
        with self.assertRaises(RuntimeError):arm.validate(states,[2]*7)
        states[4].fault=1
        with self.assertRaises(RuntimeError):arm.validate(states,None)
    def test_steps(self):
        a=arm.Arm.__new__(arm.Arm)
        a.r=Mock()
        a.read=lambda:[0]*7
        a.vel=[0]*7
        a.step(2,1)
        a.r.Joint_Pos_Vel.assert_called_once_with([0,0,.01,0,0,0],[.05]*6,iswait=False)
        a.step(6,1)
        a.r.gripper_control.assert_called_once_with(.02,.1,.2)
        a.vel[1]=2
        with self.assertRaises(RuntimeError):a.step(0,1)
    def test_vision(self):
        img=np.zeros((180,240,3),np.uint8)
        self.assertIsNone(vision.detect(img))
        img[40:100,50:110,2]=255
        self.assertEqual(vision.detect(img),(80,70))
    def test_panel(self):
        with tempfile.TemporaryDirectory() as d,patch.object(panel,'ROOT',Path(d)):
            w=tk.Tk()
            w.withdraw()
            p=panel.Panel(w)
            p.record()
            p.key(0,1)
            w.update()
            time.sleep(.16)
            w.update()
            p.record()
            f=next(Path(d).rglob('*.json'))
            p.q[0]=0
            with patch.object(panel.filedialog,'askopenfilename',return_value=str(f)):p.replay()
            self.assertEqual(p.q[0],.01)
            p.stop()
            p.close()
if __name__=='__main__':unittest.main()
