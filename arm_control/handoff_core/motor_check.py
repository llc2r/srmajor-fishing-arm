"""Diagnostic polling only. SDK initialization and shutdown still apply."""
import time,json
from arm import Arm,ROOT

class Probe(Arm):
    def __init__(self,path):
        self.path=path
        self.samples=[]
        super().__init__()

    def read(self):
        self.r.send_get_motor_state_cmd()
        time.sleep(.06)
        states=list(self.r.get_current_state())+[self.r.get_current_state_gripper()]
        # SDK receive time is in seconds with millisecond resolution.
        row=[dict(id=int(s.ID),stamp=float(s.time),pos=float(s.position),
                  vel=float(s.velocity),torque=float(s.torque),
                  mode=int(s.mode),fault=int(s.fault)) for s in states]
        with self.path.open('a',encoding='utf8') as f:
            print(json.dumps(dict(time=time.time(),motors=row)),file=f)
        if [s['id'] for s in row]!=list(range(1,8)):
            raise RuntimeError('反馈 ID 不符，请检查日志')
        for s in row:
            if s['fault']:
                raise RuntimeError(f"ID {s['id']} 故障码 0x{s['fault']:02X}")
        self.samples.append(row)
        return row

    def summary(self):
        for axis in zip(*self.samples):
            last=axis[-1]
            changes=sum(a['stamp']<b['stamp'] for a,b in zip(axis,axis[1:]))
            print(f"ID {last['id']}  模式 {last['mode']}  故障 0x{last['fault']:02X}  位置 {last['pos']:.4f} rad  速度峰值 {max(abs(x['vel']) for x in axis):.4f} rad/s  力矩反馈 {last['torque']:.3f} Nm  时间戳更新 {changes}/{len(axis)-1}")

if __name__=='__main__':
    print('状态采集约 5 秒，不发运动目标。SDK 退出时可能切换制动或卸力。')
    print('关闭其他控制程序，确保空载、可靠防坠、人员远离运动范围，急停可用。')
    if input('确认上述条件后输入 CHECK，回车取消 > ').strip()=='CHECK':
        path=ROOT/time.strftime('motor_check_%Y%m%d_%H%M%S.jsonl')
        print('日志',path)
        try:
            probe=Probe(path)
            for _ in range(48):
                probe.read()
                time.sleep(.04)
            probe.summary()
        except Exception as e:
            print('采集异常',e)
        finally:
            input('确保已有可靠支撑后按回车结束，退出可能卸力。')
