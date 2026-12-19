from pathlib import Path
import os,sys,time,math,json
ROOT=Path(__file__).resolve().parent
SDK=Path(os.environ.get('PANTHERA_TEAM_SDK', ROOT.parent/'runtime'/'Panthera-HT_SDK-Windows'/'panthera_python'))
sys.path.insert(0,str(SDK/'scripts'))
LO=[-2.7,-.1,-.1,-2.1,-1.7,-2.7,-.2]
HI=[2.7,3.14,4.2,1.6,1.7,2.7,2.2]

def check(q):
    if len(q)!=7 or any(not a<=x<=b for x,a,b in zip(q,LO,HI)):
        raise ValueError('位置超限或数据无效')
    return q

def target(q,i,d):
    v=list(q)
    v[i]+=d*(.02 if i==6 else .01)
    return check(v)

def validate(states,last):
    if [s.ID for s in states]!=list(range(1,8)):
        raise RuntimeError('需要 1–7 号电机和夹爪，请核对配置')
    if any(s.fault or not math.isfinite(s.velocity) for s in states):
        raise RuntimeError('电机故障或反馈异常，禁止运动')
    if last and any(s.time==t for s,t in zip(states,last)):
        raise RuntimeError('反馈时间戳未更新，禁止运动')
    return check([float(s.position) for s in states])

class Arm:
    def __init__(self):
        import yaml
        from Panthera_lib.Panthera import Panthera,detect_livelybot_serial_ports
        ports=detect_livelybot_serial_ports()
        if not ports:
            raise RuntimeError('未识别 VID_CAF1 通信板，未打开串口')
        config=SDK/'robot_param'/'Follower.yaml'
        params=yaml.safe_load(config.read_text(encoding='utf8'))['robot']
        if not params['gripper_installed'] or params['joint_limits']['lower']!=LO[:6] or params['joint_limits']['upper']!=HI[:6]:
            raise RuntimeError('配置变更，请重新核对关节限位和夹爪')
        os.chdir(SDK/'scripts')
        class VerifiedPanthera(Panthera):
            def _adapt_serial_ports(self,motor_config):
                # Do not let the SDK silently fall back to the sample COM port.
                boards=motor_config['robot']['CANboard']
                if sum(int(b['CANport_num']) for b in boards.values()) != 1 or detect_livelybot_serial_ports()!=ports:
                    raise RuntimeError('端口变化或配置不匹配，取消连接')
                motor_config['robot']['Serial_Ports']=ports[:1]
        self.r=VerifiedPanthera(config_path=str(config))
        self.last=None
        self.read()
        self.read()
    def read(self):
        # Only retry status queries. Never resend a motion command on timeout.
        deadline=time.monotonic()+.45
        for _ in range(8):
            self.r.send_get_motor_state_cmd()
            time.sleep(.04)
            s=list(self.r.get_current_state())+[self.r.get_current_state_gripper()]
            q=validate(s,None)  # faults, IDs and limits must pass on every sample
            stale=[x.ID for x,t in zip(s,self.last or []) if x.time==t]
            if time.monotonic()>deadline:
                break
            if not stale:
                self.last=[x.time for x in s]
                self.vel=[x.velocity for x in s]
                return q
        raise RuntimeError(f'反馈超时，时间戳未更新的电机 ID {stale}，禁止运动')
    def step(self,i,d):
        q=self.read()
        if max(map(abs,self.vel))>.03:
            raise RuntimeError('电机未静止')
        goal=target(q,i,d)
        if i==6:
            ok=self.r.gripper_control(goal[6],.1,.2)
        else:
            ok=self.r.Joint_Pos_Vel(goal[:6],[.05]*6,iswait=False)
        if ok is False:
            raise RuntimeError('SDK 拒绝指令')
        return goal

