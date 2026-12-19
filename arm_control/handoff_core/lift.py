"""Empty-gripper tabletop commissioning. The default run never opens a port."""
import json,math,sys,time
from arm import Arm,SDK,ROOT,check
from grip import confirmed_input

class LiftArm(Arm):
    """Record cached SDK feedback without sending an extra motor command."""
    def __init__(self):
        self.phase='初始化'
        self.trace_start=time.perf_counter()
        super().__init__()

    def read(self):
        q=super().read()
        if self.phase!='初始化':
            s=self.r.get_current_state()[2]
            row={'elapsed':round(time.perf_counter()-self.trace_start,3),
                 'stage':self.phase,'q_rad':q,'velocity':list(map(float,self.vel)),
                 'j3_torque':float(s.torque),'j3_mode':int(s.mode),'j3_fault':int(s.fault)}
            with (ROOT/'lift_feedback.jsonl').open('a',encoding='utf8') as f:
                f.write(json.dumps(row,ensure_ascii=False)+'\n')
        return q

def plan(q,fk):
    check(q)
    if any(abs(v)>.12 for v in q[1:6]):
        raise ValueError('起点与本次调试的折叠姿态不符，取消动作')
    goal=q.copy()
    goal[2]+=.04
    check(goal)
    pts=[]
    for i in range(11):
        sample=q.copy()
        sample[2]+=.004*i
        pts.append([1000*x for x in fk(sample[:6])])
    x,y,z=[b-a for a,b in zip(pts[0],pts[-1])]
    if not (15<z<23 and math.hypot(x,y)<9 and all(b[2]>a[2] for a,b in zip(pts,pts[1:]))):
        raise ValueError('末端预计轨迹不在本轮调试范围内')
    print(f'模型预计 J3 {q[2]:+.4f} → {goal[2]:+.4f} rad，夹爪中心升高 {z:.1f} mm，水平偏移 {math.hypot(x,y):.1f} mm，夹爪会略微倾斜')
    return goal

def preview():
    import pinocchio as pin,numpy as np
    m=pin.buildModelFromUrdf(str(next(SDK.rglob('*follower.urdf'))))
    data=m.createData()
    def fk(q):
        pin.framesForwardKinematics(m,data,np.array(q))
        return data.oMf[m.getFrameId('gripper_center_link')].translation.copy()
    print('离线预览 · 采用历史姿态，未连接设备')
    plan([-1.47718,-.00126,0,-.00565,-.04398,.03393,.01],fk)

def near(x,y,tol):
    return max(abs(a-b) for a,b in zip(x,y))<=tol

def report(message):
    print(message,flush=True)
    with (ROOT/'lift.log').open('a',encoding='utf8') as out:
        print(time.strftime('%Y-%m-%d %H:%M:%S'),message,file=out)

def stage(a,start,goal,word,ask=confirmed_input,log=report):
    a.phase=word+' 等待确认'
    quiet=0
    last=None
    peaks={}
    def observe():
        nonlocal quiet,last
        q=a.read()
        if not near(q[:6],start[:6],.006) or abs(q[6]-start[6])>.03:
            raise RuntimeError('等待时姿态变化，取消动作')
        moving={i:v for i,v in enumerate(a.vel,1) if abs(v)>.03}
        for i,v in moving.items():
            if abs(v)>abs(peaks.get(i,0)):peaks[i]=v
        now=time.perf_counter()
        if last is None or now-last>.3:quiet=0
        last=now
        quiet=0 if moving else quiet+1
        return q
    def detail():
        return '，'.join(f'ID {i} {v:+.4f} rad/s' for i,v in sorted(peaks.items()))
    for _ in range(3):
        peaks.clear()
        quiet=0
        log(f'{word} 等待七路连续静止，尚未发令')
        deadline=time.perf_counter()+5
        while quiet<4:
            observe()
            if time.perf_counter()>deadline:
                raise RuntimeError(f'静止检查超时，未发令。{detail()}')
            if quiet<4:time.sleep(.025)
        if peaks:log(f'已恢复静止，之前速度峰值 {detail()}')
        peaks.clear()
        if ask(f'确认路径清空、空载且急停可用，输入 {word} 执行，其他输入取消 > ',observe).strip()!=word:
            raise RuntimeError('已取消')
        q=observe()
        if quiet>=4 and not peaks:break
        log(f'确认期间反馈不稳定，未发令，请等待新提示。{detail()}')
    else:raise RuntimeError('多次确认期间反馈不稳定，取消动作')
    if a.r.Joint_Pos_Vel(goal[:6],[.04]*6,iswait=False) is False:
        raise RuntimeError('SDK 拒绝动作')
    a.phase=word+' 已提交'
    log(f'{word} 已提交 SDK，J3 起点 {q[2]:+.4f}，目标 {goal[2]:+.4f} rad，等待反馈')
    until=time.monotonic()+3
    settled=0
    low=high=q[2]
    x=q
    while time.monotonic()<until:
        x=a.read()
        low=min(low,x[2])
        high=max(high,x[2])
        for i,v in enumerate(x):
            if not min(q[i],goal[i])-.012<=v<=max(q[i],goal[i])+.012:
                raise RuntimeError(f'第 {i+1} 路偏离预期范围')
        settled=settled+1 if near(x[:6],goal[:6],.005) and max(map(abs,a.vel))<=.03 else 0
        if settled>=4:
            log(f'{word} 到位，J3 实测 {x[2]:+.4f} rad')
            return x
        time.sleep(.04)
    raise RuntimeError(f'未确认到位，J3 实测 {x[2]:+.4f} rad，目标 {goal[2]:+.4f} rad，范围 {low:+.4f} 至 {high:+.4f} rad。请勿连续重试')

def live():
    from clearance import geometry,screen
    print('仅空载。固定底座，确认整个臂及夹爪路径没有人或障碍，备好硬件急停和防坠支撑。')
    print('无碰撞检测。退出可能卸力，取消或报错不会主动回位，也不能撤销已发指令。')
    if input('确认以上条件后输入 READY 初始化 > ').strip()!='READY':return
    if input('确认臂身和夹爪均未接触桌面、底座或支架，且无人扶持，输入 CLEAR；不确定请回车退出 > ').strip()!='CLEAR':return
    geometry()
    a=LiftArm()
    try:
        home=a.read()
        report(f'实机抬臂已连接，J3 初始位置 {home[2]:+.4f} rad')
        fk=lambda q:a.r.forward_kinematics(q)['position']
        up=plan(home,fk)
        report(f'有限连杆采样间隙 {screen(home,up):.2f} mm，未检查桌面或线束')
        raised=stage(a,home,up,'UP')
        report(f'起始 J3 {home[2]:+.4f}，抬起 J3 {raised[2]:+.4f} rad，根据关节反馈估算升高 {(fk(raised[:6])[2]-fk(home[:6])[2])*1000:.1f} mm')
        screen(raised,home)
        returned=stage(a,raised,home,'BACK')
        report(f'已返回本次起始姿态，J3 {returned[2]:+.4f} rad。')
    except (Exception,KeyboardInterrupt) as e:
        report(f'不再下发运动指令。{e}')
    finally:
        while input('确认机械臂已有可靠支撑后输入 EXIT 退出，退出可能卸力 > ').strip()!='EXIT':
            pass

if __name__=='__main__':
    if sys.argv[1:]==['--live']:live()
    else:preview()
