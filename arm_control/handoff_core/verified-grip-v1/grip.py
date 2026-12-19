"""原位夹爪测试。无关节轨迹、无自动重试。"""
import time
from arm import Arm,ROOT

OPEN = 0.8
CLOSE = 0.04
SPEED = 0.25
TORQUE = 0.2

def stationary(a,read):
    """Require four fresh samples. Never act on a delayed confirmation."""
    quiet=0
    peak={}
    deadline=time.perf_counter()+2
    for _ in range(32):
        pos=read()
        moving={i:v for i,v in enumerate(a.vel,1) if abs(v)>.03}
        for i,v in moving.items():
            if abs(v)>abs(peak.get(i,0)):
                peak[i]=v
        quiet=0 if moving else quiet+1
        if time.perf_counter()>deadline:
            break
        if quiet>=4:
            if not peak:
                return pos,True
            break
        time.sleep(.025)
    detail='，'.join(f'{"夹爪" if i==7 else "J"+str(i)} (ID {i}) {v:+.4f} rad/s' for i,v in sorted(peak.items()))
    reason='已恢复静止，请重新确认' if quiet>=4 else '未确认静止，停止本次操作'
    msg=f'{reason}。速度峰值 {detail or "采样超时"}，阈值 0.0300 rad/s，未发令'
    print(msg,flush=True)
    with (ROOT/'grip_diagnostic.log').open('a',encoding='utf8') as out:
        print(time.strftime('%Y-%m-%d %H:%M:%S'),msg,file=out)
    if quiet<4:
        raise RuntimeError('静止检查未通过')
    return pos,False

def confirmed_input(prompt,refresh):
    import msvcrt,sys
    if not sys.stdin.isatty():
        raise RuntimeError('请直接在交互式 PowerShell 中运行')
    print(prompt, end='', flush=True)
    line=''
    while True:
        refresh()
        while msvcrt.kbhit():
            c=msvcrt.getwch()
            if c in ('\x00','\xe0'):
                msvcrt.getwch()
            elif c in ('\x03','\x1b'):
                raise KeyboardInterrupt
            elif c=='\r':
                print()
                return line
            elif c=='\b' and line:
                line=line[:-1]
                print('\b \b',end='',flush=True)
            elif c.isprintable():
                line+=c
                print(c,end='',flush=True)
        time.sleep(.06)

def cycle(a,ask=None):
    origin=a.read()
    def read():
        q=a.read()
        if max(abs(x-y) for x,y in zip(origin[:6],q[:6])) > .025:
            raise RuntimeError('检测到机械臂姿态变化')
        return q[6]
    if ask is None:
        def ask(prompt):
            return confirmed_input(prompt,read)
    def move(goal,word):
        start,ready=stationary(a,read)
        if not ready:
            if ask(f'确认周围安全后再次输入 {word}，其他输入退出 > ').strip()!=word:
                raise RuntimeError('已取消')
            start,ready=stationary(a,read)
            if not ready:
                raise RuntimeError('速度反复超限，停止本次操作')
        if goal==CLOSE and abs(start-OPEN)>.04:
            raise RuntimeError('合拢前开度改变')
        if goal==OPEN and not -.02<=start<=OPEN+.02:
            raise RuntimeError('张开前位置超出测试范围')
        if abs(goal-start)<.03:
            return start
        if a.r.gripper_control(goal,SPEED,TORQUE) is False:
            raise RuntimeError('SDK 拒绝夹爪指令')
        begin=time.monotonic()
        while True:
            x=read()
            dt=time.monotonic()-begin
            print(f'夹爪目标 {goal:.3f}  实测 {x:.3f} rad',flush=True)
            if abs(x-goal)<.03:
                return x
            if (x-start)*(goal-start)<-.02:
                raise RuntimeError('夹爪方向异常')
            if dt>1.2 and abs(x-start)<.02:
                raise RuntimeError('夹爪没有明显位移，请检查 7 号电机及机械限位')
            if dt>abs(goal-start)/SPEED+1.5:
                if goal==CLOSE and start-x>.03:
                    print('合拢未到位，可能接触物体或受阻，不能据此判定抓牢。')
                    return x
                raise RuntimeError('张开未到位，取消合拢')
            time.sleep(.12)
    print(f'夹爪初始位置 {origin[6]:.3f} rad')
    if not -.02<=origin[6]<=OPEN+.02:
        raise RuntimeError('初始开度不适合张开测试')
    if ask('确认无负载、开合区无障碍，输入 OPEN 张开夹爪，其他输入退出 > ').strip()!='OPEN':
        return
    opened=move(OPEN,'OPEN')
    if ask('将轻质软物固定在支架上，禁止手持。手和工具全部离开后输入 GRIP 合拢，其他输入退出 > ').strip()!='GRIP':
        return
    if abs(read()-opened)>.04:
        raise RuntimeError('等待期间开度改变')
    end=move(CLOSE,'GRIP')
    print(f'实测合拢量 {opened-end:.3f} rad。不会抬臂，请勿依赖夹爪承重。')
    if ask('物体有支撑、周围无人时输入 RELEASE 重新张开，其他输入退出 > ').strip()=='RELEASE':
        move(OPEN,'RELEASE')

if __name__=='__main__':
    print('原位抓取 | 不回零、不抬臂。请先关闭其他控制程序，确认底座固定、臂和负载有支撑、急停可用。')
    print('程序退出可能失去保持力。异常时使用硬件急停，软件退出不能代替急停。')
    if input('确认安全后输入 READY 初始化，其他输入取消 > ').strip()=='READY':
        try:
            arm=Arm()
            cycle(arm)
        except (Exception,KeyboardInterrupt) as e:
            print('不再下发后续动作。',e)
            raise SystemExit(1)
