import tkinter as tk
from tkinter import ttk,messagebox,filedialog
from arm import Arm,ROOT,target,check
import time,json
from pathlib import Path

class Panel:
    def __init__(self,w):
        self.w=w
        self.arm=None
        self.q=[0.,.6,1.,0.,0.,0.,.5]
        self.rows=[]
        self.rec=None
        self.play=False
        self.locked=False
        self.last=0
        self.pending=None
        self.feedback=None
        self.note=tk.StringVar(value='离线练习 · 不连接硬件')
        w.title('Panthera HT   /   六轴控制台')
        w.configure(bg='#10283a')
        w.option_add('*Font',('Microsoft YaHei UI',11))
        tk.Label(w,text='PANTHERA   /   六轴控制台',font=('Segoe UI',18,'bold'),bg='#10283a',fg='white').pack(pady=(18,5))
        tk.Label(w,textvariable=self.note,bg='#10283a',fg='#65e4cc',wraplength=560).pack(pady=6)
        box=ttk.Frame(w,padding=18)
        box.pack(fill='both',padx=18,pady=12)
        for j,t in enumerate(['轴','位置 rad','相对限位','减小','增大']):
            ttk.Label(box,text=t).grid(row=0,column=j,pady=6)
        self.lines=[]
        for i in range(7):
            ttk.Label(box,text='J'+str(i+1) if i<6 else '夹爪').grid(row=i+1,column=0,padx=10)
            val=ttk.Label(box,width=9,anchor='center')
            val.grid(row=i+1,column=1)
            bar=ttk.Progressbar(box,length=170)
            bar.grid(row=i+1,column=2,padx=15)
            self.lines.append((val,bar))
            for j,d in enumerate([-1,1]):
                k='asdfghz'[i] if j==0 else 'qwertyx'[i]
                ttk.Button(box,text=('−  ' if j==0 else '+  ')+k.upper(),width=7,takefocus=False,command=lambda i=i,d=d:self.step(i,d)).grid(row=i+1,column=3+j,padx=3,pady=5)
                w.bind('<KeyPress-'+k+'>',lambda e,i=i,d=d:self.key(i,d))
        self.info=tk.StringVar(value='离线模式只改变显示数值')
        tk.Label(w,textvariable=self.info,bg='#10283a',fg='#ffde96',wraplength=510).pack()
        confirm=ttk.Frame(w)
        confirm.pack(pady=4)
        self.go=ttk.Button(confirm,text='确认实机点动',command=self.execute,state='disabled',takefocus=False)
        self.go.pack(side='left')
        ttk.Button(confirm,text='取消待执行动作',command=self.cancel).pack(side='left')
        w.bind('<Escape>',lambda e:self.cancel())
        tools=ttk.Frame(w,padding=8)
        tools.pack()
        self.connect_btn=ttk.Button(tools,text='连接实机读状态',command=self.connect)
        self.connect_btn.pack(side='left',padx=4)
        self.record_btn=ttk.Button(tools,text='开始录制',command=self.record)
        self.record_btn.pack(side='left',padx=4)
        ttk.Button(tools,text='离线回放',command=self.replay).pack(side='left',padx=4)
        ttk.Button(tools,text='停止回放',command=self.stop).pack(side='left',padx=4)
        tk.Label(w,text='单步 0.01 rad  ·  夹爪 0.02 rad  ·  实机每步需鼠标确认\n退出不主动回零，软件按钮不能代替硬件急停',bg='#10283a',fg='#c3dce8').pack(pady=14)
        w.protocol('WM_DELETE_WINDOW',self.close)
        self.tick()
    def key(self,i,d):
        if not self.arm and not self.locked:self.step(i,d)
    def connect(self):
        if self.rec is not None or self.play or self.arm or self.locked:return
        if not messagebox.askokcancel('实机连接','请确认已固定底座、清空工作区、支撑负载并备好急停。将初始化 SDK 并请求状态。'):return
        try:
            self.connect_btn.state(['disabled'])
            self.arm=Arm()
            self.info.set('选择加减按钮后，请在本窗口确认动作')
            self.note.set('实机反馈 · 仅鼠标点动，每步需确认')
        except Exception as e:
            self.note.set(str(e))
            self.connect_btn.state(['!disabled'])
    def fail(self,e):
        self.cancel()
        self.locked=True
        self.note.set('已禁止新指令，请检查设备并重启  '+str(e))
        if self.rec is not None:self.record()
    def cancel(self):
        if self.pending:
            self.info.set('已取消，未发令')
        self.pending=None
        self.go.state(['disabled'])
    def step(self,i,d):
        if self.locked:return
        if self.play:
            self.info.set('请先停止离线回放')
            return
        if self.feedback or time.monotonic()-self.last<.45:
            self.info.set('请等待上一步反馈')
            return
        try:
            if self.arm:
                self.cancel()
                target(self.q,i,d)
                self.pending=(i,d,time.monotonic()+10)
                name='夹爪' if i==6 else f'J{i+1}'
                self.info.set(f'待确认 {name} {d*(.02 if i==6 else .01):+.2f} rad · 确认工作区无人、无障碍且急停可用（10 秒）')
                self.go.state(['!disabled'])
                return
            else:self.q=target(self.q,i,d)
            self.last=time.monotonic()
        except Exception as e:
            if self.arm:self.fail(e)
            else:self.note.set(str(e))
    def execute(self):
        if not self.pending or self.locked or not self.arm:return
        i,d,deadline=self.pending
        self.cancel()
        if time.monotonic()>=deadline:return
        try:
            goal=self.arm.step(i,d)
            self.last=time.monotonic()
            self.feedback=(i,goal[i],d*(.02 if i==6 else .01))
            self.info.set('SDK 已提交，正在核对实际位置')
        except Exception as e:self.fail(e)
    def tick(self):
        from arm import LO,HI
        if self.pending and time.monotonic()>=self.pending[2]:
            self.cancel()
            self.info.set('确认超时，未发令')
        if self.arm and not self.locked:
            try:self.q=self.arm.read()
            except Exception as e:self.fail(e)
            if self.feedback and not self.locked and time.monotonic()-self.last>=1:
                i,goal,delta=self.feedback
                self.feedback=None
                actual=self.q[i]-goal+delta
                msg=f'第 {i+1} 路 · 指令 {delta:+.3f} rad · 实测变化 {actual:+.4f} rad'
                self.info.set(msg)
                if abs(actual-delta)>.5*abs(delta):
                    self.fail('位移与指令不符，请勿重复点动')
        for (v,b),x,a,c in zip(self.lines,self.q,LO,HI):
            v.configure(text=f'{x:+.3f}')
            b['value']=100*(x-a)/(c-a)
        if self.rec is not None:self.rows.append([round(time.monotonic()-self.rec,3),self.q.copy()])
        self.w.after(100,self.tick)
    def record(self):
        if self.play:return
        if self.rec is None:
            if self.locked:return
            self.rows=[]
            self.rec=time.monotonic()
            self.record_btn.configure(text='停止并保存')
        else:
            self.rec=None
            self.record_btn.configure(text='开始录制')
            folder=ROOT/'records'
            folder.mkdir(exist_ok=True)
            path=folder/(('real' if self.arm else 'demo')+str(time.time_ns())+'.json')
            path.write_text(json.dumps(self.rows),encoding='utf8')
            if not self.locked:self.note.set('实机 · 已保存 '+path.name if self.arm else '离线 · 已保存 '+path.name)
    def stop(self):
        if self.play:
            self.play=False
            self.w.after_cancel(self.job)
            self.note.set('离线练习')
    def replay(self):
        if self.arm or self.rec is not None or self.play or self.locked:
            messagebox.showinfo('离线回放','仅在离线且未录制时可用')
            return
        path=filedialog.askopenfilename(initialdir=ROOT/'records',filetypes=[('轨迹','*.json')])
        if not path:return
        try:
            rows=[(float(t),check(q)) for t,q in json.loads(Path(path).read_text(encoding='utf8'))]
            if not rows or any(not 0<=t<86400 for t,q in rows):raise ValueError()
        except Exception:
            self.note.set('轨迹文件无效')
            return
        self.play=True
        self.note.set('离线回放中')
        start=time.monotonic()
        def show(n):
            if n==len(rows):
                self.play=False
                self.note.set('离线回放完成')
                return
            self.q=rows[n][1]
            delay=rows[n+1][0] if n+1<len(rows) else rows[n][0]+.15
            self.job=self.w.after(max(1,int(1000*(start+delay-time.monotonic()))),show,n+1)
        show(0)
    def close(self):
        if self.arm and not messagebox.askokcancel('退出实机','退出可能改变电机保持状态，请确认机械臂及负载已得到支撑。'):return
        if self.rec is not None:self.record()
        self.w.destroy()

if __name__=='__main__':
    w=tk.Tk()
    Panel(w)
    w.mainloop()

