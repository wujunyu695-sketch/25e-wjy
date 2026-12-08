"""云台角度环调试。输入框是草稿，板端回传是已生效值；角度/转速独立绘图。"""
import csv
import json
import time
from collections import deque
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
from protocol import scaled_number

NAMES = ('Yaw', 'Pitch')
STATES = ('停止', '使能中', '确认驱动', '角度闭环/保持目标', '限时慢转', '故障', '等待停止应答', '回机械原点', '记录机械原点')
FAULTS = ('无', '串口发送失败', '应答拒绝/超时', '位置反馈过期', '驱动异常/状态过期', '角度超限', '蓝牙失联')
LABELS = ('Kp (RPM/°)', 'Ki (RPM/°/s)', 'Kd (RPM·s/°)', '速度上限 RPM', '到位误差 °', '最小角度 °', '最大角度 °')
LIMITS = ((0,20), (0,10), (0,10), (1,30), (0.1,5), (-3600,-0.001), (0.001,3600))


def gimbal_config(axis, values):
    if axis not in (0,1) or len(values) != 7:
        raise ValueError('需要轴号和7个参数')
    numbers = [scaled_number(v, *LIMITS[i]) for i,v in enumerate(values)]
    return f'GIMBAL {axis} CONFIG ' + ','.join(map(str,numbers))


class GimbalPanel:
    def __init__(self, app, tabs):
        self.app = app
        self.latest = [None, None]
        self.received = [0,0]
        self.records = [deque(maxlen=12000), deque(maxlen=12000)]
        self.window = None
        self.canvases = {}
        self.fields = []
        self.status = [tk.StringVar(value=f'{name}：等待板端反馈') for name in NAMES]
        self.applied = [tk.StringVar(value='已应用参数：等待板端回传') for _ in NAMES]
        for axis in range(2):
            self.fields.append([tk.StringVar(value=v) for v in
                ('0.2','0','0','5','0.5', '-180' if axis==0 else '-90', '180' if axis==0 else '90')])
        self.target = [tk.StringVar(value='0') for _ in NAMES]
        self.relative = [tk.StringVar(value='10') for _ in NAMES]
        self.rpm = [tk.StringVar(value='2') for _ in NAMES]
        self.duration = [tk.StringVar(value='3') for _ in NAMES]
        page=ttk.Frame(tabs,padding=12)
        tabs.add(page,text='云台角度环')
        ttk.Label(page,text='Yaw / Pitch · 目标角度 → 位置PID → 速度报文',style='Title.TLabel').pack(anchor='w')
        ttk.Label(page,text='两轴独立调参；如果驱动器已保存机械零点，上电低速回零后自动保持0°。').pack(anchor='w',pady=8)
        row=ttk.Frame(page);row.pack(fill='x',pady=6)
        ttk.Button(row,text='打开云台调参与曲线窗口',command=self.open).pack(side='left')
        ttk.Button(row,text='双轴慢转 2RPM / 3秒',command=self.jog_both).pack(side='left',padx=8)
        ttk.Button(row,text='停止全部电机',command=app.stop,style='Stop.TButton').pack(side='left',padx=8)
        for variable in self.status:
            ttk.Label(page,textvariable=variable,wraplength=1000).pack(anchor='w',pady=8)
        ttk.Label(page,text='当前软件零点不是机械零位；Pitch默认范围±90°、Yaw默认±180°，请根据机构设置。\n'
                  '记录原点前先手动摆到期望姿态。回零使用驱动器单圈就近模式，2RPM，最长约30秒；确认转动路径无碰撞。\n'
                  '有已保存原点时，上电回零成功后STM32使能角度闭环并保持0°；新目标会替换0°并持续保持到下一条命令。\n'
                  '慢转测试为速度模式，不运行角度PID，但保留限位、反馈与通信超时检查。\n'
                  '相对±90°以命令执行时的实际位置为基准。参数应用到RAM，复位恢复源码默认值。',
                  wraplength=1000).pack(anchor='w',pady=8)

    def invalidate(self):
        self.latest=[None,None];self.received=[0,0]
        for axis in range(2):
            self.records[axis].clear()
            self.status[axis].set(f'{NAMES[axis]}：反馈已失效，等待当前板端')
            self.applied[axis].set('已应用参数：等待板端回传')
        self.draw()

    def jog_both(self):
        if self.app.operating_mode != 'DEBUG':
            messagebox.showerror('云台调试','请切换到调试/标定模式');return
        if any(not self.latest[a] or time.monotonic()-self.received[a]>2 for a in (0,1)):
            messagebox.showerror('云台未就绪','请先等待两轴新鲜反馈');return
        self.app.send(['GIMBAL 0 JOG 2000,3000','GIMBAL 1 JOG 2000,3000'])

    def send(self, axis, action, value=None):
        if self.app.operating_mode != 'DEBUG' and action != 'STOP':
            messagebox.showerror('云台调试','请切换到调试/标定模式');return
        try:
            prefix=f'GIMBAL {axis} '
            if action=='CONFIG': command=gimbal_config(axis,[v.get() for v in self.fields[axis]])
            elif action=='TARGET': command=prefix+f'TARGET {scaled_number(self.target[axis].get() if value is None else value,-3600,3600)}'
            elif action=='REL': command=prefix+f'REL {scaled_number(self.relative[axis].get() if value is None else value,-3600,3600)}'
            elif action=='JOG':
                rpm=scaled_number(self.rpm[axis].get(),1,5)*(value or 1)
                duration=scaled_number(self.duration[axis].get(),0.1,10)
                command=prefix+f'JOG {rpm},{duration}'
            else: command=prefix+action
        except ValueError as exc:
            messagebox.showerror('参数错误',str(exc));return
        if action not in ('STOP','CONFIG') and (not self.latest[axis] or time.monotonic()-self.received[axis]>2):
            self.app.send(['STATUS'])
            messagebox.showerror('云台反馈待刷新', f'{NAMES[axis]} 遥测尚未收到或超过2秒未更新，已请求刷新状态。\n请等待该轴状态更新后重新点击；本次未发送运动指令。');return
        self.app.send([command])

    def set_mechanical_home(self, axis):
        if not self.latest[axis] or time.monotonic()-self.received[axis]>2:
            messagebox.showerror('云台未就绪','没有新鲜云台反馈。请确认两轴已停止并已上电。');return
        if not messagebox.askyesno('记录机械零点',
            f'确认将当前 {NAMES[axis]} 姿态写入驱动器，并启用下次上电自动回零？\n\n'
            '驱动器会按最近方向回到原点，最远可能转约180°。请确认整个路径不会碰撞或拉扯线缆；否则不要启用自动回零。\n'
            '回零速度会设为 2 RPM。设置会保存到电机驱动器，断电后仍保留。'):
            return
        self.send(axis,'HOME_SET')

    def copy(self, axis):
        if not self.latest[axis] or time.monotonic()-self.received[axis]>2:
            self.app.log('没有新鲜板端云台参数');return
        for variable,value in zip(self.fields[axis],self.latest[axis]['values']):variable.set(f'{value/1000:g}')

    def save(self, axis):
        path=filedialog.asksaveasfilename(defaultextension='.json',initialfile=f'{NAMES[axis]}_pid.json')
        if not path:return
        try:
            values=[v.get() for v in self.fields[axis]];gimbal_config(axis,values)
            with open(path,'w',encoding='utf-8') as file:json.dump({'axis':axis,'values':values},file,ensure_ascii=False,indent=2)
        except (ValueError,OSError) as exc:messagebox.showerror('保存失败',str(exc))

    def load(self, axis):
        path=filedialog.askopenfilename(filetypes=[('参数JSON','*.json')])
        if not path:return
        try:
            with open(path,encoding='utf-8') as file:data=json.load(file)
            if data['axis']!=axis:raise ValueError('文件轴号与当前轴不一致')
            gimbal_config(axis,data['values'])
            for v,x in zip(self.fields[axis],data['values']):v.set(str(x))
        except (ValueError,TypeError,KeyError,OSError) as exc:messagebox.showerror('载入失败',str(exc))

    def open(self):
        if self.window is not None and self.window.winfo_exists():self.window.lift();return
        self.window=tk.Toplevel(self.app.root)
        self.window.title('云台角度环 · Yaw / Pitch · 2026-12-03')
        self.window.geometry('1100x760');self.window.minsize(1000,700)
        tabs=ttk.Notebook(self.window);tabs.pack(fill='both',expand=True,padx=10,pady=10)
        self.canvases={}
        for axis,name in enumerate(NAMES):
            page=ttk.Frame(tabs,padding=10);tabs.add(page,text=name)
            settings=ttk.LabelFrame(page,text='角度环参数（输入草稿；停车后应用）',padding=8);settings.pack(fill='x')
            for i,label in enumerate(LABELS):
                row,col=divmod(i,4)
                ttk.Label(settings,text=label).grid(row=row,column=col*2,padx=4,pady=5,sticky='w')
                ttk.Entry(settings,textvariable=self.fields[axis][i],width=8).grid(row=row,column=col*2+1,padx=4)
            actions=ttk.Frame(page);actions.pack(fill='x',pady=5)
            for title,callback in [('应用此轴PID和限位',lambda a=axis:self.send(a,'CONFIG')),
                ('记录机械零点并启用上电回零',lambda a=axis:self.set_mechanical_home(a)),
                ('复制板端参数',lambda a=axis:self.copy(a)),('保存草稿',lambda a=axis:self.save(a)),
                ('载入草稿',lambda a=axis:self.load(a)),('导出此轴CSV',lambda a=axis:self.export(a))]:
                ttk.Button(actions,text=title,command=callback).pack(side='left',padx=(0,6))
            ttk.Label(page,textvariable=self.applied[axis],wraplength=1050).pack(anchor='w')
            motion=ttk.Frame(page);motion.pack(fill='x',pady=6)
            ttk.Label(motion,text='目标角度°').pack(side='left')
            ttk.Entry(motion,textvariable=self.target[axis],width=8).pack(side='left',padx=4)
            ttk.Button(motion,text='运行到目标',command=lambda a=axis:self.send(a,'TARGET')).pack(side='left')
            ttk.Label(motion,text='相对角度°').pack(side='left',padx=6)
            ttk.Entry(motion,textvariable=self.relative[axis],width=8).pack(side='left')
            for title,callback in [('相对运动',lambda a=axis:self.send(a,'REL')),
                ('当前+90°',lambda a=axis:self.send(a,'REL',90)),('当前−90°',lambda a=axis:self.send(a,'REL',-90)),
                ('回软件零点',lambda a=axis:self.send(a,'TARGET',0))]:
                ttk.Button(motion,text=title,command=callback).pack(side='left',padx=3)
            jog=ttk.Frame(page);jog.pack(fill='x',pady=4)
            ttk.Label(jog,text='慢转RPM').pack(side='left');ttk.Entry(jog,textvariable=self.rpm[axis],width=6).pack(side='left',padx=4)
            ttk.Label(jog,text='时长s').pack(side='left');ttk.Entry(jog,textvariable=self.duration[axis],width=6).pack(side='left',padx=4)
            for title,callback in [('正向慢转',lambda a=axis:self.send(a,'JOG',1)),('反向慢转',lambda a=axis:self.send(a,'JOG',-1)),
                ('保持当前角度',lambda a=axis:self.send(a,'REL',0)),('当前角度设零',lambda a=axis:self.send(a,'ZERO')),
                ('停止此轴',lambda a=axis:self.send(a,'STOP'))]:
                ttk.Button(jog,text=title,command=callback,style='Stop.TButton' if title=='停止此轴' else 'TButton').pack(side='left',padx=3)
            ttk.Label(page,textvariable=self.status[axis],wraplength=1050).pack(anchor='w',pady=5)
            ttk.Label(page,text='记录机械零点前先手动摆正；设置后驱动器以2RPM单圈就近回零，上电回零超时30秒。\n'
                      '上电回零成功后以角度环保持0°；目标角度命令会持续保持新目标，无新命令不会自动回零。\n'
                      '回零失败、反馈失效或软件限位触发时不接受运动，并报告故障。请确认回零路径安全。\n'
                      '“当前角度设零”只修改本次运行的软件零点。\n'
                      '蓝色=目标角度/已发整数RPM，紫色=实际；运行时每轴约5Hz遥测，非完整20ms控制记录。').pack(anchor='w')
            for kind,label in [('angle','角度 (°)'),('speed','电机速度 (RPM)')]:
                ttk.Label(page,text=label).pack(anchor='w')
                canvas=tk.Canvas(page,bg='#141d2c',height=120,highlightthickness=0)
                canvas.pack(fill='both',expand=True,pady=3)
                canvas.bind('<Configure>',lambda e:self.draw())
                self.canvases[axis,kind]=canvas
        self.draw()

    def telemetry(self,data):
        axis=data['axis']
        if self.latest[axis] and data['ms']<self.latest[axis]['ms']:self.records[axis].clear()
        self.latest[axis]=dict(data);self.received[axis]=time.monotonic()
        self.records[axis].append(dict(data))
        self.status[axis].set(f"{NAMES[axis]} · {STATES[data['state']]} / 故障:{FAULTS[data['fault']]} | "
            f"角度 {data['position']/1000:.2f}° → {data['target']/1000:.2f}° | 误差 {data['error']/1000:+.2f}° | "
            f"速度 {data['speed']/1000:g} / 命令 {data['command']} RPM\n"
            f"反馈{'有效' if data['valid'] else '过期'} {data['age']}ms / dt {data['dt']}ms | "
            f"机械零点{'已保存' if data['home'] else '未设置'}（回零状态0x{data['home_status']:02X}） | "
            f"{'到位' if data['reached'] else '未到位'} | 停止{'已确认' if data['stopped'] else '未确认'} | "
            f"RX {data['rx']}B / 有效帧 {data['frames']} / 超时 {data['timeouts']}")
        self.applied[axis].set('板端已应用：'+'  '.join(f'{label.split()[0]}={value/1000:g}' for label,value in zip(LABELS,data['values'])))
        self.draw()

    def draw(self):
        for (axis,kind),canvas in self.canvases.items():
            if not canvas.winfo_exists():continue
            canvas.delete('all');w,h=canvas.winfo_width(),canvas.winfo_height()
            records=list(self.records[axis])[-150:]
            if len(records)<2 or w<100 or h<50:continue
            stamp=records[0]['ms'];times=[((d['ms']-stamp)&0xffffffff)/1000 for d in records]
            series=([d['target']/1000 for d in records],[d['position']/1000 for d in records]) if kind=='angle' else (
                [d['command'] for d in records],[d['speed']/1000 for d in records])
            lo=min(min(v) for v in series);hi=max(max(v) for v in series)
            pad=max(0.5,(hi-lo)*0.1);lo-=pad;hi+=pad
            for i in range(3):
                y=12+(h-32)*i/2;value=hi-(hi-lo)*i/2
                canvas.create_line(52,y,w-12,y,fill='#293850')
                canvas.create_text(48,y,text=f'{value:.1f}',fill='#a6b3cc',anchor='e')
            for values,color in zip(series,('#78b9ed','#c3a0ed')):
                points=[]
                for t,v in zip(times,values):points.extend((52+t/max(times[-1],0.1)*(w-64),12+(hi-v)/(hi-lo)*(h-32)))
                canvas.create_line(*points,fill=color,width=2)
            canvas.create_text(w-12,h-8,text=f'{times[-1]:.1f}s',fill='#a6b3cc',anchor='e')

    def export(self,axis):
        if not self.records[axis]:self.app.log('当前轴没有曲线数据');return
        path=filedialog.asksaveasfilename(defaultextension='.csv',initialfile=f'{NAMES[axis]}_angle.csv')
        if not path:return
        try:
            keys=('ms','state','fault','zero','home','home_status','valid','position','target','error','speed','output','command','age','dt','reached','values')
            with open(path,'w',newline='',encoding='utf-8-sig') as file:
                writer=csv.writer(file);writer.writerow(keys)
                for d in self.records[axis]:writer.writerow([json.dumps(d[k]) if k=='values' else d[k] for k in keys])
            self.app.log('云台CSV已导出；角度/速度/output为千分数，command为整数RPM，values为当时参数')
        except OSError as exc:messagebox.showerror('导出失败',str(exc))
