"""循迹界面独立于串口线程：编辑草稿、板端回读、实际状态分别显示。"""
import json
import time
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox
from protocol import setting_command, scaled_number
from track_protocol import (DEFAULT_TRACK, PARAMETERS, RULE_NAMES, STATES, ERRORS,
    validate_track, upgrade_track_draft, track_command, rule_cells, rule_masks, matched_rules, mapped_mask)

class TrackPanel:
    def __init__(self, app, tabs):
        self.app = app
        self.path = Path.home()/'.motor-control-track-console.json'
        self.applied = None
        self.last_packet = None
        self.last_gray = None
        self.received_at = 0
        self.editor = None
        self.reverse = tk.BooleanVar(value=False)
        self.confirmed = tk.BooleanVar(value=False)
        self.fields = {i:tk.StringVar(value=f'{DEFAULT_TRACK[i]/scale:g}') for i,_,scale in PARAMETERS}
        self.rules = [[tk.StringVar(value=x) for x in rule_cells(*DEFAULT_TRACK[13+2*i:15+2*i])] for i in range(5)]
        self.load()
        container = ttk.Frame(tabs)
        tabs.add(container,text='红外循迹')
        viewport = tk.Canvas(container, bg=app.bg, highlightthickness=0)
        scrollbar = ttk.Scrollbar(container, orient='vertical', command=viewport.yview)
        scrollbar.pack(side='right', fill='y')
        viewport.pack(side='left', fill='both', expand=True)
        viewport.configure(yscrollcommand=scrollbar.set)
        page = ttk.Frame(viewport,padding=8)
        page_id = viewport.create_window((0,0),window=page,anchor='nw')
        page.bind('<Configure>',lambda event:viewport.configure(scrollregion=viewport.bbox('all')))
        viewport.bind('<Configure>',lambda event:viewport.itemconfigure(page_id,width=event.width))
        self.state_text = tk.StringVar(value='尚未收到循迹反馈；需烧录配套固件')
        self.detail_text = tk.StringVar(value='直行 → 确认拐角 → 减速前移 → 转向 → 找线 → 离开拐角 → 解锁')
        self.live_text = tk.StringVar(value='物理左 → 右：等待八路黑白状态')
        self.position_text = tk.StringVar(value='黑线位置与平滑纠偏：等待新版固件反馈')
        for var in (self.state_text,self.detail_text,self.live_text,self.position_text):
            ttk.Label(page,textvariable=var).pack(anchor='w',pady=2)
        buttons=ttk.Frame(page);buttons.pack(fill='x',pady=4)
        ttk.Button(buttons,text='编辑规则与动作参数',command=self.open_editor).pack(side='left')
        ttk.Button(buttons,text='应用并启动红外循迹',command=self.start).pack(side='left',padx=6)
        ttk.Button(buttons,text='停止底盘',command=app.stop,style='Stop.TButton').pack(side='left')
        ttk.Label(page,text='下表为板端已应用的起步与拐角规则；直行纠偏和转后找线使用连续加权位置，不再编辑偏左/偏右规则。').pack(anchor='w')
        self.table=ttk.Treeview(page,columns=('rule',*[f'L{i}' for i in range(1,9)],'match'),show='headings',height=3)
        for key in self.table['columns']:
            self.table.heading(key,text={'rule':'规则','match':'实时匹配'}.get(key,key))
            self.table.column(key,width=110 if key in ('rule','match') else 65,anchor='center',stretch=True)
        for i,name in enumerate(RULE_NAMES[:3]): self.table.insert('','end',iid=str(i),values=(name,*['—']*8,'—'))
        self.table.pack(fill='both',expand=True,pady=3)
        self.applied_text=tk.StringVar(value='板端参数未回读。编辑器中的默认规则仅为示例，应用后不会自行启动。')
        ttk.Label(page,textvariable=self.applied_text,wraplength=1050).pack(anchor='w',pady=3)

    def values(self):
        values=list(DEFAULT_TRACK)
        values[0]=int(self.reverse.get()); values[1]=int(self.confirmed.get())
        for i,_,scale in PARAMETERS:
            from track_protocol import MINIMUM, MAXIMUM
            values[i]=scaled_number(self.fields[i].get(),MINIMUM[i]/scale,MAXIMUM[i]/scale,scale)
        for i,row in enumerate(self.rules): values[13+2*i:15+2*i]=rule_masks([x.get() for x in row])
        return validate_track(values)

    def set_values(self,values):
        values=validate_track(values)
        self.reverse.set(bool(values[0]));self.confirmed.set(bool(values[1]))
        for i,_,scale in PARAMETERS:self.fields[i].set(f'{values[i]/scale:g}')
        for i,row in enumerate(self.rules):
            for var,value in zip(row,rule_cells(*values[13+2*i:15+2*i])):var.set(value)

    def load(self):
        try:
            self.set_values(upgrade_track_draft(json.loads(self.path.read_text(encoding='utf-8'))))
            self.confirmed.set(False) # 新会话需核对物理左右方向，不自动沿用上次确认
        except (OSError,ValueError,TypeError):pass

    def save(self):
        try:
            self.path.write_text(json.dumps(self.values()),encoding='utf-8')
            self.app.log('循迹草稿已保存到电脑；板端配置与灰度校准仍为RAM，掉电后需重新应用')
        except (ValueError,OSError) as exc:messagebox.showerror('保存失败',str(exc),parent=self.editor)

    def apply(self):
        try:self.app.send([track_command(self.values())])
        except ValueError as exc:messagebox.showerror('循迹参数错误',str(exc),parent=self.editor)

    def start(self):
        try:
            values=self.values()
            if not values[1]:raise ValueError('请在规则编辑器逐个核对探头左右位置，并勾选确认。')
            if not self.received_at or time.monotonic()-self.received_at>2:
                raise ValueError('没有新鲜的循迹反馈，请连接配套固件。')
            if self.app.samples and self.app.samples[-1]['running']:raise ValueError('请先停止当前运行。')
            # 配置均成功ACK后才发RUN；任意一步失败会取消后续命令。
            self.app.send([setting_command([v.get() for v in self.app.inputs]),track_command(values),'RUN TRACK'])
        except ValueError as exc:messagebox.showerror('无法启动循迹',str(exc))

    def copy_applied(self):
        if self.applied is not None:self.set_values(self.applied)
        else:self.app.log('未收到板端循迹配置')

    def open_editor(self):
        if self.app.operating_mode != 'DEBUG' or self.app.mode_switch_pending: return
        if self.editor is not None and self.editor.winfo_exists():self.editor.lift();return
        self.editor=tk.Toplevel(self.app.root);self.editor.title('红外循迹 · 规则与动作参数')
        self.editor.geometry('1160x850');self.editor.configure(bg=self.app.bg)
        viewport=tk.Canvas(self.editor,bg=self.app.bg,highlightthickness=0)
        scrollbar=ttk.Scrollbar(self.editor,orient='vertical',command=viewport.yview)
        scrollbar.pack(side='right',fill='y');viewport.pack(side='left',fill='both',expand=True)
        viewport.configure(yscrollcommand=scrollbar.set)
        content=ttk.Frame(viewport,padding=12)
        content_id=viewport.create_window((0,0),window=content,anchor='nw')
        content.bind('<Configure>',lambda e:viewport.configure(scrollregion=viewport.bbox('all')))
        viewport.bind('<Configure>',lambda e:viewport.itemconfigure(content_id,width=e.width))
        ttk.Label(content,text='拐角规则与转弯流程',style='Title.TLabel').pack(anchor='w')
        ttk.Label(content,text='规则按小车前进方向的物理左→右排列。先停车，用黑线逐个遮挡确认，再应用。').pack(anchor='w',pady=4)
        mapping=ttk.Frame(content);mapping.pack(fill='x')
        ttk.Checkbutton(mapping,text='反转通道排列（L1=CH8，L8=CH1）',variable=self.reverse).pack(side='left')
        ttk.Checkbutton(mapping,text='已实测确认L1在最左、L8在最右',variable=self.confirmed).pack(side='left',padx=20)
        grid=ttk.LabelFrame(content,text='规则草稿：居中用于起步，左/右拐角必须互斥；连续纠偏由下面的加权参数控制。',padding=8)
        grid.pack(fill='x',pady=6)
        for i in range(8):ttk.Label(grid,text=f'L{i+1}',width=9,anchor='center').grid(row=0,column=i+1)
        self.preview_labels=[]
        for i,name in enumerate(RULE_NAMES[:3]):
            ttk.Label(grid,text=name,width=13).grid(row=i+1,column=0,sticky='w')
            for j,var in enumerate(self.rules[i]):
                ttk.Combobox(grid,textvariable=var,values=['黑','白','不关心'],width=7,state='readonly').grid(row=i+1,column=j+1,padx=3,pady=3)
            label=ttk.Label(grid,text='—',width=12);label.grid(row=i+1,column=9,padx=5);self.preview_labels.append(label)
        self.preview_text=tk.StringVar(value='等待灰度数据；这里只预览草稿，不控制电机。')
        ttk.Label(content,textvariable=self.preview_text).pack(anchor='w')
        for title, indexes in [('加权位置 → 纠偏角（直行和转后找线共同使用）', (30,11,26,25,27,28,29)),
                               ('拐角与动作参数（前移计数不是毫米）', (2,3,4,5,6,7,8,9,10,12,23,24))]:
            parameters=ttk.LabelFrame(content,text=title,padding=8)
            parameters.pack(fill='x',pady=6)
            for n,i in enumerate(indexes):
                label=next(label for index,label,_ in PARAMETERS if index==i)
                row,col=divmod(n,2)
                ttk.Label(parameters,text=label,width=30).grid(row=row,column=col*2,sticky='w',pady=5)
                ttk.Entry(parameters,textvariable=self.fields[i],width=10).grid(row=row,column=col*2+1,padx=(0,12))
        ttk.Label(content,text='直行按加权线位置持续纠偏；确认拐角后减速前移；转向目标=开始转向时实际航向±转角。\n'
            '到位误差连续满足设定时间后，再用新灰度帧加权找线；纠偏角经五次平滑后进入角度环。\n'
            '灵敏度K单位为°/1000位置单位：纠偏角=-符号(位置)×min(上限,K×max(|位置|-死区,0)/1000)。\n'
            '探头位置权重固定：-3500,-2500,-1500,-500,500,1500,2500,3500；不作为PID增益调节。\n'
            '黑线位置左负右正（-3500～3500，相邻探头间隔1000）；黑线左偏时纠偏角为正。\n'
            '平滑时间是最短规划时间，限速需要时自动延长；全白/全黑/多段黑线不视为居中。\n'
            '当前采用前进差速转向（可停内轮），不是两轮反向原地旋转；前移量与转弯速度需实车验证。\n'
            '循迹使用主窗口六个PID参数；直行/转弯速度使用本页数值。灰度无效、持续丢线、流程超时均停车。',
            wraplength=1090).pack(anchor='w',pady=6)
        buttons=ttk.Frame(content);buttons.pack(fill='x',pady=8)
        for label,callback in [('应用规则（不启动）',self.apply),('保存规则到电脑',self.save),
                               ('复制板端规则到草稿',self.copy_applied),('恢复示例草稿',lambda:self.set_values(DEFAULT_TRACK))]:
            ttk.Button(buttons,text=label,command=callback).pack(side='left',padx=(0,8))
        ttk.Button(buttons,text='停止底盘',command=self.app.stop,style='Stop.TButton').pack(side='right')
        self.editor_preview()

    def editor_preview(self):
        if self.editor is None or not self.editor.winfo_exists():return
        data=self.last_gray
        fresh=self.app.demo or (self.app.connected and self.app.last_rx and time.monotonic()-self.app.last_rx<1)
        if data and data['valid'] and data['calibrated'] and fresh:
            mask=mapped_mask(data['mask'],self.reverse.get())
            self.preview_text.set('草稿对应左→右：'+'  '.join('黑' if mask & 1<<i else '白' for i in range(8)))
            for row,label in zip(self.rules,self.preview_labels):
                care,black=rule_masks([v.get() for v in row])
                label.configure(text='禁用' if not care else '匹配' if mask & care == black else '未匹配')
        else:
            self.preview_text.set('灰度尚未校准、无效或通信过期；草稿匹配不可用')
            for label in self.preview_labels:label.configure(text='—')
        self.editor.after(150,self.editor_preview)

    def telemetry(self,data):
        if data.get('version')!=3:raise ValueError('循迹协议版本不匹配')
        values=validate_track(data['values'])
        self.applied=values;self.last_packet=data;self.received_at=time.monotonic()
        state=STATES[data['state']];error=ERRORS[data['error']]
        self.state_text.set(f"{'循迹运行' if data['active'] else '循迹未运行'} · {state} · 故障：{error}")
        self.detail_text.set(f"已确认拐角 {data['corners']} 次 | {'允许下次触发' if data['armed'] else '触发锁定'} | 连续满足 {data['held_ms']}ms | 本阶段前移 {data['travel']}计数 | 本段航向 {data['heading']/1000:.1f}°")
        self.live_text.set('板端物理左→右：'+'  '.join(f'L{i+1} '+('黑' if data['mask'] & 1<<i else '白') for i in range(8)) if data['valid'] else '灰度无效：请先采集黑白参考并检查接线')
        for i,name in enumerate(RULE_NAMES[:3]):
            care,black=values[13+2*i:15+2*i]
            match='—' if not data['valid'] else '禁用' if not care else '匹配' if data['matches'] & 1<<i else '未匹配'
            self.table.item(str(i),values=(name,*rule_cells(care,black),match))
        position=f"{data['line_position']:+d}" if data['line_position_valid'] else '无可信单线'
        decision='未运行（显示诊断）' if not data['active'] else '仅采集，不参与转弯决策' if data['state']==5 else '参与加权循迹纠偏' if data['state'] in (1,6,7) else '用于拐角/丢线判断'
        self.position_text.set(f"黑线位置 {position}（左负右正） | 纠偏目标 {data['correction_target']/1000:+.2f}° → 平滑输出 {data['correction']/1000:+.2f}° | "
            f"变化率 {data['correction_rate']/1000:+.2f}°/s | 加速度 {data['correction_accel']/1000:+.1f}°/s²\n"
            f"转弯到位 {data['turn_aligned_ms']}/{values[24]}ms | 规划延后 {data['replan_deferred']} 次 | 灰度：{decision}")
        self.applied_text.set(f'板端已应用：直行{values[2]} / 转弯{values[3]}计数每10ms；前移{values[4]}计数；确认{values[5]}ms；'
            f'转角{values[12]/1000:g}°；灵敏度{values[30]/1000:g}°/1000位置单位；最大纠偏±{values[11]/1000:g}°；到位{values[10]/1000:g}°持续{values[24]}ms；排列{"反转" if values[0] else "正常"} / {"已确认" if values[1] else "未确认"}。RAM配置，掉电需重发。')

    def invalidate(self):
        self.position_text.set('等待新反馈；停止/断开后不把历史纠偏当作当前值')
        self.received_at=0;self.applied=None;self.last_packet=None;self.last_gray=None
        self.state_text.set('未连接／等待新鲜循迹反馈，表格为历史值')
