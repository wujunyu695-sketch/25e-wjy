"""无线串口小车调试台。串口I/O在工作线程，Tk控件只在主线程更新。"""
import csv
import json
import math
import logging
from logging.handlers import RotatingFileHandler
import queue
import sys
import threading
import time
from collections import deque
from pathlib import Path
import tkinter as tk
from tkinter import ttk, messagebox, filedialog
import serial
from serial.tools import list_ports
from protocol import LineDecoder, setting_command, target_command, scaled_number, FIELDS, DEFAULTS, validate_telemetry
from link_health import Heartbeats
from track_ui import TrackPanel
from gimbal_ui import GimbalPanel
from settings_store import save_confirmed
from project_defaults import find_header, prepare_defaults, write_defaults


class SerialWorker(threading.Thread):
    ACK_TIMEOUT = 1.0
    TELEMETRY_TIMEOUT = 1.2
    RECOVERY_INTERVAL = 1.0
    HEARTBEAT_INTERVAL = 0.25
    HEARTBEAT_TIMEOUT = 1.2

    def __init__(self, port, baud, incoming, outgoing):
        super().__init__(daemon=True)
        self.port, self.baud = port, baud
        self.events, self.commands = incoming, outgoing

    def run(self):
        device = None
        try:
            device = serial.Serial(self.port, self.baud, timeout=0.02, write_timeout=0.2)
            device.reset_input_buffer()
            self.events.put(("connected", self.port))
            decoder, plans = LineDecoder(), deque(["STATUS"])
            pending = None
            seq, last_ping, closing = 0, 0.0, False
            last_telemetry = time.monotonic()
            heartbeats = Heartbeats(last_telemetry)
            last_control_stamp = None
            invalid_telemetry, logged_errors, last_diagnostic = 0, 0, 0.0
            stats_since, stats_bytes = last_telemetry, 0
            recovering, stop_confirmed, next_probe = False, False, 0.0
            received_bytes, timeouts = 0, 0
            reset_until = 0.0
            while True:
                blocked_commands = recovering
                # 先处理已经到达的应答，再判超时，避免线程短暂被调度延迟时误判。
                received = device.read(1024)
                received_bytes += len(received)
                for item in decoder.feed(received):
                    if item["type"] == "telemetry":
                        # 缺失/损坏字段不是固件版本证据，交给丢帧统计及正常失联保护。
                        if type(item.get("protocol")) is not int:
                            invalid_telemetry += 1
                            decoder.error_samples.append('protocol字段缺失或类型错误 ' + repr(item)[:180])
                            continue
                        if item["protocol"] != 2:
                            raise RuntimeError("固件协议版本不匹配，请烧录配套ELF")
                        try: validate_telemetry(item)
                        except ValueError as exc:
                            invalid_telemetry += 1
                            decoder.error_samples.append(str(exc) + ' ' + repr(item)[:180])
                            continue
                        if item.get("kind") == "control":
                            stamp = (item['ms'], item['sample'])
                            new_control = stamp != last_control_stamp
                            if new_control:
                                last_telemetry = time.monotonic()
                                last_control_stamp = stamp
                            # 必须先收到本轮STOP成功应答，再看到停止反馈，才解除通信锁定。
                            if recovering and stop_confirmed and new_control and item.get('running') == 0 and item.get('gimbal_active', 0) == 0 and item.get('gimbal_stopped', 1) == 1:
                                recovering = False
                                heartbeats = Heartbeats(time.monotonic())
                                plans.clear()
                                self.events.put(('link_recovered', '通信已恢复且板端反馈停车；请手动重新启动'))
                        self.events.put(("telemetry", item))
                    elif heartbeats.acknowledge(item, time.monotonic()):
                        pass  # PING有独立序号，不占普通命令的等待槽
                    elif pending and item.get("seq") == pending[0]:
                        command = pending[1]
                        elapsed_ms = (time.monotonic() - pending[2]) * 1000
                        if command != "PING":
                            self.events.put(("log", f"RX {command}: {item.get('message')}，成功={item.get('ok')}，往返{elapsed_ms:.0f}ms"))
                        if item.get("ok") and command == 'STOP' and recovering:
                            stop_confirmed = True
                        if item.get("ok") and command in ("ZERO CURRENT", "ZERO"):
                            self.events.put(("yaw_zeroed", None))
                        if item.get("ok") and command.startswith('CONFIG '):
                            self.events.put(('settings_applied', command))
                        if not item.get("ok"):
                            plans.clear()
                            if command.startswith('MODE ') or command == 'STOP':
                                self.events.put(('mode_rejected', item.get('message', '模式切换被拒绝')))
                            self.events.put(("rejected", item.get("message", "拒绝命令")))
                        elif command.startswith('MODE '):
                            self.events.put(('mode_applied', command.split(maxsplit=1)[1]))
                        elif command.startswith('BASE '):
                            self.events.put(('base_applied', command.split(maxsplit=1)[1]))
                        if item.get('ok') and command == 'RESET':
                            plans.clear()
                            reset_until = time.monotonic() + 3.0
                            last_telemetry = time.monotonic()
                            heartbeats = Heartbeats(last_telemetry)
                            self.events.put(('board_reset', '板端已确认停车，正在软件复位；等待新反馈，运动不会自动恢复'))
                        pending = None
                        if closing and command == "STOP": return
                now = time.monotonic()
                if now-stats_since >= 5.0:
                    self.events.put(('log', f'链路统计：接收{(received_bytes-stats_bytes)/(now-stats_since):.0f}字节/秒，'
                        f'PING往返{heartbeats.last_rtt_ms:.0f}ms，未匹配{heartbeats.missed}条，'
                        f'解析错误{decoder.errors}，字段错误{invalid_telemetry}'))
                    stats_since, stats_bytes = now, received_bytes
                missing = heartbeats.expire(now, self.ACK_TIMEOUT)
                if missing and not recovering:
                    self.events.put(('log', f'PING应答未匹配{missing}条（累计{heartbeats.missed}）；后续心跳继续，'
                        f'最近成功应答距今{now-heartbeats.last_ack:.2f}s，往返{heartbeats.last_rtt_ms:.0f}ms'))
                error_total = decoder.errors + invalid_telemetry
                if error_total != logged_errors and now-last_diagnostic >= 1.0:
                    self.events.put(('log', f'已丢弃异常反馈：解析错误{decoder.errors}，字段错误{invalid_telemetry}；'
                        f'样例：{list(decoder.error_samples)}'))
                    logged_errors, last_diagnostic = error_total, now
                expired = pending and now - pending[2] > self.ACK_TIMEOUT
                stale = now >= reset_until and now - last_telemetry > self.TELEMETRY_TIMEOUT
                heartbeat_stale = now >= reset_until and now - heartbeats.last_ack > self.HEARTBEAT_TIMEOUT
                if expired or ((stale or heartbeat_stale) and not recovering):
                    if closing:
                        raise RuntimeError('关闭前STOP未获应答；已停发心跳，请核对实际停车')
                    if not recovering:
                        timeouts += 1
                        reason = f'命令应答超时：{pending[1]}' if expired else ('控制遥测超时' if stale else '连续心跳无成功应答')
                        self.events.put(('link_degraded', f'{reason}；保留串口，取消后续指令并请求停车。'
                            f' 超时次数={timeouts}，控制反馈距今={now-last_telemetry:.2f}s，'
                            f'心跳成功应答距今={now-heartbeats.last_ack:.2f}s，'
                            f'接收累计={received_bytes}字节，无效帧={error_total}'))
                        recovering, stop_confirmed, next_probe = True, False, 0.0
                    # 不重发原运动指令，也不以PING延长失控时的运行时间。
                    plans.clear()
                    pending = None
                try:
                    while True:
                        action, commands = self.commands.get_nowait()
                        if now < reset_until and action not in ('stop', 'close'):
                            self.events.put(('log', 'STM32复位中，指令已取消，请等待新反馈'))
                            continue
                        if action == 'axis_stop':
                            plans.clear()
                            pending = None
                            plans.extend(commands)
                            continue
                        if action in ("stop", "close", "mode", "reset"):
                            plans.clear()
                            pending = None
                            plans.appendleft("RESET" if action == "reset" else "STOP")
                            if action == "reset": reset_until = now + 3.0
                            closing = action == "close"
                            if action == "mode" and not recovering: plans.extend(commands)
                        elif recovering or blocked_commands or now < reset_until:
                            self.events.put(('log', '通信恢复/复位中，指令已取消；确认反馈后请重新操作'))
                        elif not closing:
                            if len(plans) + len(commands) <= 16:
                                plans.extend(commands)
                            else:
                                self.events.put(("log", "命令队列已满，请等待应答"))
                except queue.Empty:
                    pass
                if not pending:
                    if recovering and not plans and now >= next_probe:
                        plans.append('STATUS' if stop_confirmed else 'STOP')
                        next_probe = now + self.RECOVERY_INTERVAL
                    if plans:
                        command = plans.popleft()
                        seq = seq % 2147483647 + 1
                        packet = f"@{seq} {command}\n".encode("ascii")
                        if device.write(packet) != len(packet):
                            raise RuntimeError("串口未完整写入命令")
                        pending = (seq, command, now)
                        self.events.put(("log", f"TX @{seq} {command}"))
                # 心跳不等待上一条ACK，也不被CONFIG/TURN等命令等待所阻塞。
                # 停车/关闭/恢复期间停止心跳，保留板端1.5秒失联停车保护。
                if not recovering and not closing and not (pending and pending[1] == 'STOP') and now-last_ping >= self.HEARTBEAT_INTERVAL:
                    seq = seq % 2147483647 + 1
                    packet = f'@{seq} PING\n'.encode('ascii')
                    if device.write(packet) != len(packet): raise RuntimeError('心跳未完整写入串口')
                    heartbeats.sent(seq, time.monotonic())
                    last_ping = now
        except Exception as exc:
            self.events.put(("error", str(exc)))
        finally:
            if device is not None: device.close()
            self.events.put(("disconnected", "连接已关闭"))


class App:
    def __init__(self, root, demo=False):
        self.root, self.demo = root, demo
        self.events, self.commands = queue.Queue(), queue.Queue()
        self.worker, self.connected, self.close_requested = None, False, False
        self.link_degraded = False
        self.connection_logger = None
        if not demo:
            try:
                self.connection_logger = logging.Logger('motor_console_connection')
                handler = RotatingFileHandler(Path.home()/'.motor-control-serial.log',
                    maxBytes=1024*1024, backupCount=2, encoding='utf-8')
                handler.setFormatter(logging.Formatter('%(asctime)s %(message)s'))
                self.connection_logger.addHandler(handler)
            except OSError: self.connection_logger = None
        self.samples, self.plot_samples = deque(maxlen=12000), deque(maxlen=200)
        self.last_rx, self.last_sample, self.missed_samples = 0, None, 0
        self.applied_values = None
        self.settings_path = Path.home() / '.motor-control-pid-console.json'
        self.bg, self.panel, self.ink, self.muted = '#101521', '#1b2333', '#e1e7f4', '#a6b3cc'
        root.title('小车 PID 调试台 · 航向 / 双轮速度 / 红外循迹 · 航向平滑时间可调版 2026-12-05' + ('（演示）' if demo else ''))
        root.geometry('1200x850')
        root.minsize(1080, 800)
        root.configure(bg=self.bg)
        style = ttk.Style()
        style.theme_use('clam')
        style.configure('.', background=self.bg, foreground=self.ink, font=('Microsoft YaHei UI', 10))
        style.configure('TButton', background='#293850', foreground=self.ink, padding=(9, 5))
        style.map('TButton', background=[('active', '#3b5072')])
        style.configure('Stop.TButton', background='#8b3d54', foreground='white')
        style.configure('TEntry', fieldbackground=self.panel, foreground=self.ink, insertcolor=self.ink)
        style.configure('TCombobox', fieldbackground=self.panel, foreground=self.ink, arrowcolor=self.ink)
        style.map('TCombobox', fieldbackground=[('readonly', self.panel)], foreground=[('readonly', self.ink)])
        style.configure('TLabelframe', bordercolor='#344058')
        style.configure('TLabelframe.Label', foreground='#b9c7e5')
        style.configure('TNotebook.Tab', background='#263249', padding=(15, 6))
        style.map('TNotebook.Tab', background=[('selected', '#43516e')])
        style.configure('Treeview', background=self.panel, fieldbackground=self.panel, foreground=self.ink, rowheight=20)
        style.configure('Treeview.Heading', background='#2b3850', foreground=self.ink)
        style.configure('Title.TLabel', font=('Microsoft YaHei UI', 17, 'bold'), foreground='#c3c5f3')
        outer = ttk.Frame(root, padding=12)
        outer.pack(fill='both', expand=True)
        ttk.Label(outer, text='航向与轮速 · PID 调试台', style='Title.TLabel').pack(anchor='w')
        ttk.Label(outer, text='角度环纠正车头方向，速度环控制两轮转速 · 目标0°保持归零方向 · 速度单位：计数/10ms').pack(anchor='w', pady=(2, 7))
        connection = ttk.Frame(outer)
        connection.pack(fill='x')
        self.port, self.baud = tk.StringVar(), tk.StringVar(value='115200')
        ttk.Label(connection, text='蓝牙 COM').pack(side='left')
        self.port_box = ttk.Combobox(connection, textvariable=self.port, width=13)
        self.port_box.pack(side='left', padx=6)
        ttk.Button(connection, text='刷新', command=self.refresh_ports).pack(side='left')
        ttk.Combobox(connection, textvariable=self.baud, values=['9600', '57600', '115200'], width=8, state='readonly').pack(side='left', padx=6)
        self.connect_button = ttk.Button(connection, text='连接', command=self.toggle_connect)
        self.connect_button.pack(side='left')
        ttk.Button(connection,text='STM32 软件复位',command=self.reset_board).pack(side='left',padx=6)
        self.status = tk.StringVar(value='未连接 · 上电停车，等待稳定姿态归零')
        ttk.Label(connection, textvariable=self.status).pack(side='left', padx=12)

        self.mode_tabs = ttk.Notebook(outer)
        self.mode_tabs.pack(fill='both', expand=True)
        self.debug_page = ttk.Frame(self.mode_tabs, padding=8)
        self.application_page = ttk.Frame(self.mode_tabs, padding=12)
        self.mode_tabs.add(self.debug_page, text='调试 / 标定模式')
        self.mode_tabs.add(self.application_page, text='实际应用模式')
        self.operating_mode = 'DEBUG'
        self.mode_switch_pending = None
        self.mode_tabs.bind('<<NotebookTabChanged>>', self.mode_tab_changed)

        parameters = ttk.LabelFrame(self.debug_page, text='调试 / 标定 · PID与循迹参数配置、传感器校准及低速测试', padding=8)
        parameters.pack(fill='x', pady=8)
        self.inputs = [tk.StringVar(value=v) for v in DEFAULTS]
        labels = ['基础速度', '目标航向 (°)', '角度 Kp', '角度 Ki', '角度 Kd', '右轮 Kp', '右轮 Ki', '右轮 Kd', '左轮 Kp', '左轮 Ki', '左轮 Kd']
        for i, label in enumerate(labels):
            row, col = divmod(i, 4)
            ttk.Label(parameters, text=label).grid(row=row, column=col*2, padx=(3, 5), pady=4, sticky='w')
            ttk.Entry(parameters, textvariable=self.inputs[i], width=11).grid(row=row, column=col*2+1, padx=(0, 15))
        actions = ttk.Frame(parameters)
        actions.grid(row=3, column=0, columnspan=8, sticky='w', pady=5)
        for label, callback, style_name in [
            ('应用参数', self.apply_settings, 'TButton'),
            ('启动直线行驶（双环）', lambda: self.apply_settings('HOLD'), 'TButton'),
            ('停止全部电机', self.stop, 'Stop.TButton'),
            ('保存草稿到电脑', self.save_settings, 'TButton'),
            ('复制板端参数到输入框', self.copy_applied, 'TButton')]:
            ttk.Button(actions, text=label, command=callback, style=style_name).pack(side='left', padx=(0, 6))
        targets = ttk.Frame(parameters)
        targets.grid(row=4, column=0, columnspan=8, sticky='w', pady=3)
        ttk.Button(targets, text='只应用目标航向', command=self.apply_target).pack(side='left')
        ttk.Button(targets, text='当前航向 +90° 左转', command=lambda: self.send(['TURN 90000'])).pack(side='left', padx=6)
        ttk.Button(targets, text='当前航向 −90° 右转', command=lambda: self.send(['TURN -90000'])).pack(side='left')
        ttk.Button(targets, text='稳定采样归零', command=lambda: self.send(['ZERO'])).pack(side='left', padx=6)
        ttk.Button(targets, text='当前方向设为 yaw 零点', command=lambda: self.send(['ZERO CURRENT'])).pack(side='left')
        turn_row = ttk.Frame(parameters)
        turn_row.grid(row=7, column=0, columnspan=8, sticky='w', pady=4)
        ttk.Label(turn_row, text='90°航向平滑时间（秒，0.01~3）：').pack(side='left')
        self.turn_time_input = tk.StringVar(value='0.1')
        ttk.Entry(turn_row, textvariable=self.turn_time_input, width=7).pack(side='left')
        ttk.Button(turn_row, text='停车后应用时间', command=self.apply_turn_time).pack(side='left', padx=6)
        self.turn_time_feedback = tk.StringVar(value='板端时间：等待反馈；重启恢复0.1秒')
        ttk.Label(turn_row, textvariable=self.turn_time_feedback).pack(side='left')
        self.applied_text = tk.StringVar(value='板端已应用参数：等待反馈；输入框数值尚未代表已经生效')
        ttk.Label(parameters, textvariable=self.applied_text).grid(row=5, column=0, columnspan=8, sticky='w', pady=(4, 0))
        defaults_row = ttk.Frame(parameters)
        defaults_row.grid(row=6, column=0, columnspan=8, sticky='w', pady=(5, 0))
        ttk.Button(defaults_row, text='写入工程默认 PID', command=self.project_defaults).pack(side='left')
        ttk.Label(defaults_row, text='保存输入框中的基础速度和九个增益到源码；重新编译、烧录后成为上电默认值').pack(side='left', padx=8)
        self.feedback = tk.StringVar(value='上电保持停止 · 初始PID参数尚未实车整定 · PWM限幅由板端固件设置')
        ttk.Label(self.debug_page, textvariable=self.feedback).pack(anchor='w', pady=(0, 4))
        self.diagnostics = tk.StringVar(value='等待方向归一化反馈、航向零点和采样状态')
        ttk.Label(self.debug_page, textvariable=self.diagnostics).pack(anchor='w', pady=(0, 6))

        tabs = ttk.Notebook(self.debug_page)
        tabs.pack(fill='both', expand=True)
        self.canvases = {}
        plots = [('wheels', '左右轮当前速度', '蓝色=右轮实际，紫色=左轮实际 (计数/10ms)'), ('yaw', '航向角', '目标 / 实际 (°)'), ('right', '右轮速度', '目标 / 实际 (计数/10ms)'),
                 ('left', '左轮速度', '目标 / 实际 (计数/10ms)'), ('pwm', 'PWM 输出', '右轮 / 左轮 (%)'),
                 ('delta', '纠偏量', 'Δv (计数/10ms)')]
        for key, title, legend in plots:
            page = ttk.Frame(tabs, padding=8)
            tabs.add(page, text=title)
            colors = '' if key == 'wheels' else '  |  蓝色=目标/右轮，紫色=实际/左轮'
            ttk.Label(page, text=legend + colors + '  |  横轴：板端时间(s)').pack(anchor='w')
            if key == 'wheels':
                self.wheel_speed_text = tk.StringVar(value='右轮实际 —    左轮实际 —    差值（右−左）—')
                ttk.Label(page, textvariable=self.wheel_speed_text).pack(anchor='w', pady=3)
            canvas = tk.Canvas(page, bg='#141d2c', highlightthickness=0, height=180)
            canvas.pack(fill='both', expand=True, pady=5)
            self.canvases[key] = canvas
            canvas.bind('<Configure>', lambda event: self.draw_plots())
            ttk.Label(page, text='10Hz遥测取最新100Hz速度样本；曲线不是完整控制记录。显示饱和时先降低基础速度，不能据此断言PID失效。').pack(side='bottom', before=canvas, anchor='w')
        gray = ttk.Frame(tabs, padding=8)
        tabs.add(gray, text='八路灰度')
        controls = ttk.Frame(gray)
        controls.pack(fill='x', pady=(0, 6))
        ttk.Button(controls, text='采集黑色参考', command=lambda: self.send(['CAL BLACK'])).pack(side='left')
        ttk.Button(controls, text='采集白色参考', command=lambda: self.send(['CAL WHITE'])).pack(side='left', padx=6)
        self.gray_status = tk.StringVar(value='停车后采集 · 当前仅RAM保存')
        ttk.Label(controls, textvariable=self.gray_status).pack(side='left', padx=6)
        self.gray_table = ttk.Treeview(gray, columns=('ch','raw','black','white','span','norm','color'), show='headings', height=8)
        for key, label in zip(self.gray_table['columns'], ['通道','实时ADC','黑色参考','白色参考','差值绝对值','归一化','识别状态']):
            self.gray_table.heading(key, text=label)
            self.gray_table.column(key, width=115, anchor='center')
        for i in range(8): self.gray_table.insert('', 'end', iid=str(i), values=(f'CH{i+1}', '—','—','—','—','—','无效'))
        self.gray_table.pack(fill='both', expand=True)
        self.track_panel = TrackPanel(self, tabs)
        self.gimbal_panel = GimbalPanel(self, tabs)
        # 实际应用页只保留基础速度、循迹启动和停车；PID/灰度/规则编辑留在调试页。
        ttk.Label(self.application_page, text='实际运行', style='Title.TLabel').pack(anchor='w')
        ttk.Label(self.application_page,
            text='切换模式前板端会先停车。此页不开放 PID、灰度校准或循迹规则编辑；这些配置请在调试/标定页完成并收到板端确认。',
            wraplength=900).pack(anchor='w', pady=(4,12))
        self.application_mode_text = tk.StringVar(value='板端模式：等待连接反馈')
        ttk.Label(self.application_page, textvariable=self.application_mode_text).pack(anchor='w', pady=4)
        app_controls = ttk.LabelFrame(self.application_page, text='运行控制', padding=12)
        app_controls.pack(fill='x', anchor='n')
        ttk.Label(app_controls, text='待应用基础速度（计数 / 10 ms）').grid(row=0,column=0,sticky='w',padx=5,pady=6)
        self.app_base_speed = tk.StringVar(value='100')
        ttk.Entry(app_controls,textvariable=self.app_base_speed,width=12).grid(row=0,column=1,padx=6)
        ttk.Button(app_controls,text='应用基础速度（停车时）',command=self.apply_app_base_speed).grid(row=0,column=2,padx=6)
        runtime_buttons=ttk.Frame(app_controls);runtime_buttons.grid(row=1,column=0,columnspan=3,sticky='w',pady=10)
        ttk.Button(runtime_buttons,text='启动红外循迹',command=self.start_application_track).pack(side='left',padx=(0,8))
        ttk.Button(runtime_buttons,text='停止底盘',command=self.stop,style='Stop.TButton').pack(side='left')
        ttk.Label(self.application_page,textvariable=self.feedback,wraplength=1050).pack(anchor='w',pady=12)
        ttk.Label(self.application_page,textvariable=self.diagnostics,wraplength=1050).pack(anchor='w',pady=4)
        for variable in (self.track_panel.state_text, self.track_panel.live_text, self.track_panel.position_text):
            ttk.Label(self.application_page,textvariable=variable,wraplength=1050).pack(anchor='w',pady=6)
        ttk.Label(self.application_page,textvariable=self.track_panel.applied_text,wraplength=1050).pack(anchor='w',pady=6)
        ttk.Label(self.application_page,text='本页启动沿用板端已确认的PID、规则与校准；基础速度修改需停车且不低于转弯速度。\n参数目前保存在RAM，掉电后需重新校准/应用；实际应用模式仍保留蓝牙失联停车。',wraplength=1050).pack(anchor='w',pady=12)
        # 命令日志始终可见，便于区分板端拒绝、未连接与操作成功。
        log_frame = ttk.LabelFrame(outer, text='命令与板端应答', padding=5)
        log_frame.pack(side='bottom', before=self.mode_tabs, fill='x', pady=(6, 0))
        self.log_widget = tk.Text(log_frame, height=3, state='disabled', font=('Consolas', 9), bg=self.panel, fg=self.ink)
        self.log_widget.pack(fill='x')
        entry_row = ttk.Frame(log_frame)
        self.manual_row = entry_row
        entry_row.pack(fill='x', pady=(4, 0))
        self.manual = tk.StringVar(value='STATUS')
        ttk.Entry(entry_row, textvariable=self.manual).pack(side='left', fill='x', expand=True)
        ttk.Button(entry_row, text='发送命令', command=lambda: self.send([self.manual.get()])).pack(side='left', padx=6)
        ttk.Button(entry_row, text='导出曲线 CSV', command=self.export_csv).pack(side='left')
        self.load_settings()
        self.refresh_ports()
        root.protocol('WM_DELETE_WINDOW', self.close)
        root.after(50, self.poll)
        if demo:
            self.status.set('演示数据 · 未连接硬件，不发送命令')
            root.after(100, self.demo_tick)

    def log(self, text):
        if self.connection_logger: self.connection_logger.warning(text)
        self.log_widget.configure(state='normal')
        self.log_widget.insert('end', time.strftime('%H:%M:%S ') + text + '\n')
        if int(self.log_widget.index('end-1c').split('.')[0]) > 400: self.log_widget.delete('1.0', '101.0')
        self.log_widget.see('end')
        self.log_widget.configure(state='disabled')

    def update_mode_view(self):
        application = self.operating_mode == 'APP'
        if application: self.manual_row.pack_forget()
        else: self.manual_row.pack(fill='x',pady=(4,0))
        self.mode_tabs.select(1 if application else 0)

    def refresh_ports(self):
        self.port_box['values'] = [p.device for p in list_ports.comports()]

    def mode_tab_changed(self, _event=None):
        target = 'APP' if self.mode_tabs.index('current') == 1 else 'DEBUG'
        if target == self.operating_mode or self.mode_switch_pending:
            if self.mode_switch_pending: self.mode_tabs.select(1 if self.mode_switch_pending == 'APP' else 0)
            return
        if self.demo:
            self.operating_mode = target
            self.update_mode_view()
            self.application_mode_text.set('演示模式：未连接硬件')
            return
        if not self.connected or self.link_degraded:
            self.mode_tabs.select(0 if self.operating_mode == 'DEBUG' else 1)
            return
        self.mode_switch_pending = target
        if self.track_panel.editor is not None and self.track_panel.editor.winfo_exists():
            self.track_panel.editor.destroy()
        self.application_mode_text.set('正在停车并等待板端模式确认…')
        self.commands.put(('mode', ['MODE ' + target]))

    def apply_app_base_speed(self):
        try:
            speed = scaled_number(self.app_base_speed.get(), 1, 500, 1)
        except ValueError as exc:
            messagebox.showerror('基础速度错误', str(exc)); return
        self.send([f'BASE {speed}'])

    def start_application_track(self):
        if self.operating_mode != 'APP' or self.mode_switch_pending:
            messagebox.showinfo('尚未就绪', '请先等待板端确认实际应用模式。'); return
        if not self.track_panel.last_packet or time.monotonic()-self.track_panel.received_at > 2:
            messagebox.showerror('循迹状态不可用', '尚未收到新鲜的板端循迹反馈。'); return
        values, gray = self.track_panel.applied, self.track_panel.last_gray
        if not values or not values[1] or not gray or not gray.get('valid') or not gray.get('calibrated'):
            messagebox.showerror('循迹未就绪', '请先在调试模式确认探头顺序、完成黑白校准并应用循迹参数。'); return
        self.send(['RUN TRACK'])

    def toggle_connect(self):
        if self.demo: return
        if self.worker and self.worker.is_alive():
            self.commands.put(('close', []))
            self.status.set('正在发送停止并断开…')
            return
        if not self.port.get().strip():
            messagebox.showinfo('选择串口', '请先配对蓝牙，选择Windows提供的COM串口。')
            return
        self.commands = queue.Queue()
        self.samples.clear(); self.plot_samples.clear()
        self.last_sample, self.last_rx, self.applied_values = None, 0, None
        self.link_degraded = False
        self.track_panel.invalidate()
        self.gimbal_panel.invalidate()
        self.applied_text.set('等待当前板端参数，历史参数已失效')
        self.worker = SerialWorker(self.port.get().strip(), int(self.baud.get()), self.events, self.commands)
        self.worker.start()
        self.status.set('正在连接…')

    def send(self, commands):
        if self.mode_switch_pending and commands != ['STOP']:
            self.log('正在切换模式，请等待板端确认'); return
        if not self.connected:
            self.log('未连接设备，命令未发送')
            return
        for text in commands:
            if not text or len(text) > 290 or any(ord(c) < 32 or ord(c) > 126 for c in text):
                self.log('命令需为290字符以内的单行ASCII文本')
                return
        if commands == ['RESET']: self.reset_board()
        elif commands == ['STOP']: self.stop()
        elif len(commands) == 1 and commands[0] in ('GIMBAL 0 STOP', 'GIMBAL 1 STOP'):
            self.commands.put(('axis_stop', commands))
        else: self.commands.put(('send', commands))

    def reset_board(self):
        if not self.connected:
            self.log('未连接，无法执行STM32复位');return
        if not messagebox.askyesno('STM32 软件复位', '先停止底盘与云台，确认停止后复位STM32。\nRAM中的PID和黑白校准将丢失；复位后保持停车。\n是否执行？'):
            return
        self.mode_switch_pending = None
        self.commands.put(('reset', []))
        self.log('已请求复位；若云台停止应答缺失，板端会拒绝复位')

    def stop(self):
        self.mode_switch_pending = None
        if self.connected: self.commands.put(('stop', []))
        else: self.log('未连接，无法确认停车')

    def apply_settings(self, run=None):
        try: command = setting_command([v.get() for v in self.inputs])
        except ValueError as exc:
            messagebox.showerror('参数错误', str(exc)); return
        self.send([command, f'RUN {run}'] if run else [command])

    def apply_turn_time(self):
        try:
            seconds = float(self.turn_time_input.get())
            if not 0.01 <= seconds <= 3.0:
                raise ValueError()
        except ValueError:
            self.log('航向平滑时间必须为0.01~3秒')
            return
        self.send([f'TURN_TIME {round(seconds * 1000)}'])

    def apply_target(self):
        try: command = target_command(self.inputs[1].get())
        except ValueError as exc:
            messagebox.showerror('目标错误', str(exc)); return
        self.send([command])

    def copy_applied(self):
        if self.applied_values is None: self.log('尚未收到板端参数'); return
        for i, value in enumerate(self.applied_values): self.inputs[i].set(f'{value/(1 if i == 0 else 1000):g}')

    def save_settings(self):
        try:
            values = [v.get() for v in self.inputs]
            setting_command(values)
            self.settings_path.write_text(json.dumps(dict(zip(FIELDS, values))), encoding='utf-8')
            self.log('输入参数已存到电脑；不会自动应用或启动，板端仍为RAM参数')
        except (ValueError, OSError) as exc: messagebox.showerror('保存失败', str(exc))

    def load_settings(self):
        try:
            data = json.loads(self.settings_path.read_text(encoding='utf-8'))
            values = [data.get(key, data.get({'lkp':'skp','lki':'ski','lkd':'skd'}.get(key,key))) for key in FIELDS]
            setting_command(values)
            for var, value in zip(self.inputs, values): var.set(value)
        except (OSError, ValueError, KeyError, TypeError): pass

    def project_defaults(self):
        path = find_header(sys.executable if getattr(sys, 'frozen', False) else __file__)
        if path is None:
            selected = filedialog.askopenfilename(title='选择工程 application/Chassis/chassis_control.h',
                filetypes=[('工程头文件', '*.h')])
            if not selected: return
            path = Path(selected)
        try:
            original, updated, changes = prepare_defaults(path, [v.get() for v in self.inputs])
        except (ValueError, OSError, UnicodeError) as exc:
            messagebox.showerror('无法生成预览', str(exc)); return
        window = tk.Toplevel(self.root)
        window.title('写入工程默认 PID · 参数预览')
        window.geometry('850x470')
        window.configure(bg=self.bg)
        frame = ttk.Frame(window, padding=15)
        frame.pack(fill='both', expand=True)
        ttk.Label(frame, text=str(path), wraplength=800).pack(anchor='w')
        ttk.Label(frame, text='取自当前输入框；不包含目标航向。保存后需要重新编译和烧录。').pack(anchor='w', pady=8)
        table = ttk.Treeview(frame, columns=('macro','old','new'), show='headings', height=7)
        for column, title, width in [('macro','工程宏',390),('old','原默认值',160),('new','待写入',160)]:
            table.heading(column, text=title); table.column(column, width=width, anchor='w')
        for row in changes: table.insert('', 'end', values=row)
        table.pack(fill='x')
        result = tk.StringVar(value='保存时自动备份原头文件；当前板端运行参数不会改变。')
        ttk.Label(frame, textvariable=result, wraplength=800).pack(anchor='w', pady=12)
        def commit():
            try: backup = write_defaults(path, original, updated)
            except (OSError, ValueError) as exc:
                messagebox.showerror('写入失败', str(exc), parent=window); return
            button.configure(state='disabled')
            result.set(f'已写入源码，待重新编译、烧录。备份：{backup}')
            self.log(f'已更新工程默认PID：{path}；现有ELF未改变，需要重新编译、烧录')
        button = ttk.Button(frame, text='保存以上七项到源码', command=commit)
        button.pack(anchor='w')

    def telemetry(self, data):
        validate_telemetry(data)  # 在修改任何显示状态/历史记录之前验证
        kind = data['kind']
        if kind == 'gimbal':
            self.gimbal_panel.telemetry(data)
            return
        if kind == 'track':
            self.track_panel.telemetry(data)
            return
        if kind == 'settings':
            duration = data.get('turn_time_ms')
            self.turn_time_feedback.set(f'板端已应用：{duration/1000:g}秒（重启恢复默认值）' if duration is not None else '旧固件未反馈时间，请烧录新版')
            values = data['values']
            if len(values) != 11: raise ValueError('参数长度错误')
            self.applied_values = values
            self.applied_text.set(f'板端已应用：基础 {values[0]} | 目标 {values[1]/1000:g}° | 角度 P/I/D '+
                                  '/'.join(f'{v/1000:g}' for v in values[2:5])+' | 右轮 P/I/D '+
                                  '/'.join(f'{v/1000:g}' for v in values[5:8])+' | 左轮 P/I/D '+'/'.join(f'{v/1000:g}' for v in values[8:11]))
            return
        if kind == 'gray':
            if any(len(data[k]) != 8 for k in ('raw','norm','black','white')): raise ValueError('灰度长度错误')
            valid = data['valid'] and data['calibrated']
            self.track_panel.last_gray = data
            self.gray_status.set(f"黑{'已采集' if data['black_captured'] else '未采集'} / 白{'已采集' if data['white_captured'] else '未采集'} / {'有效' if valid else '无效'} · RAM")
            capture_state = data.get('capture_state', 0)
            labels = {1:'正在采黑：全部探头置于黑面并保持不动',2:'正在采白：全部探头置于白面并保持不动',
                      3:'本次采集成功',4:'失败：采样波动过大，请重新采集',5:'失败：ADC异常或采集超时',6:'失败：黑白对比不足，请重新采集两种颜色',7:'失败：白参考不大于黑参考，禁止反向校准；检查采集对应面、原始值及传感器状态'}
            if capture_state in labels:
                bad = [str(i+1) for i in range(8) if data.get('capture_bad_mask',0) & (1<<i)]
                self.gray_status.set(self.gray_status.get() + ' · ' + labels[capture_state] +
                    ((' · 异常CH '+','.join(bad)) if bad else ''))
            for i in range(8):
                black = data['black'][i] if data['black_captured'] else '—'
                white = data['white'][i] if data['white_captured'] else '—'
                span = white-black if isinstance(black, int) and isinstance(white, int) else '—'
                color = ('黑' if data['mask'] & (1 << i) else '白') if valid else '无效'
                self.gray_table.item(str(i), values=(f'CH{i+1}', data['raw'][i], black, white, span, data['norm'][i] if valid else '—', color))
            return
        if kind != 'control': raise ValueError('未知遥测类型')
        if any(len(data[k]) != 2 for k in ('encoder','speed','target','pwm')): raise ValueError('轮速字段错误')
        self.last_rx = time.monotonic()
        reported_mode = 'APP' if data['remote_mode'] else 'DEBUG'
        if self.mode_switch_pending is None:
            self.operating_mode = reported_mode
            self.update_mode_view()
            self.application_mode_text.set('板端模式：' + ('实际应用' if reported_mode == 'APP' else '调试 / 标定'))
        if self.last_sample is not None and data['sample'] < self.last_sample:
            self.plot_samples.clear()
            self.log('板端样本编号重新开始，曲线窗口已清空')
        self.last_sample = data['sample']
        # 参数快照随样本导出，便于区分不同轮次；不把“当前参数”套到历史数据上。
        data = dict(data)
        data['settings_snapshot'] = list(self.applied_values) if self.applied_values is not None else None
        track = self.track_panel.last_packet
        data['track_snapshot'] = dict(track) if track and time.monotonic()-self.track_panel.received_at < 1 else None
        self.samples.append(data); self.plot_samples.append(data)
        mode = '角度环＋速度环'
        fault = {0:'无',1:'姿态过期',2:'控制采样异常',3:'输出失败',4:'通信失联',5:'循迹故障（看循迹页）'}.get(data['fault'],'未知')
        self.wheel_speed_text.set(f"右轮实际 {data['speed'][0]/1000:.1f}    左轮实际 {data['speed'][1]/1000:.1f}    差值（右−左）{(data['speed'][0]-data['speed'][1])/1000:+.1f}  计数/10ms")
        self.feedback.set(f"{'运行' if data['running'] else '停止'} / {mode} | 航向 {data['yaw']/1000:.2f}° → {data['target_yaw']/1000:.2f}° | Δv {data['delta']/1000:.1f} | PWM右 {data['pwm'][0]/10:.1f}% 左 {data['pwm'][1]/10:.1f}% | 故障：{fault}")
        self.diagnostics.set(f"零点{'就绪' if data['zero'] else '等待稳定'} | IMU {'有效' if data['imu_valid'] else '无效'} / {data['imu_age']}ms | 原始编码器 右{data['encoder'][0]} 左{data['encoder'][1]} | dt {data['dt']}ms | 饱和[角/右/左] {data['sat']} | I[角/右/左] " + '/'.join(f'{v/1000:.1f}' for v in data['integral']))
        if not self.demo and not self.link_degraded:
            self.status.set('通信正常 · 协议v2' + (' · 心跳曾超时' if data['timeout'] else ''))
        self.draw_plots()

    def draw_plots(self):
        if not self.plot_samples: return
        records = list(self.plot_samples)
        first = records[0]['ms']
        seconds = [((d['ms']-first) & 0xffffffff)/1000 for d in records]
        span_t = max(1, seconds[-1])
        for name, canvas in self.canvases.items():
            if not canvas.winfo_ismapped(): continue
            canvas.delete('all')
            w, h = max(200,canvas.winfo_width()), max(120,canvas.winfo_height())
            series = []
            for d in records:
                if name == 'wheels': pair = (d['speed'][0]/1000, d['speed'][1]/1000)
                elif name == 'yaw': pair = (d['target_yaw']/1000, d['yaw']/1000)
                elif name in ('right','left'):
                    i = 0 if name == 'right' else 1
                    pair = (d['target'][i]/1000, d['speed'][i]/1000)
                elif name == 'pwm': pair = (d['pwm'][0]/10, d['pwm'][1]/10)
                else: pair = (d['delta']/1000,)
                series.append(pair)
            low = min(0, min(min(v) for v in series)); high = max(1, max(max(v) for v in series))
            padding = max(1, (high-low)*.1); low -= padding; high += padding
            for j in range(5):
                y = 20+(h-55)*j/4
                canvas.create_line(65,y,w-15,y,fill='#2b364b')
                canvas.create_text(58,y,text=f'{high-(high-low)*j/4:.1f}',anchor='e',fill=self.muted)
            for j in range(5):
                x = 65+(w-80)*j/4
                canvas.create_text(x,h-16,text=f'{seconds[-1]-span_t+span_t*j/4:.1f}',fill=self.muted)
            for channel, color in enumerate(('#74b7e8','#ba9cdb')[:len(series[0])]):
                points=[]
                for t, pair in zip(seconds,series):
                    points.extend((65+(w-80)*t/span_t,20+(h-55)*(high-pair[channel])/(high-low)))
                if len(points)>=4: canvas.create_line(*points,fill=color,width=2)
            canvas.create_text(w-15,8,text='演示数据' if self.demo else '板端遥测',anchor='ne',fill=self.muted)

    def export_csv(self):
        path = filedialog.asksaveasfilename(defaultextension='.csv', filetypes=[('CSV','*.csv')])
        if not path: return
        try:
            with open(path,'w',newline='',encoding='utf-8-sig') as stream:
                writer=csv.writer(stream)
                writer.writerow(['ms','sample','running','mode','yaw_deg','target_deg','delta_count10ms','base_count10ms','right_target','left_target','right_actual','left_actual','right_pwm_percent','left_pwm_percent','raw_right','raw_left','fault','imu_age_ms',
                    'angle_kp','angle_ki','angle_kd','right_speed_kp','right_speed_ki','right_speed_kd','left_speed_kp','left_speed_ki','left_speed_kd','angle_integral','right_integral','left_integral','track_state','track_mask','track_corners','track_error','track_settings','line_position','line_position_valid','correction_target_deg','correction_deg','correction_rate_deg_s','correction_accel_deg_s2','turn_aligned_ms','track_replan_deferred'])
                for d in self.samples:
                    settings=d.get('settings_snapshot')
                    track=d.get('track_snapshot') or {}
                    writer.writerow([d['ms'],d['sample'],d['running'],d['mode'],d['yaw']/1000,d['target_yaw']/1000,d['delta']/1000,d['base']/1000,*[v/1000 for v in d['target']],*[v/1000 for v in d['speed']],*[v/10 for v in d['pwm']],*d['encoder'],d['fault'],d['imu_age'],
                        *([v/1000 for v in settings[2:]] if settings else ['']*9),*[v/1000 for v in d['integral']],
                        track.get('state',''),track.get('mask',''),track.get('corners',''),track.get('error',''),json.dumps(track.get('values',[])),track.get('line_position',''),track.get('line_position_valid',''),
                        *[track[k]/1000 if k in track else '' for k in ('correction_target','correction','correction_rate','correction_accel')],
                        track.get('turn_aligned_ms',''),track.get('replan_deferred','')])
            self.log('曲线CSV已导出')
        except OSError as exc: messagebox.showerror('导出失败',str(exc))

    def poll(self):
        try:
            while True:
                kind,value=self.events.get_nowait()
                if kind=='connected':
                    self.connected=True; self.connect_button.configure(text='断开'); self.log('串口已打开，等待协议v2反馈 · 2026-12-05航向平滑时间可调版')
                elif kind=='disconnected':
                    self.mode_switch_pending=None
                    self.connected=False; self.connect_button.configure(text='连接'); self.status.set('已断开 · 显示历史缓存')
                    self.track_panel.invalidate()
                    self.gimbal_panel.invalidate()
                    if self.close_requested: self.root.destroy(); return
                elif kind=='mode_applied':
                    self.operating_mode=value
                    self.mode_switch_pending=None
                    self.update_mode_view()
                    self.application_mode_text.set('板端已确认：' + ('实际应用' if value == 'APP' else '调试 / 标定'))
                    self.log(self.application_mode_text.get())
                elif kind=='mode_rejected':
                    self.mode_switch_pending=None
                    self.mode_tabs.select(0 if self.operating_mode == 'DEBUG' else 1)
                    self.application_mode_text.set(f'模式切换失败：{value}')
                elif kind=='base_applied':
                    self.app_base_speed.set(value)
                    self.inputs[0].set(value)
                    self.log(f'基础速度 {value} 已获板端确认（RAM）')
                elif kind=='board_reset':
                    self.applied_values = None
                    self.gimbal_panel.invalidate()
                    self.track_panel.invalidate()
                    self.plot_samples.clear()
                    self.applied_text.set('STM32复位中，等待新参数；输入草稿未自动下发')
                    self.log(value)
                elif kind=='yaw_zeroed':
                    self.inputs[1].set('0')
                    self.plot_samples.clear()  # 坐标系改变后开始新的曲线窗口
                    self.log('目标输入已同步为0°；不会自动启动')
                elif kind=='link_degraded':
                    self.mode_switch_pending=None
                    self.link_degraded=True
                    self.status.set('通信延迟 · 串口保持打开，正在请求停车／恢复')
                    self.track_panel.invalidate()
                    self.gimbal_panel.invalidate()
                    self.log(value)
                elif kind=='link_recovered':
                    self.link_degraded=False
                    self.status.set('通信已恢复 · 已停车，需手动重新启动')
                    self.log(value)
                elif kind=='settings_applied':
                    try:
                        save_confirmed(self.settings_path,value)
                        self.log('板端已确认PID参数，已自动保存到电脑及历史记录；板端掉电后需重新应用')
                    except (OSError,ValueError) as exc:
                        self.log(f'PID已在板端生效，但电脑自动保存失败：{exc}')
                elif kind=='telemetry':
                    try: self.telemetry(value)
                    except (KeyError,TypeError,ValueError,OverflowError) as exc: self.log(f'无效遥测：{exc}')
                else: self.log(f'{kind}: {value}')
        except queue.Empty: pass
        if self.connected and not self.link_degraded and self.last_rx and time.monotonic()-self.last_rx>1:
            self.status.set('控制遥测过期 · 显示历史值')
        self.root.after(50,self.poll)

    def close(self):
        if self.worker and self.worker.is_alive():
            self.close_requested=True; self.commands.put(('close',[])); self.status.set('正在停止并关闭…')
        else: self.root.destroy()

    def demo_tick(self):
        t=time.monotonic()
        yaw=3*math.sin(t*.5)
        self.telemetry({'type':'telemetry','protocol':2,'kind':'control','ms':int(t*1000),'sample':int(t*100),
            'running':1,'mode':1,'remote_mode':int(self.operating_mode == 'APP'),'fault':0,'timeout':0,'zero':1,'imu_valid':1,'imu_age':20,'yaw':int(yaw*1000),
            'target_yaw':0,'error':int(-yaw*1000),'delta':int(yaw*2000),'base':800000,'ramp':800000,
            'encoder':[int(795+8*math.sin(t)),int(-798-8*math.cos(t))],
            'speed':[int((795+8*math.sin(t))*1000),int((798+8*math.cos(t))*1000)],
            'target':[int((800-yaw*2)*1000),int((800+yaw*2)*1000)],'pwm':[270,265],'sat':[0,0,0],
            'integral':[0,240000,245000],'dt':10})
        self.telemetry({'kind':'settings','values':[800,0,2000,0,0,200,600,0,200,600,0]})
        self.telemetry({'kind':'gray','valid':1,'calibrated':1,'black_captured':1,'white_captured':1,
            'raw':[2400,2350,2300,400,420,2300,2400,2380],'norm':[950,930,910,20,30,940,970,950],
            'black':[400]*8,'white':[2400]*8,'mask':24})
        from track_protocol import DEFAULT_TRACK
        self.telemetry({'kind':'track','version':3,'ms':int(t*1000),'active':0,'state':0,'error':0,
            'valid':1,'mask':24,'matches':1,'armed':0,'held_ms':0,'corners':0,'heading':0,'travel':0,'line_position':0,'line_position_valid':1,'correction_target':0,
            'correction':0,'correction_rate':0,'correction_accel':0,'turn_aligned_ms':0,'replan_deferred':0,'values':DEFAULT_TRACK})
        self.root.after(100,self.demo_tick)


if __name__=='__main__':
    root=tk.Tk()
    app=App(root,demo='--demo' in sys.argv)
    root.mainloop()
