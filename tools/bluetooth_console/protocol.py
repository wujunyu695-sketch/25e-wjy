"""协议v2：PID参数使用千分数传输，板端统一校验后原子应用。"""
import json
from collections import deque
from decimal import Decimal, InvalidOperation

FIELDS = ("base", "yaw", "akp", "aki", "akd", "skp", "ski", "skd", "lkp", "lki", "lkd")
DEFAULTS = ('350', '0', '1.5', '0', '0.8', '0.5', '2.2', '0', '0.85', '2.6', '0')
LIMITS = ((0, 2000), (-36000, 36000), (0, 100), (0, 20), (0, 20), (0, 10), (0, 50), (0, 1), (0, 10), (0, 50), (0, 1))


def scaled_number(text, minimum, maximum, scale=1000):
    try:
        value = Decimal(str(text))
        if not value.is_finite() or not Decimal(str(minimum)) <= value <= Decimal(str(maximum)):
            raise ValueError(f"数值范围：{minimum}～{maximum}")
        wire = value * scale
        if wire != wire.to_integral_value():
            raise ValueError("基础速度需为整数，其余参数最多三位小数")
        return int(wire)
    except InvalidOperation as exc:
        raise ValueError("请输入有效数字") from exc


def setting_command(values):
    if len(values) == 8: values = list(values) + list(values[5:8])
    if len(values) != 11: raise ValueError("需要基础速度、目标航向及九个PID参数")
    numbers = [scaled_number(v, *LIMITS[i], 1 if i == 0 else 1000) for i, v in enumerate(values)]
    return "CONFIG " + ";".join(f"{key}={value}" for key, value in zip(FIELDS, numbers))


def target_command(value):
    return f"TARGET {scaled_number(value, -36000, 36000)}"


class LineDecoder:
    """接收任意分包；异常/超长行整行丢弃。"""
    def __init__(self):
        self.buffer = bytearray()
        self.discard = False
        self.errors = 0
        self.error_samples = deque(maxlen=3)

    def feed(self, data):
        messages = []
        for byte in data:
            if byte == 10:
                if self.buffer and not self.discard:
                    try:
                        value = json.loads(self.buffer.decode("ascii"))
                        if isinstance(value, dict) and value.get('type') == 'ack':
                            if type(value.get('seq')) is not int or not 1 <= value['seq'] <= 2147483647 or type(value.get('ok')) is not bool:
                                raise ValueError('应答序号或成功标志错误')
                        if isinstance(value, dict) and value.get("type") in ("ack", "telemetry"):
                            messages.append(value)
                        else:
                            self.errors += 1
                            self.error_samples.append(repr(bytes(self.buffer[:180])))
                    except (ValueError, UnicodeError):
                        self.errors += 1
                        self.error_samples.append(repr(bytes(self.buffer[:180])))
                self.buffer.clear()
                self.discard = False
            elif not self.discard:
                if len(self.buffer) >= 2048:
                    self.buffer.clear()
                    self.discard = True
                    self.errors += 1
                    self.error_samples.append('接收行超过2048字节')
                else: self.buffer.append(byte)
        return messages


def validate_telemetry(data):
    """完整检查后才能更新连接状态或入图表，禁止缺字段的帧污染历史曲线。"""
    kind = data.get('kind')
    if kind == 'settings' and isinstance(data.get('values'), list) and len(data['values']) == 8:
        data['values'] = data['values'] + data['values'][5:8]  # 旧固件共享参数仅用于读取显示
    schemas = {
        'gimbal': ('axis ms state fault zero home home_status valid enabled stopped reached position target error speed output command age sample dt rx tx frames timeouts', {'values':7}),
        'control': ('ms sample running mode remote_mode fault timeout zero imu_valid imu_age yaw target_yaw error delta base ramp dt',
                    {'encoder':2,'speed':2,'target':2,'pwm':2,'sat':3,'integral':3}),
        'settings': ('', {'values':11}),
        'gray': ('valid calibrated black_captured white_captured mask', {'raw':8,'norm':8,'black':8,'white':8}),
        'track': ('version ms active state error valid mask matches armed held_ms corners heading travel line_position line_position_valid correction_target correction correction_rate correction_accel turn_aligned_ms replan_deferred', {'values':31}),
    }
    if kind not in schemas: raise ValueError('未知遥测类型')
    scalars, arrays = schemas[kind]
    for name in scalars.split():
        if type(data.get(name)) is not int: raise ValueError(f'{kind}缺少整数字段：{name}')
    for name, length in arrays.items():
        value = data.get(name)
        if not isinstance(value, list) or len(value) != length or any(type(x) is not int for x in value):
            raise ValueError(f'{kind}数组字段错误：{name}')
    flags = {'control':('running','timeout','zero','imu_valid'),
             'gray':('valid','calibrated','black_captured','white_captured'),
             'track':('active','valid','armed','line_position_valid')}.get(kind, ())
    if any(data[name] not in (0,1) for name in flags): raise ValueError('遥测状态位超出范围')
    if kind == 'gimbal':
        if data['axis'] not in (0,1) or not 0 <= data['state'] <= 8 or not 0 <= data['fault'] <= 6:
            raise ValueError('云台轴号或状态错误')
        if any(data[k] not in (0,1) for k in ('zero','home','valid','enabled','stopped','reached')):
            raise ValueError('云台状态位错误')
        if not 0 <= data['home_status'] <= 15:
            raise ValueError('回零状态位超出范围')
    if kind == 'control':
        for name in ('gimbal_active','gimbal_stopped'):
            if name in data and (type(data[name]) is not int or data[name] not in (0,1)):
                raise ValueError('云台总状态字段错误')
    if kind == 'control' and data['remote_mode'] not in (0,1): raise ValueError('运行模式字段错误')
    if kind == 'track':
        if data['version'] != 3 or not 0 <= data['state'] <= 8 or not 0 <= data['error'] <= 5:
            raise ValueError('循迹状态或版本错误')
        from track_protocol import validate_track
        validate_track(data['values'])
    if kind in ('gray','track') and not 0 <= data['mask'] <= 255: raise ValueError('灰度掩码超出范围')
    return data
