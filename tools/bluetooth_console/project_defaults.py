"""把输入框参数写入工程默认宏；不编译、不烧录、不发送串口命令。"""
import os
import re
import tempfile
from datetime import datetime
from pathlib import Path
from protocol import setting_command
from settings_store import config_values

HEADER = Path('application/Chassis/chassis_control.h')
MACROS = ('CHASSIS_BASE_SPEED_DEFAULT', 'CHASSIS_ANGLE_KP', 'CHASSIS_ANGLE_KI',
          'CHASSIS_ANGLE_KD', 'CHASSIS_SPEED_KP', 'CHASSIS_SPEED_KI', 'CHASSIS_SPEED_KD', 'CHASSIS_LEFT_SPEED_KP', 'CHASSIS_LEFT_SPEED_KI', 'CHASSIS_LEFT_SPEED_KD')


def find_header(start):
    start = Path(start).resolve()
    for root in (start, *start.parents):
        if (root / 'CMakeLists.txt').is_file() and (root / HEADER).is_file():
            return root / HEADER
    return None


def prepare_defaults(path, values):
    """先完整检查十个宏，再生成预览；保留注释、BOM和原有换行。"""
    normalized = config_values(setting_command(values))
    numbers = [normalized[0], *normalized[2:]]  # 上电目标航向仍为0
    original = Path(path).read_bytes()
    source = original.decode('utf-8')
    changes = []
    for macro, value in zip(MACROS, numbers):
        pattern = re.compile(r'(^[ \t]*#define[ \t]+' + re.escape(macro) +
                             r'[ \t]+)([^\s/]+)', re.MULTILINE)
        matches = list(pattern.finditer(source))
        if len(matches) != 1:
            raise ValueError(f'{macro} 必须且只能定义一次，请选择本工程的 chassis_control.h')
        old = matches[0].group(2)
        if not re.fullmatch(r'[+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?[fF]?', old):
            raise ValueError(f'{macro} 不是直接数值，拒绝改写表达式')
        literal = value + ('.0f' if '.' not in value and 'e' not in value.lower() else 'f')
        source = pattern.sub(lambda m: m.group(1) + literal, source)
        changes.append((macro, old, literal))
    return original, source.encode('utf-8'), changes


def write_defaults(path, original, updated):
    """防止覆盖预览后外部编辑；先备份，再同目录原子替换。"""
    path = Path(path)
    if path.read_bytes() != original:
        raise ValueError('文件在预览后发生变化，请关闭此窗口并重新预览')
    backup = path.with_name(path.name + '.' + datetime.now().strftime('%Y%m%d_%H%M%S_%f') + '.bak')
    with backup.open('xb') as stream:
        stream.write(original)
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=path.parent, prefix=path.name + '.', suffix='.tmp', delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(updated)
            stream.flush()
            os.fsync(stream.fileno())
        if path.read_bytes() != original:
            raise ValueError('文件被其他编辑器修改，未覆盖，请重新预览')
        temporary.replace(path)
    finally:
        if temporary and temporary.exists(): temporary.unlink()
    return backup
