"""只持久化已确认的CONFIG，不把连接时读到的固件默认参数覆盖到用户保存值。"""
import json
from datetime import datetime
from pathlib import Path
from protocol import FIELDS, setting_command

def config_values(command):
    if not command.startswith('CONFIG '):raise ValueError('不是PID配置命令')
    parts=command[7:].split(';')
    if len(parts)==8: parts += [parts[5].replace('skp=','lkp='),parts[6].replace('ski=','lki='),parts[7].replace('skd=','lkd=')]
    if len(parts)!=11:raise ValueError('PID配置字段数量错误')
    values=[]
    for i,(key,part) in enumerate(zip(FIELDS,parts)):
        name,value=part.split('=',1)
        if name!=key:raise ValueError('PID配置字段顺序错误')
        values.append(f'{int(value)/(1 if i==0 else 1000):g}')
    setting_command(values)
    return values

def save_confirmed(path, command):
    values=config_values(command)
    path=Path(path)
    record=dict(zip(FIELDS,values))
    # 先记录历史再替换最近值；即使最近值文件损坏，仍可从历史找回。
    history=path.with_name('.motor-control-pid-history.jsonl')
    with history.open('a',encoding='utf-8') as stream:
        stream.write(json.dumps({'time':datetime.now().astimezone().isoformat(),
            'source':'CONFIG_ACK','values':record},ensure_ascii=False)+'\n')
    pending=path.with_suffix('.tmp')
    pending.write_text(json.dumps(record,ensure_ascii=False),encoding='utf-8')
    pending.replace(path)
    return values
