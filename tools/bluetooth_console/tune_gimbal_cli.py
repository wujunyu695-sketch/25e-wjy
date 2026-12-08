"""实机小角度采样：独立心跳、完整帧校验、限时动作和退出停车。"""
import argparse
import csv
import json
import time
from pathlib import Path
import serial
from protocol import validate_telemetry

ROOT = Path(__file__).resolve().parents[2] / 'logs' / 'gimbal_tuning_20261203'
ROOT.mkdir(parents=True, exist_ok=True)

class Link:
    def __init__(self, name):
        self.raw = (ROOT / (name + '.jsonl')).open('w', encoding='utf-8')
        self.port = serial.Serial('COM12', 115200, timeout=.02, write_timeout=.5)
        self.seq = 100
        self.buf = b''
        self.next_ping = time.monotonic() + .3
        self.axes = {}
        self.received = {}
        self.acks = {}
        self.rows = []
        self.phase = 'prepare'
        self.bad = 0
        self.last_ping_ack = 0
        self.pings = set()
        self.guard = False
        self.travel_limit = 4200

    def send(self, command):
        self.seq += 1
        packet = f'@{self.seq} {command}\n'.encode('ascii')
        self.raw.write(json.dumps({'host':time.time(),'tx':packet.decode()})+'\n')
        self.port.write(packet)
        if command == 'PING': self.pings.add(self.seq)
        return self.seq

    def poll(self):
        now = time.monotonic()
        if now >= self.next_ping:
            self.send('PING')
            self.next_ping = now + .25
        self.buf += self.port.read(self.port.in_waiting or 1)
        while b'\n' in self.buf:
            line, self.buf = self.buf.split(b'\n',1)
            self.raw.write(json.dumps({'host':time.time(),'phase':self.phase,'rx':line.decode('ascii',errors='replace')})+'\n')
            try:
                data = json.loads(line)
                if data.get('type') == 'ack':
                    self.acks[data['seq']] = data
                    if data['seq'] in self.pings and data['ok']:
                        self.last_ping_ack = now
                    continue
                # 旧版固件没有机械回零字段；仅为读取遥测补充默认值，不发送回零命令。
                if data.get('kind') == 'gimbal':
                    data.setdefault('home', 0)
                    data.setdefault('home_status', 0)
                validate_telemetry(data)
                if data.get('kind') != 'gimbal': continue
            except (ValueError, KeyError, TypeError):
                self.bad += 1
                continue
            axis = data['axis']
            self.axes[axis] = data
            self.received[axis] = now
            self.rows.append(dict(data,host=time.time(),phase=self.phase))
            if self.guard and abs(data['position']) > self.travel_limit:
                raise RuntimeError(f'axis {axis}: travel guard {data["position"]}')

    def wait(self, seconds):
        end = time.monotonic()+seconds
        while time.monotonic()<end: self.poll()

    def command(self, command, retry=False):
        for _ in range(3 if retry else 1):
            seq=self.send(command)
            end=time.monotonic()+1.2
            while time.monotonic()<end:
                self.poll()
                if seq in self.acks:
                    ack=self.acks.pop(seq)
                    if not ack['ok']: raise RuntimeError(f'{command}: {ack}')
                    print(command, ack['message'],flush=True)
                    return ack
        raise RuntimeError(f'ACK timeout: {command}')

    def stopped(self):
        self.command('STOP',retry=True)
        start=time.monotonic()
        while time.monotonic()-start<10:
            self.poll()
            if all(self.received.get(a,0)>start and self.axes[a]['stopped'] and
                   self.axes[a]['state'] in (0,5) and self.axes[a]['speed']==0 for a in (0,1)):
                return
        raise RuntimeError('Both axes stop feedback not confirmed')

    def trial(self, axis, kp, target):
        self.phase=f'axis{axis}_kp{kp}_target{target}'
        start=time.monotonic()
        self.command(f'GIMBAL {axis} TARGET {target}')
        activated = False
        while time.monotonic()-start<3:
            self.poll()
            if time.monotonic()-self.last_ping_ack>1:
                raise RuntimeError('Heartbeat ACK stale')
            d=self.axes[axis]
            # ACK 前排队的遥测可能仍含上一次故障，等待新目标被板端执行。
            if d['target'] == target and d['state'] == 3 and not d['fault']:
                activated = True
            if not activated and time.monotonic()-start > 1.5:
                raise RuntimeError(f'axis {axis} target activation not confirmed: {d}')
            if activated and self.received[axis]>start:
                if d['fault'] or not d['valid'] or d['age']>200:
                    raise RuntimeError(f'axis {axis} feedback fault: {d}')
            if activated and time.monotonic()-self.received[axis]>1:
                raise RuntimeError('Gimbal telemetry stale')
        rows=[r for r in self.rows if r['phase']==self.phase and r['axis']==axis and r['target']==target]
        print('TRIAL',self.phase,'samples',len(rows),'last',self.axes[axis],flush=True)
        self.stopped()

    def close(self, name):
        self.guard=False
        try: self.stopped()
        except Exception as e:
            print('STOP_CONFIRMATION_FAILED',str(e),flush=True)
            try: self.send('STOP');self.wait(.8)
            except Exception: pass
        self.port.close()
        self.raw.close()
        if self.rows:
            with (ROOT/(name+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
                writer=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for row in self.rows for k in row)))
                writer.writeheader();writer.writerows(self.rows)
        print('SAVED',str(ROOT/name),'invalid lines',self.bad,flush=True)

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--prepare',action='store_true')
    parser.add_argument('--axis',type=int,choices=[0,1],default=0)
    parser.add_argument('--kp',type=int,default=200)
    parser.add_argument('--deadband',type=int,default=500)
    parser.add_argument('--wide',action='store_true',help='原零点附近 ±4.5 度测试，软件限位 ±5 度')
    args=parser.parse_args()
    name=time.strftime('%H%M%S')+('_prepare' if args.prepare else f'_axis{args.axis}_kp{args.kp}_db{args.deadband}')
    link=Link(name)
    try:
        link.wait(3)
        link.stopped()
        link.command('MODE DEBUG',retry=True)
        if args.prepare:
            (ROOT/'before.json').write_text(json.dumps(link.axes,indent=2),encoding='utf-8')
            for axis in (0,1):
                link.command(f'GIMBAL {axis} ZERO',retry=True)
                link.command(f'GIMBAL {axis} CONFIG 200,0,0,3000,500,-4000,4000',retry=True)
            link.wait(3)
            print('PREPARED',json.dumps(link.axes),flush=True)
        else:
            if not (ROOT/'before.json').exists(): raise RuntimeError('Prepare first')
            allowed_limits = ([-4000,4000],[-5000,5000]) if args.wide else ([-4000,4000],)
            if set(link.axes) != {0,1} or any(d['values'][5:] not in allowed_limits or abs(d['position'])>3500 for d in link.axes.values()):
                raise RuntimeError('Test range/zero changed; refusing movement')
            limit = 5000 if args.wide else 4000
            link.travel_limit = limit if args.wide else 4200
            link.guard=True
            link.command(f'GIMBAL {args.axis} CONFIG {args.kp},0,0,3000,{args.deadband},-{limit},{limit}',retry=True)
            targets = (4500,0,-4500,0) if args.wide else (2000,-2000,0)
            for target in targets: link.trial(args.axis,args.kp,target)
    finally: link.close(name)

if __name__=='__main__': main()
