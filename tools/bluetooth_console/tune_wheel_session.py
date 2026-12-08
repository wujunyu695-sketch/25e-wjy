import json,time,sys,math
from pathlib import Path
import serial
sys.path.insert(0,str(Path(__file__).parent))
from protocol import LineDecoder,validate_telemetry,setting_command
folder=Path('logs/wheel_tuning_20261204');folder.mkdir(parents=True,exist_ok=True)
class Test:
 def __init__(self):
  self.p=serial.Serial('COM12',115200,timeout=.02,write_timeout=.5);self.dec=LineDecoder();self.seq=2000;self.latest={};self.acks={};self.rows=[];self.ping=0;self.rx=0;self.guard=False;self.phase='prepare';self.f=(folder/(time.strftime('%H%M%S')+'.jsonl')).open('w',encoding='utf-8')
 def send(self,s):
  self.seq+=1;self.p.write(f'@{self.seq} {s}\n'.encode());self.f.write(json.dumps({'tx':s,'seq':self.seq})+'\n');return self.seq
 def poll(self):
  now=time.monotonic()
  if now-self.ping>.25:self.send('PING');self.ping=now
  for d in self.dec.feed(self.p.read(self.p.in_waiting or 1)):
   self.f.write(json.dumps(dict(d,phase=self.phase,host=time.time()))+'\n')
   if d['type']=='ack':self.acks[d['seq']]=d;continue
   try:validate_telemetry(d)
   except ValueError:continue
   self.latest[d['kind']]=d
   if d['kind']=='control':
    self.rx=now;self.rows.append(dict(d,phase=self.phase))
    if self.guard and (d['fault'] or not d['imu_valid'] or abs(d['yaw']/1000-self.origin)>35 or max(map(abs,d['speed']))>450000):raise RuntimeError('feedback guard '+str(d))
  if self.guard and now-self.rx>.7:raise RuntimeError('control telemetry stale')
 def wait(self,t):
  end=time.monotonic()+t
  while time.monotonic()<end:self.poll()
 def cmd(self,s):
  seq=self.send(s);end=time.monotonic()+1.5
  while time.monotonic()<end:
   self.poll()
   if seq in self.acks:
    d=self.acks.pop(seq)
    if not d['ok']:raise RuntimeError(str(d))
    print(s,d['message'],flush=True);return
  raise RuntimeError('ack timeout '+s)
 def stop(self):
  self.guard=False;self.cmd('STOP');self.wait(.4)
  if self.latest['control']['running'] or any(self.latest['control']['pwm']):raise RuntimeError('stop not confirmed')
t=Test()
try:
 t.wait(2);t.stop();t.cmd('MODE DEBUG');t.wait(.3)
 before=t.latest['settings']['values'];(folder/'latest_before.json').write_text(json.dumps(before),encoding='utf-8')
 vals=[before[0]]+[v/1000 for v in before[1:]];vals[0]=100;vals[1]=t.latest['control']['yaw']/1000
 vals[5:8]=[.65,.825,0];vals[8:11]=[1.058,1.3,0]
 t.origin=vals[1];t.cmd(setting_command(vals));t.cmd('RUN HOLD');t.guard=True;t.phase='candidate';t.wait(4);t.stop()
 rows=[r for r in t.rows if r['phase']=='candidate' and r['running']][-20:]
 for i,name in enumerate(['right','left']):
  e=[(r['speed'][i]-r['target'][i])/1000 for r in rows]
  print(name,'N',len(e),'mean_error',sum(e)/len(e),'rmse',math.sqrt(sum(x*x for x in e)/len(e)),'pwm', [r['pwm'][i] for r in rows],flush=True)
 print('LAST',t.latest['control'],flush=True)
finally:
 try:t.stop()
 except Exception as e:print('STOP ERROR',e,flush=True)
 t.p.close();t.f.close()
