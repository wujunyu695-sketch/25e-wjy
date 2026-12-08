"""仅显式执行时开展单轮实机试验；不修改固件、源码默认PID或云台参数。"""
import argparse,csv,json,math,time
from pathlib import Path
import serial
from protocol import LineDecoder,validate_telemetry,setting_command

def main():
 a=argparse.ArgumentParser();a.add_argument('--speed',type=int,default=650);a.add_argument('--left',nargs=3,type=float,default=[4.065,.725,.007]);a.add_argument('--seconds',type=float,default=4.8);a.add_argument('--turn',type=float,default=0);args=a.parse_args()
 root=Path(__file__).resolve().parents[2]/'logs/wheel_turn_tuning_20261207';root.mkdir(exist_ok=True)
 name=time.strftime('%H%M%S');rows=[];latest={};received={};acks={};pings=set();seq=10000;next_ping=0;last_ack=time.monotonic();guard=False;origin=0;start=0
 f=(root/(name+'.jsonl')).open('w',encoding='utf-8');p=None
 for attempt in range(5):
  try:
   p=serial.Serial('COM12',115200,timeout=.02,write_timeout=.3);break
  except serial.SerialException:
   if attempt==4:raise
   time.sleep(2)
 dec=LineDecoder()
 def send(command):
  nonlocal seq
  seq+=1;p.write(f'@{seq} {command}\n'.encode());f.write(json.dumps({'host':time.time(),'tx':command,'seq':seq})+'\n');return seq
 def poll(heartbeat=True):
  nonlocal next_ping,last_ack
  now=time.monotonic()
  if heartbeat and now>=next_ping:pings.add(send('PING'));next_ping=now+.25
  for d in dec.feed(p.read(p.in_waiting or 1)):
   f.write(json.dumps(dict(d,host=time.time()))+'\n')
   if d['type']=='ack':
    if d['seq'] in pings:
     if d['ok']:last_ack=time.monotonic()
     pings.discard(d['seq'])
    else:acks[d['seq']]=d
    continue
   try:validate_telemetry(d)
   except ValueError:continue
   latest[d['kind']]=d;received[d['kind']]=time.monotonic()
   if d['kind']=='control':
    rows.append(dict(d,elapsed=time.monotonic()-start))
    if guard and (d['fault'] or not d['imu_valid'] or abs(d['yaw']/1000-origin)>abs(args.turn)+20 or max(map(abs,d['speed']))>1200000):raise RuntimeError('motion guard '+str(d))
  if guard and (time.monotonic()-received.get('control',0)>.7 or time.monotonic()-last_ack>1):raise RuntimeError('link stale')
 def wait(seconds,heartbeat=True):
  end=time.monotonic()+seconds
  while time.monotonic()<end:poll(heartbeat)
 def cmd(command,heartbeat=True):
  n=send(command);end=time.monotonic()+1.2
  while time.monotonic()<end:
   poll(heartbeat)
   if n in acks:
    ack=acks.pop(n)
    if not ack['ok']:raise RuntimeError(str(ack))
    print(command,ack['message'],flush=True);return
  raise RuntimeError('ACK timeout '+command)
 def stop():
  nonlocal guard
  guard=False;beg=time.monotonic();cmd('STOP',False)
  end=time.monotonic()+2
  while time.monotonic()<end:
   poll(False);d=latest.get('control',{})
   if received.get('control',0)>beg and not d.get('running',1) and not any(d.get('pwm',[1])):print('PARKED',flush=True);return
  raise RuntimeError('stop unconfirmed')
 try:
  cmd('STATUS');wait(1);stop();cmd('MODE DEBUG');wait(.3)
  (root/(name+'_before.json')).write_text(json.dumps(latest,indent=2))
  d=latest['control']
  if not d['imu_valid'] or not d['zero'] or d.get('gimbal_active',0):raise RuntimeError('not ready')
  origin=d['yaw']/1000
  vals=[args.speed,origin,3.655,0,.277,1.856,.825,.002,*args.left]
  cmd(setting_command(vals));cmd('STATUS');wait(3.5)
  expected=[args.speed]+[round(x*1000) for x in vals[1:]]
  if latest.get('settings',{}).get('values')!=expected:raise RuntimeError('settings readback mismatch '+str(latest.get('settings')))
  for stable_attempt in range(4):
   fresh_origin=latest['control']['yaw']/1000
   if abs(fresh_origin-origin)>1:
    origin=fresh_origin;vals[1]=origin;cmd(setting_command(vals));wait(.5)
   else:break
  if abs(latest['control']['yaw']/1000-origin)>1:raise RuntimeError('body moving while parked')
  start=time.monotonic();guard=True;cmd('RUN HOLD');wait(1.8)
  if args.turn:cmd('TARGET '+str(round((origin+args.turn)*1000)))
  wait(max(0,args.seconds-(time.monotonic()-start)));stop()
  trial=[r for r in rows if 0<=r['elapsed']<=args.seconds+.2 and r['running']]
  steady=[r for r in trial if r['elapsed']>=2.0]
  if len(steady)<8:raise RuntimeError('not enough steady samples')
  metrics=[]
  for i in (0,1):
   e=[(r['speed'][i]-r['target'][i])/1000 for r in steady]
   metrics.append(dict(rmse=math.sqrt(sum(x*x for x in e)/len(e)),bias=sum(e)/len(e),peak=max(map(abs,e)),pwm_min=min(r['pwm'][i] for r in steady),pwm_max=max(r['pwm'][i] for r in steady),saturation=sum(r['sat'][i+1] for r in steady)))
  result=dict(name=name,speed=args.speed,turn=args.turn,final_heading_error=trial[-1]['yaw']/1000-origin-args.turn,left=args.left,metrics_right_left=metrics,samples=len(steady),yaw_drift=trial[-1]['yaw']/1000-origin,invalid_frames=dec.errors)
  (root/(name+'_result.json')).write_text(json.dumps(result,indent=2));print('RESULT',json.dumps(result),flush=True)
 finally:
  try:stop()
  except Exception as e:print('STOP_ERROR',str(e),flush=True)
  p.close();f.close()
  (root/(name+'_control.json')).write_text(json.dumps(rows))
  print('LOG',root/name,flush=True)

if __name__=='__main__':main()
