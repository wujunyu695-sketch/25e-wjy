import sys,time,json,csv
from pathlib import Path
sys.path.insert(0,'tools/bluetooth_console')
from tune_gimbal_cli import Link,ROOT
name=time.strftime('yaw_only_%Y%m%d_%H%M%S')
l=Link(name)
def stop():
 l.command('GIMBAL 0 STOP',retry=True)
 start=time.monotonic()
 while time.monotonic()-start<12:
  l.poll(); d=l.axes.get(0,{})
  if l.received.get(0,0)>start and d.get('stopped') and d.get('speed')==0:return
 raise RuntimeError('yaw stop feedback not confirmed')
try:
 l.command('STOP',retry=True);l.wait(3)
 stop();l.command('MODE DEBUG',retry=True)
 (ROOT/(name+'_before.json')).write_text(json.dumps(l.axes,indent=2))
 results=[]
 for n,(kp,kd,rpm,target) in enumerate([(1200,0,5000,5000),(1200,0,5000,-5000),(1600,0,8000,5000),(1600,0,8000,-5000),(1600,0,8000,10000),(1600,0,8000,-10000),(2000,0,10000,10000),(2000,0,10000,-10000)],1):
  l.command(f'GIMBAL 0 CONFIG {kp},0,{kd},{rpm},150,-20000,20000',retry=True)
  l.phase=f'trial{n}_kp{kp}_kd{kd}_rpm{rpm}_target{target}'
  l.command(f'GIMBAL 0 TARGET {target}')
  start=time.monotonic()
  while time.monotonic()-start<3:
   l.poll();d=l.axes.get(0,{})
   if l.received.get(0,0)>start:
    if d.get('fault') or not d.get('valid') or d.get('age',999)>200:raise RuntimeError('yaw invalid feedback '+str(d))
    if abs(d['position'])>19500:raise RuntimeError('yaw travel guard')
   if time.monotonic()-max(start,l.received.get(0,0))>1.2:raise RuntimeError('yaw telemetry gap exceeds 1.2s')
   if time.monotonic()-l.last_ping_ack>1.2:raise RuntimeError('heartbeat stale')
  rr=[r for r in l.rows if r['phase']==l.phase and r['axis']==0 and r['target']==target]
  result=dict(trial=n,kp=kp,kd=kd,rpm=rpm,target=target,samples=len(rr),positions=[r['position'] for r in rr])
  results.append(result);print('RESULT',json.dumps(result),flush=True)
  (ROOT/(name+'_results.json')).write_text(json.dumps(results,indent=2))
  stop()
except Exception as e:print('TEST_STOPPED',str(e),flush=True)
finally:
 try:stop();print('YAW_STOP_CONFIRMED',flush=True)
 except Exception as e:print(str(e),flush=True);l.send('STOP');l.wait(1)
 l.port.close();l.raw.close()
 if l.rows:
  with (ROOT/(name+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
   w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in l.rows for k in r)));w.writeheader();w.writerows(l.rows)
 print('LOG',name,'bad',l.bad,flush=True)
