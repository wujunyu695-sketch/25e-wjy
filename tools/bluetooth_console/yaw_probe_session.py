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
 l.command('STOP',retry=True);l.wait(6)
 stop();l.command('MODE DEBUG',retry=True)
 (ROOT/(name+'_before.json')).write_text(json.dumps(l.axes,indent=2))
 l.command('GIMBAL 0 ZERO',retry=True)
 l.command('GIMBAL 0 CONFIG 1200,0,0,5000,150,-20000,20000',retry=True)
 l.phase='baseline_2deg'
 l.command('GIMBAL 0 TARGET 2000')
 start=time.monotonic();seen=False
 while time.monotonic()-start<4:
  l.poll();d=l.axes.get(0,{})
  if l.received.get(0,0)>start:
   seen=True
   if d.get('fault') or not d.get('valid') or d.get('age',999)>200:raise RuntimeError('yaw invalid feedback '+str(d))
   if abs(d['position'])>19000:raise RuntimeError('yaw travel guard')
  if time.monotonic()-max(start,l.received.get(0,0))>1.2:raise RuntimeError('yaw telemetry gap exceeds 1.2s')
  if time.monotonic()-l.last_ping_ack>1.2:raise RuntimeError('heartbeat stale')
 print('BASELINE',json.dumps(l.axes.get(0)),flush=True)
except Exception as e:print('TEST_STOPPED',str(e),flush=True)
finally:
 try:stop();print('YAW_STOP_CONFIRMED',flush=True)
 except Exception as e:print(str(e),flush=True);l.send('STOP');l.wait(1)
 l.port.close();l.raw.close()
 if l.rows:
  with (ROOT/(name+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
   w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in l.rows for k in r)));w.writeheader();w.writerows(l.rows)
 print('LOG',name,'bad',l.bad,flush=True)
