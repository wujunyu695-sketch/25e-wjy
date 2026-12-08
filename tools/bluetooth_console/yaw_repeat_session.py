import sys,time,json,csv
from pathlib import Path
sys.path.insert(0,'tools/bluetooth_console')
from tune_gimbal_cli import Link,ROOT
name=time.strftime('yaw_repeat_%Y%m%d_%H%M%S')
l=Link(name)
def stop():
 l.command('GIMBAL 0 STOP',retry=True)
 start=time.monotonic()
 while time.monotonic()-start<40:
  l.poll(); d=l.axes.get(0,{})
  if l.received.get(0,0)>start and d.get('stopped') and d.get('speed')==0:return
 raise RuntimeError('yaw stop feedback not confirmed')
try:
 l.command('STOP',retry=True);l.wait(3)
 stop();l.command('MODE DEBUG',retry=True)
 (ROOT/(name+'_before.json')).write_text(json.dumps(l.axes,indent=2))
 results=[]
 successful=0
 candidates=[(1200,0,5000),(1400,0,7000),(1600,0,8000),(1400,10,7000),(1200,10,7000)]
 failures=0
 for n in range(1,71):
  if successful>=8:break
  group=3 if successful<4 else 4
  kp,kd,rpm=candidates[group]
  magnitude=5000 if successful%10<4 else (10000 if successful%10<8 else 15000)
  target=-magnitude if l.axes[0]['position']>0 else magnitude
  l.command(f'GIMBAL 0 CONFIG {kp},0,{kd},{rpm},150,-20000,20000',retry=True)
  l.phase=f'attempt{n}_kp{kp}_kd{kd}_rpm{rpm}_target{target}'
  initial=l.axes[0]['position']; issue=None
  try:
   l.command(f'GIMBAL 0 TARGET {target}')
  except RuntimeError as e:
   print('ACK_RECOVERY',str(e),flush=True)
   stop();failures+=1
   if failures>=3:raise
   continue
  start=time.monotonic()
  while time.monotonic()-start<3.5:
   l.poll();d=l.axes.get(0,{})
   if l.received.get(0,0)>start:
    if d.get('fault') or not d.get('valid') or d.get('age',999)>200:
     issue='yaw feedback fault';break
    if abs(d['position'])>19000:issue='travel guard';break
   if time.monotonic()-max(start,l.received.get(0,0))>1.2:issue='telemetry gap';break
   if time.monotonic()-l.last_ping_ack>1.2:issue='heartbeat stale';break
  rr=[r for r in l.rows if r['phase']==l.phase and r['axis']==0 and r['target']==target and r['state']==3]
  if not issue and len(rr)<6:issue='insufficient samples'
  direction=1 if target>initial else -1
  result=dict(attempt=n,kp=kp,kd=kd,rpm=rpm,target=target,initial=initial,samples=len(rr),issue=issue,positions=[r['position'] for r in rr])
  if rr:
   result['final_error_deg']=(rr[-1]['position']-target)/1000
   result['observed_overshoot_deg']=max(0,max(direction*(r['position']-target)/1000 for r in rr))
  if not issue:successful+=1;failures=0
  else:failures+=1
  result['successful']=successful
  results.append(result);print('RESULT',json.dumps(result),flush=True)
  (ROOT/(name+'_results.json')).write_text(json.dumps(results,indent=2))
  stop()
  if issue:
   if issue not in ('telemetry gap','heartbeat stale','insufficient samples') or failures>=3:raise RuntimeError('repeated/unrecoverable '+issue)
   l.wait(2)
 print('COMPLETED',successful,flush=True)
except Exception as e:print('TEST_STOPPED',str(e),flush=True)
finally:
 try:stop();print('YAW_STOP_CONFIRMED',flush=True)
 except Exception as e:print(str(e),flush=True);l.send('STOP');l.wait(1)
 l.port.close();l.raw.close()
 if l.rows:
  with (ROOT/(name+'.csv')).open('w',newline='',encoding='utf-8-sig') as f:
   w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in l.rows for k in r)));w.writeheader();w.writerows(l.rows)
 print('LOG',name,'bad',l.bad,flush=True)
