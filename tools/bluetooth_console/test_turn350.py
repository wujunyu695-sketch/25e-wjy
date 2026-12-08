import json,time,math
from tune_wheel_batch import Test,folder,setting_command

import argparse
a=argparse.ArgumentParser();a.add_argument('--kp',type=float,required=True);a.add_argument('--kd',type=float,required=True);args=a.parse_args()
t=Test();results=[]
try:
 t.wait(2);t.stop();t.cmd('MODE DEBUG');t.wait(.3)
 original=t.latest['settings']['values'];(folder/f'turn350_before_{args.kp}_{args.kd}.json').write_text(json.dumps(original))
 for index,angle in enumerate((10,-10),1):
  t.phase='turn_prepare';t.wait(1)
  c=t.latest['control'];t.origin=c['yaw']/1000
  vals=[original[0]]+[v/1000 for v in original[1:]]
  vals[0]=350;vals[2:5]=[args.kp,0,args.kd];vals[1]=t.origin;vals[5:8]=[.5,2.2,0];vals[8:11]=[.85,2.6,0]
  t.cmd(setting_command(vals));t.guard=True;t.cmd('RUN HOLD');t.wait(2)
  start=t.latest['control']['yaw']/1000;goal=start+angle;t.phase=f'turn{index}_{angle}'
  t.cmd(f'TURN {angle*1000}');t.wait(5);t.stop()
  rows=[r for r in t.rows if r['phase']==t.phase and r['running']]
  if not rows:raise RuntimeError('no turn samples')
  goal=rows[-1]['target_yaw']/1000
  errors=[goal-r['yaw']/1000 for r in rows]
  result=dict(turn=angle,goal=goal,final_yaw=rows[-1]['yaw']/1000,final_error=errors[-1],overshoot=max(0,max((r['yaw']/1000-goal)*(1 if angle>0 else -1) for r in rows)),reference_values=[r['target_yaw']/1000 for r in rows],wheel_rmse=[math.sqrt(sum(((r['speed'][i]-r['target'][i])/1000)**2 for r in rows)/len(rows)) for i in (0,1)])
  results.append(result);(folder/f'turn350_{args.kp}_{args.kd}.json').write_text(json.dumps(results,indent=2));print('RESULT',json.dumps(result),flush=True)
  print('PARKED 4 seconds',flush=True);t.wait(4)
finally:
 try:t.stop()
 except Exception as e:print('STOP ERROR',e,flush=True)
 t.p.close();t.f.close()
