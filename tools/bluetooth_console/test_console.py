import json
import queue
import time
import unittest
import tempfile
from pathlib import Path
from unittest.mock import patch
from protocol import LineDecoder, setting_command, target_command, DEFAULTS, validate_telemetry
from link_health import Heartbeats
from app import SerialWorker
from track_protocol import DEFAULT_TRACK, track_command, rule_cells, rule_masks, mapped_mask, matched_rules
from settings_store import save_confirmed, config_values
from project_defaults import MACROS, find_header, prepare_defaults, write_defaults

def control_bytes():
    data=json.loads((Path(__file__).parents[2]/'build/host-tests/control_telemetry.json').read_text())
    data['gimbal_stopped']=1;data['gimbal_active']=0
    data['ms']=int(time.monotonic()*1000);data['sample']=data['ms']//10
    return (json.dumps(data)+'\n').encode()

class ConsoleTests(unittest.TestCase):
    def test_mode_switch_waits_for_stop_ack_and_rejection_cancels_switch(self):
        for reject_stop in (False,True):
            events,commands=queue.Queue(),queue.Queue();sent=[]
            class ModeDevice:
                def __init__(self,*a,**kw):self.buffer=b''
                def reset_input_buffer(self):pass
                def write(self,data):
                    seq,body=data.decode().strip().split(' ',1);sent.append(body)
                    self.buffer+=(json.dumps({'type':'ack','seq':int(seq[1:]),
                        'ok':not (body=='STOP' and reject_stop),'message':'STOP_FAILED' if reject_stop else 'OK'})+'\n').encode()
                    return len(data)
                def read(self,size):
                    time.sleep(.005);data,self.buffer=self.buffer,b'';return data+control_bytes()
                def close(self):pass
            with patch('app.serial.Serial',ModeDevice):
                worker=SerialWorker('FAKE',115200,events,commands);worker.start()
                commands.put(('mode',['MODE APP']))
                try:
                    deadline=time.monotonic()+2
                    while time.monotonic()<deadline:
                        kind,value=events.get(timeout=2)
                        if kind==('mode_rejected' if reject_stop else 'mode_applied'):break
                    else:self.fail('No mode completion')
                    if reject_stop:self.assertNotIn('MODE APP',sent)
                    else:self.assertLess(sent.index('STOP'),sent.index('MODE APP'))
                finally:commands.put(('close',[]));worker.join(2)
            self.assertFalse(worker.is_alive())

    def test_isolated_missing_ping_does_not_stop_or_block_next_ping(self):
        events,commands=queue.Queue(),queue.Queue();sent=[]
        class OneLostAck:
            def __init__(self,*a,**kw):self.buffer=b'';self.pings=0
            def reset_input_buffer(self):pass
            def write(self,data):
                seq,body=data.decode().strip().split(' ',1);sent.append(body)
                if body=='PING':self.pings+=1
                if body!='PING' or self.pings!=1:
                    self.buffer+=(json.dumps({'type':'ack','seq':int(seq[1:]),'ok':True})+'\n').encode()
                return len(data)
            def read(self,size):
                time.sleep(.005);data,self.buffer=self.buffer,b'';return data+control_bytes()
            def close(self):pass
        with patch('app.serial.Serial',OneLostAck),patch.object(SerialWorker,'ACK_TIMEOUT',.08),patch.object(SerialWorker,'HEARTBEAT_INTERVAL',.02),patch.object(SerialWorker,'HEARTBEAT_TIMEOUT',.2):
            worker=SerialWorker('FAKE',115200,events,commands);worker.start()
            try:
                while True:
                    kind,value=events.get(timeout=2)
                    self.assertNotIn(kind,('error','link_degraded','disconnected'))
                    if kind=='log' and 'PING应答未匹配' in value:break
                self.assertGreaterEqual(sent.count('PING'),3);self.assertNotIn('STOP',sent)
            finally:commands.put(('close',[]));worker.join(2)
        self.assertFalse(worker.is_alive())

    def test_heartbeat_ack_matching_and_bounded_memory(self):
        health=Heartbeats(0)
        health.sent(1,0);health.sent(2,.25)
        self.assertFalse(health.acknowledge({'seq':999,'ok':True},.3))
        self.assertTrue(health.acknowledge({'seq':2,'ok':True},.4))
        self.assertEqual(health.last_ack,.4)
        health.expire(1.1,1)
        self.assertEqual(health.missed,1);self.assertFalse(health.pending)
        self.assertFalse(health.acknowledge({'seq':1,'ok':True},1.2))
        health.sent(3,1.3);health.acknowledge({'seq':3,'ok':False},1.4)
        self.assertEqual(health.last_ack,.4)

    def test_invalid_control_never_enters_ui_history(self):
        from app import App
        from types import SimpleNamespace
        ui=SimpleNamespace(samples=[],plot_samples=[])
        valid=json.loads(control_bytes())
        for field in ('target_yaw','encoder','fault','integral','dt','ms'):
            bad=dict(valid);del bad[field]
            with self.assertRaises(ValueError):App.telemetry(ui,bad)
            self.assertEqual(ui.samples,[]);self.assertEqual(ui.plot_samples,[])
        validate_telemetry(valid)
        parser=LineDecoder()
        self.assertEqual(parser.feed(b'{"type":"ack","seq":4,"ok":"true"}\n'),[])
        self.assertEqual(parser.errors,1);self.assertTrue(parser.error_samples)

    def test_invalid_control_does_not_keep_link_alive(self):
        events,commands=queue.Queue(),queue.Queue()
        class BadTelemetry:
            def __init__(self,*a,**kw):self.buffer=b''
            def reset_input_buffer(self):pass
            def write(self,data):
                seq=data.decode().split(' ',1)[0]
                self.buffer+=(json.dumps({'type':'ack','seq':int(seq[1:]),'ok':True})+'\n').encode();return len(data)
            def read(self,size):
                time.sleep(.005);data,self.buffer=self.buffer,b''
                return data+b'{"type":"telemetry","protocol":2,"kind":"control","running":0}\n'
            def close(self):pass
        with patch('app.serial.Serial',BadTelemetry),patch.object(SerialWorker,'TELEMETRY_TIMEOUT',.08):
            worker=SerialWorker('FAKE',115200,events,commands);worker.start()
            try:
                while True:
                    kind,value=events.get(timeout=2)
                    self.assertNotEqual(kind,'telemetry')
                    if kind=='link_degraded':self.assertIn('控制遥测超时',value);break
            finally:commands.put(('close',[]));worker.join(2)
        self.assertFalse(worker.is_alive())

    def test_ping_loss_stops_without_disconnecting_or_replaying_run(self):
        events,commands=queue.Queue(),queue.Queue()
        sent=[]
        class LossySerial:
            def __init__(self,*a,**kw): self.buffer=b''
            def reset_input_buffer(self): pass
            def write(self,data):
                seq,body=data.decode().strip().split(' ',1); sent.append(body)
                if body != 'PING':
                    self.buffer+=(json.dumps({'type':'ack','seq':int(seq[1:]),'ok':True})+'\n').encode()
                return len(data)
            def read(self,size):
                time.sleep(.005)
                data,self.buffer=self.buffer,b''
                return data+control_bytes()
            def close(self): pass
        with patch('app.serial.Serial',LossySerial),patch.object(SerialWorker,'ACK_TIMEOUT',.05),patch.object(SerialWorker,'RECOVERY_INTERVAL',.05):
            worker=SerialWorker('FAKE',115200,events,commands); worker.start()
            seen=[]
            try:
                while True:
                    kind,value=events.get(timeout=2); seen.append(kind)
                    if kind=='link_recovered': break
                self.assertIn('link_degraded',seen)
                self.assertNotIn('disconnected',seen)
                self.assertTrue(worker.is_alive()); self.assertIn('STOP',sent)
                self.assertFalse(any(x.startswith('RUN') for x in sent))
            finally:
                commands.put(('close',[]));worker.join(2)
        self.assertFalse(worker.is_alive())

    def test_blackout_blocks_motion_and_heartbeats_and_allows_close(self):
        events,commands=queue.Queue(),queue.Queue(); sent=[]
        class SilentSerial:
            def __init__(self,*a,**kw): pass
            def reset_input_buffer(self): pass
            def write(self,data):sent.append(data.decode().strip().split(' ',1)[1]);return len(data)
            def read(self,size):time.sleep(.005);return b''
            def close(self): pass
        with patch('app.serial.Serial',SilentSerial),patch.object(SerialWorker,'ACK_TIMEOUT',.05),patch.object(SerialWorker,'RECOVERY_INTERVAL',.05):
            worker=SerialWorker('FAKE',115200,events,commands); worker.start()
            try:
                while events.get(timeout=2)[0]!='link_degraded':pass
                ping_count=sent.count('PING')
                commands.put(('send',['RUN HOLD']))
                while True:
                    kind,value=events.get(timeout=2)
                    if kind=='log' and '指令已取消' in value:break
                self.assertTrue(worker.is_alive())
                self.assertNotIn('RUN HOLD',sent);self.assertEqual(sent.count('PING'),ping_count)
            finally:
                commands.put(('close',[]));worker.join(2)
        self.assertFalse(worker.is_alive());self.assertIn('STOP',sent)

    def test_buffered_ack_is_read_before_timeout_check(self):
        events,commands=queue.Queue(),queue.Queue()
        class DelayedRead:
            def __init__(self,*a,**kw):self.buffer=b''
            def reset_input_buffer(self):pass
            def write(self,data):
                seq=data.decode().split(' ',1)[0]
                self.buffer+=(json.dumps({'type':'ack','seq':int(seq[1:]),'ok':True})+'\n').encode()
                return len(data)
            def read(self,size):
                time.sleep(.06)  # 应答已在缓冲区，只是电脑线程暂时未获调度
                data,self.buffer=self.buffer,b''
                return data+control_bytes()
            def close(self):pass
        with patch('app.serial.Serial',DelayedRead),patch.object(SerialWorker,'ACK_TIMEOUT',.03):
            worker=SerialWorker('FAKE',115200,events,commands); worker.start()
            try:
                while True:
                    kind,value=events.get(timeout=2)
                    self.assertNotEqual(kind,'link_degraded')
                    if kind=='log' and value.startswith('RX STATUS'):break
            finally:
                commands.put(('close',[]));worker.join(2)
        self.assertFalse(worker.is_alive())

    def test_project_defaults_preserve_source(self):
        with tempfile.TemporaryDirectory() as folder:
            root=Path(folder); path=root/'application/Chassis/chassis_control.h'
            path.parent.mkdir(parents=True); (root/'CMakeLists.txt').write_text('project(test)')
            original=('\ufeff// 中文注释\r\n'+''.join(f'#define {macro}   1.0f // 保留\r\n' for macro in MACROS)+
                      '#define OTHER 17\r\n').encode('utf-8')
            path.write_bytes(original)
            self.assertEqual(find_header(path),path)
            values=list(DEFAULTS); values[0]='100'; values[1]='90'; values[5]='0.123'
            before, after, changes=prepare_defaults(path,values)
            self.assertEqual(before,original); self.assertEqual(len(changes),10)
            self.assertIn(b'0.123f',after); self.assertNotIn(b'90.0f',after)
            self.assertEqual(after.count(b'\r\n'),12); self.assertTrue(after.startswith(b'\xef\xbb\xbf'))
            backup=write_defaults(path,before,after)
            self.assertEqual(backup.read_bytes(),original); self.assertEqual(path.read_bytes(),after)
            with self.assertRaises(ValueError): write_defaults(path,before,after)
            path.write_bytes(original.replace(b'CHASSIS_SPEED_KD',b'OTHER_KD'))
            with self.assertRaises(ValueError): prepare_defaults(path,values)
            path.write_bytes(original+b'#define CHASSIS_SPEED_KD 1.0f\r\n')
            with self.assertRaises(ValueError): prepare_defaults(path,values)
            path.write_bytes(original); values[5]='NaN'
            with self.assertRaises(ValueError): prepare_defaults(path,values)

    def test_confirmed_pid_persistence(self):
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'settings.json'
            values=list(DEFAULTS);values[0]='100';values[5]='0.5'
            command=setting_command(values)
            self.assertEqual(config_values(command),values)
            save_confirmed(path,command)
            self.assertEqual(json.loads(path.read_text())['skp'],'0.5')
            save_confirmed(path,setting_command(DEFAULTS))
            lines=(Path(folder)/'.motor-control-pid-history.jsonl').read_text().splitlines()
            self.assertEqual(len(lines),2)
            self.assertEqual(json.loads(lines[0])['values']['skp'],'0.5')
            with self.assertRaises(ValueError):save_confirmed(path,'STATUS')

    def test_track_rules_and_ranges(self):
        for care in range(256):
            for black in (0, care):
                self.assertEqual(rule_masks(rule_cells(care,black)),(care,black))
        self.assertEqual(mapped_mask(15,True),240)
        self.assertEqual(matched_rules(24,DEFAULT_TRACK),[0])
        self.assertEqual(matched_rules(15,DEFAULT_TRACK),[1])
        self.assertEqual(matched_rules(240,DEFAULT_TRACK),[2])
        self.assertLess(len(track_command(DEFAULT_TRACK)),230)
        for i,v in [(2,0),(3,501),(5,0),(9,100),(14,0),(16,255)]:
            data=list(DEFAULT_TRACK);data[i]=v
            with self.assertRaises(ValueError):track_command(data)
        data=list(DEFAULT_TRACK);data[17:19]=data[15:17]
        with self.assertRaises(ValueError):track_command(data)

    def test_track_v2_compatibility_and_bounds(self):
        from track_protocol import validate_track, upgrade_track_draft, MAXIMUM
        old=list(DEFAULT_TRACK[:24])
        self.assertEqual(upgrade_track_draft(old),DEFAULT_TRACK)
        self.assertEqual(upgrade_track_draft(DEFAULT_TRACK[:30]),DEFAULT_TRACK)
        with self.assertRaises(ValueError):validate_track(old)
        for index,value in ((24,49),(25,499),(26,1501),(27,180001),(28,720001),(29,99),(30,-1),(30,15001)):
            bad=list(DEFAULT_TRACK);bad[index]=value
            with self.assertRaises(ValueError):track_command(bad)
        maximum=list(MAXIMUM)
        maximum[13:23]=DEFAULT_TRACK[13:23]
        self.assertLess(len(track_command(maximum)),230)
        packet=json.loads((Path(__file__).parents[2]/'build/host-tests/track_telemetry.json').read_text())
        validate_telemetry(packet)
        for field in ('line_position','line_position_valid','correction','correction_rate','correction_accel','turn_aligned_ms'):
            bad=dict(packet);del bad[field]
            with self.assertRaises(ValueError):validate_telemetry(bad)
        bad=dict(packet);bad['version']=1
        with self.assertRaises(ValueError):validate_telemetry(bad)

    def test_real_track_packet(self):
        data=json.loads((Path(__file__).parents[2]/'build/host-tests/track_telemetry.json').read_text())
        self.assertEqual(data['kind'],'track');self.assertEqual(data['version'],3)
        self.assertTrue(track_command(data['values']).startswith('TRACK CONFIG3 '))

    def test_independent_wheel_settings(self):
        values=list(DEFAULTS); values[8]='2.5'; values[9]='1.2'; values[10]='0.01'
        command=setting_command(values)
        self.assertIn('skp=500;ski=2200;skd=0;lkp=2500;lki=1200;lkd=10',command)
        self.assertEqual(config_values(command),values)
        values[10]='1.001'
        with self.assertRaises(ValueError): setting_command(values)

    def test_settings(self):
        self.assertEqual(setting_command(DEFAULTS), 'CONFIG base=350;yaw=0;akp=1500;aki=0;akd=800;skp=500;ski=2200;skd=0;lkp=850;lki=2600;lkd=0')
        self.assertEqual(target_command('-90'), 'TARGET -90000')
        for index, value in [(0,'2001'),(0,'8.1'),(1,'NaN'),(2,'inf'),(5,'-1'),(7,'1.001'),(3,'0.0001')]:
            values=list(DEFAULTS); values[index]=value
            with self.assertRaises(ValueError): setting_command(values)

    def test_stream(self):
        packet=b'{"type":"ack","seq":4,"ok":true}\r\n'
        for split in range(len(packet)+1):
            parser=LineDecoder()
            result=parser.feed(packet[:split])+parser.feed(packet[split:])
            self.assertEqual(len(result),1)
        self.assertEqual(len(LineDecoder().feed(b'x'*3000+b'\n'+packet+packet)),2)

    def test_real_firmware_packet(self):
        data=json.loads((Path(__file__).parents[2]/'build/host-tests/control_telemetry.json').read_text())
        self.assertEqual(data['protocol'],2)
        self.assertEqual(data['kind'],'control')
        self.assertEqual(len(data['speed']),2)
        self.assertEqual(len(data['integral']),3)

    def test_rejected_config_cancels_run(self):
        events,commands=queue.Queue(),queue.Queue()
        sent=[]
        class FakeSerial:
            def __init__(self,*a,**kw): self.buffer=b''
            def reset_input_buffer(self): pass
            def write(self,data):
                seq,body=data.decode().strip().split(' ',1); sent.append(body)
                self.buffer+=(json.dumps({'type':'ack','seq':int(seq[1:]),'ok':not body.startswith('CONFIG'),'message':'STOP_FIRST'})+'\n').encode()
                return len(data)
            def read(self,size):
                time.sleep(.005); data,self.buffer=self.buffer,b''; return data
            def close(self): pass
        commands.put(('send',[setting_command(DEFAULTS),'RUN HOLD']))
        with patch('app.serial.Serial',FakeSerial):
            worker=SerialWorker('FAKE',115200,events,commands); worker.start()
            deadline=time.monotonic()+2
            while time.monotonic()<deadline:
                kind,value=events.get(timeout=2)
                if kind=='rejected': break
            commands.put(('close',[])); worker.join(2)
        self.assertFalse(worker.is_alive()); self.assertNotIn('RUN HOLD',sent); self.assertIn('STOP',sent)

    def test_missing_protocol_does_not_disconnect(self):
        events, commands = queue.Queue(), queue.Queue()
        class Device:
            def __init__(self,*a,**kw): self.buffer=b''
            def reset_input_buffer(self): pass
            def write(self,data):
                seq,body=data.decode().strip().split(' ',1)
                self.buffer+=(json.dumps(dict(type='ack',seq=int(seq[1:]),ok=True,message='OK'))+'\n').encode()
                return len(data)
            def read(self,size):
                time.sleep(.005)
                data,self.buffer=self.buffer,b''
                return b'{"type":"telemetry","kind":"control","ms":123}\n'+data+control_bytes()
            def close(self): pass
        with patch('app.serial.Serial',Device):
            worker=SerialWorker('FAKE',115200,events,commands);worker.start()
            try:
                deadline=time.monotonic()+2
                while time.monotonic()<deadline:
                    kind,value=events.get(timeout=2)
                    self.assertNotIn(kind,('error','disconnected','link_degraded'))
                    if kind=='telemetry': break
                else: self.fail('No valid telemetry after corrupt frame')
            finally: commands.put(('close',[]));worker.join(2)
        self.assertFalse(worker.is_alive())

    def test_old_protocol_disconnects(self):
        events,commands=queue.Queue(),queue.Queue()
        class OldSerial:
            def __init__(self,*a,**kw): pass
            def reset_input_buffer(self): pass
            def write(self,data): return len(data)
            def read(self,size): return b'{"type":"telemetry","protocol":1}\n'
            def close(self): pass
        with patch('app.serial.Serial',OldSerial):
            worker=SerialWorker('FAKE',115200,events,commands); worker.start(); worker.join(2)
        self.assertFalse(worker.is_alive())
        values=[]
        while not events.empty(): values.append(events.get())
        self.assertTrue(any(k=='error' and '协议版本' in v for k,v in values))

if __name__=='__main__': unittest.main()
