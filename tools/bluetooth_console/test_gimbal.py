import json
import queue
import time
import tkinter as tk
import unittest
from pathlib import Path
from unittest.mock import patch
from app import App, SerialWorker
from gimbal_ui import gimbal_config
from protocol import validate_telemetry
from test_console import control_bytes


def packet(axis=0, ms=100):
    return dict(type='telemetry',protocol=2,kind='gimbal',axis=axis,ms=ms,state=3,fault=0,
                zero=1,home=0,home_status=0,valid=1,enabled=1,stopped=0,reached=0,position=1000,target=10000,error=9000,
                speed=2000,output=1800,command=2,age=5,sample=10,dt=20,rx=200,tx=40,frames=40,
                timeouts=0,values=[200,0,0,5000,500,-90000,90000])


class GimbalTests(unittest.TestCase):
    def test_real_firmware_packet(self):
        data=json.loads((Path(__file__).parents[2]/'build/host-tests/gimbal_telemetry.json').read_text())
        validate_telemetry(data)
        self.assertEqual(data['kind'],'gimbal')

    def test_commands_and_validation(self):
        self.assertEqual(gimbal_config(1,['0.2','0','0','5','0.5','-90','90']),
                         'GIMBAL 1 CONFIG 200,0,0,5000,500,-90000,90000')
        for values in (['nan','0','0','5','0.5','-90','90'],['.2','0','0','0','0.5','-90','90']):
            with self.assertRaises(ValueError):gimbal_config(0,values)
        validate_telemetry(packet())
        for key,value in [('axis',2),('state',9),('valid',2),('home_status',16),('values',[1,2])]:
            data=packet();data[key]=value
            with self.assertRaises(ValueError):validate_telemetry(data)

    def test_widgets_and_axis_commands(self):
        root=tk.Tk();root.withdraw();errors=[]
        root.report_callback_exception=lambda *args:errors.append(args)
        try:
            with patch.object(App,'refresh_ports'),patch.object(App,'load_settings'),patch('track_ui.TrackPanel.load'):
                app=App(root,demo=True)
            app.connected=True
            app.gimbal_panel.open();root.update()
            for axis in (0,1):
                app.telemetry(packet(axis))
                app.telemetry(packet(axis,200))
            self.assertEqual(len(app.gimbal_panel.canvases),4)
            app.gimbal_panel.send(0,'REL',90)
            self.assertEqual(app.commands.get_nowait(),('send',['GIMBAL 0 REL 90000']))
            app.gimbal_panel.send(1,'JOG',-1)
            self.assertEqual(app.commands.get_nowait(),('send',['GIMBAL 1 JOG -2000,3000']))
            app.gimbal_panel.send(1,'STOP')
            self.assertEqual(app.commands.get_nowait(),('axis_stop',['GIMBAL 1 STOP']))
            with patch('app.messagebox.askyesno',return_value=True):app.reset_board()
            self.assertEqual(app.commands.get_nowait(),('reset',[]))
            app.gimbal_panel.copy(1)
            self.assertEqual(app.gimbal_panel.fields[1][5].get(),'-90')
            app.gimbal_panel.window.destroy();app.gimbal_panel.open();root.update()
            app.gimbal_panel.invalidate();self.assertEqual(app.gimbal_panel.latest,[None,None])
            self.assertEqual(errors,[])
        finally:
            for timer in root.tk.call('after','info'):root.after_cancel(timer)
            root.destroy()

    def test_reset_cancels_queued_motion(self):
        events,commands=queue.Queue(),queue.Queue();sent=[]
        class Device:
            def __init__(self,*args,**kwargs):self.buffer=b''
            def reset_input_buffer(self):pass
            def write(self,data):
                seq,command=data.decode().strip().split(' ',1);sent.append(command)
                self.buffer+=(json.dumps({'type':'ack','seq':int(seq[1:]),'ok':True,'message':'RESETTING' if command=='RESET' else 'OK'})+'\n').encode()
                return len(data)
            def read(self,size):
                time.sleep(.005);data,self.buffer=self.buffer,b'';return data+control_bytes()
            def close(self):pass
        with patch('app.serial.Serial',Device):
            commands.put(('send',['GIMBAL 0 REL 90000']))
            commands.put(('reset',[]))
            worker=SerialWorker('FAKE',115200,events,commands);worker.start()
            try:
                deadline=time.monotonic()+2
                while time.monotonic()<deadline:
                    kind,value=events.get(timeout=2)
                    if kind=='board_reset':break
                else:self.fail('No reset ACK')
                self.assertIn('RESET',sent)
                self.assertNotIn('GIMBAL 0 REL 90000',sent)
                commands.put(('send',['GIMBAL 1 REL -90000']))
                deadline=time.monotonic()+1
                while time.monotonic()<deadline:
                    kind,value=events.get(timeout=1)
                    if kind=='log' and '复位中' in value:break
                self.assertNotIn('GIMBAL 1 REL -90000',sent)
            finally:commands.put(('close',[]));worker.join(2)
        self.assertFalse(worker.is_alive())

if __name__=='__main__':unittest.main()
