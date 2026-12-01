"""Actual client IO/producer against a loopback software peer; no serial device or robot.

Only the CoRig producer scheduling boundary is supplied by this fixture. Native
CoRig service/recorder propagation is separately verified through its real API.
"""
import copy
import importlib.util
import json
from pathlib import Path
import socket
import threading
import time
import unittest


def load_client():
    spec=importlib.util.spec_from_file_location('left_client',Path(__file__).resolve().parents[1]/'tools/corig_left_arm_v1/left_arm.py')
    client=importlib.util.module_from_spec(spec);spec.loader.exec_module(client)
    return client


class ProducerContext:
    """Host-only scheduler boundary; the production producer and network code remain unchanged."""
    def __init__(self):
        self.ended=threading.Event();self.outputs=[];self.threads=[]
    def background(self,function,*args,**kwargs):
        thread=threading.Thread(target=function,args=(self,*args),daemon=True)
        self.threads.append(thread);thread.start()
    def cancelled(self):return self.ended.is_set()
    def checkpoint(self):pass
    def sleep(self,seconds):self.ended.wait(seconds)
    def publish(self,output):self.outputs.append(copy.deepcopy(output))
    def stop(self):
        self.ended.set()
        for thread in self.threads:thread.join(timeout=2)


class ClientTests(unittest.TestCase):
    def test_no_implicit_connection(self):
        client=load_client();state={};context=ProducerContext()
        client.on_start(context)
        try:
            result=client.process({'__context__':{'time':0.0}},state)
            self.assertFalse(state['connected']);self.assertIsNone(client._socket)
            self.assertNotIn('samples',result);self.assertFalse(context.outputs)
        finally:
            client.on_stop(context);context.stop()

    def test_history_burst_and_units(self):
        client=load_client();context=ProducerContext();client.on_start(context)
        listener=socket.socket();listener.bind(('127.0.0.1',0));listener.listen(1);listener.settimeout(2)
        received=[];errors=[];ended=threading.Event()
        def peer():
            try:
                connection,_=listener.accept()
                with connection:
                    connection.settimeout(.1);pending=bytearray();sent=False
                    while not ended.is_set():
                        try:data=connection.recv(4096)
                        except socket.timeout:continue
                        if not data:break
                        pending.extend(data)
                        while b'\n' in pending:
                            line,_,rest=pending.partition(b'\n');pending[:]=rest
                            command=json.loads(line);received.append(command)
                            if command['action']=='axis_target' and not sent:
                                sent=True;packets=[]
                                for index in range(64):
                                    feedback={'session':123,'time_ms':1000+index*10,'sample_time_s':1+index*.01,
                                        'sample_fresh':index==63,'position':[index*.01]*7+[None],
                                        'grip_motor_torque_nm':.1,'valid_mask':127,'flags':3}
                                    packets.append({'v':1,'kind':'sample','feedback':feedback})
                                packets.append(packets[-1]) # Duplicate identity must not produce a second record.
                                packets.append({'v':1,'kind':'status','usb_feedback_live':True,'feedback':feedback,'owner':'OFFLINE TEST PEER'})
                                connection.sendall(b''.join(json.dumps(packet).encode()+b'\n' for packet in packets))
            except (OSError,ValueError) as error:
                if not ended.is_set():errors.append(error)
        thread=threading.Thread(target=peer,daemon=True);thread.start();state={}
        try:
            client.action_connect({'args':{'host':'127.0.0.1','port':listener.getsockname()[1]}},state)
            deadline=time.monotonic()+3
            while not client.action_read_status({},state)['result'].get('connected') and time.monotonic()<deadline:time.sleep(.005)
            client.action_command({'args':{'action':'axis_target','joint':7,'value':-1.25,
                }},state)
            while len(context.outputs)<64 and time.monotonic()<deadline:time.sleep(.005)
            self.assertEqual(len(context.outputs),64)
            target=next(item for item in received if item['action']=='axis_target')
            self.assertEqual(target['joint'],7);self.assertEqual(target['value'],-1.25)
            self.assertNotIn('joint_rad',target);self.assertNotIn('opening',target)
            self.assertEqual(received[0]['action'],'stop')
            samples=[output['samples'] for output in context.outputs]
            self.assertEqual([sample['values']['time_ms'] for sample in samples],list(range(1000,1640,10)))
            self.assertAlmostEqual(samples[-1]['time']-samples[0]['time'],.63)
            self.assertNotIn('grip.position',samples[0]['values'])
            client.on_pause(context)
            self.assertFalse(client.action_read_status({},state)['result']['connected']);self.assertIsNone(client._socket)
            self.assertFalse(client._tx)
        finally:
            ended.set();client.on_stop(context);context.stop();thread.join(timeout=2);listener.close()
        self.assertFalse(errors)

    def test_gap_and_time_reset_are_visible(self):
        client=load_client()
        first=client._sample_output({'session':1,'time_ms':100,'sample_time_s':.1,'position':[0.0]*8})
        client._interrupted=True
        second=client._sample_output({'session':2,'time_ms':10,'sample_time_s':.01,'position':[0.0]*8})
        self.assertEqual(second['values']['stream_gap'],1)
        self.assertGreater(second['time'],first['time'])
        with self.assertRaises(ValueError):
            client._sample_output({'session':2,'time_ms':5,'sample_time_s':.005})

    def test_home_request_contains_nine_validated_values(self):
        client=load_client();state={};client._socket,peer=socket.socketpair()
        home=dict(home_speed_rad_s=.3,home_acceleration_rad_s2=.6,grip_torque_limit_nm=1.,
                  contact_torque_nm=.4,contact_speed_rad_s=.02,home_max_travel_rad=2.,
                  level_speed_rad_s=.2,contact_duration_ms=100,home_timeout_ms=5000)
        try:
            client.action_command({'args':dict(home,action='home')},state)
            request=json.loads(client._tx.decode());client._tx.clear()
            self.assertEqual(request['home_parameters'],home)
            with self.assertRaises(ValueError):
                client.action_command({'args':dict(home,action='home',contact_torque_nm=2.)},state)
            self.assertFalse(client._tx)
        finally:
            client._socket.close();client._socket=None;peer.close()

    def test_motor_and_center_pair_actions_keep_units_and_ownership(self):
        client=load_client();state={}
        client._socket,peer=socket.socketpair()
        limits={}
        try:
            # No feedback for Yaw or any other axis is needed to serialize one selected target.
            for joint in range(8):
                client.action_command({'args':dict(limits,action='axis_target',joint=joint,value=-1.25)},state)
                target=json.loads(client._tx.decode());client._tx.clear()
                self.assertEqual((target['action'],target['joint'],target['value']),('axis_target',joint,-1.25))
                self.assertNotIn('joint_rad',target);self.assertNotIn('opening',target)
                self.assertFalse(set(target) & {'speed_rad_s','acceleration_rad_s2','torque_limit_nm'})
            for action,key,value in (('opening','opening',0.4),('coupled_roll','value',2.5)):
                client.action_command({'args':dict(limits,action=action,**{key:value})},state)
                command=json.loads(client._tx.decode());client._tx.clear()
                self.assertEqual(command['action'],action);self.assertEqual(command[key],value)
                self.assertNotIn('joint_rad',command);self.assertNotIn('joint',command)
            request_id=client._current['request_id']
            for changes in ({'joint':8},{'value':float('nan')},{'action':'opening','opening':1.1},
                            {'action':'target','joint_rad':[0]*7},{'action':'home'}):
                with self.subTest(changes=changes),self.assertRaises(ValueError):
                    client.action_command({'args':dict(dict(limits,action='axis_target',joint=1,value=1),**changes)},state)
                self.assertFalse(client._tx);self.assertEqual(client._current['request_id'],request_id)
        finally:
            client.action_disconnect({},state);peer.close()


if __name__ == '__main__':
    unittest.main()
