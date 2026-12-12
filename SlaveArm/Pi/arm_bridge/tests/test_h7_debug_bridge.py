"""Real standalone process/TCP/PTY tests; synthetic device replies never touch hardware."""
import json
import os
from pathlib import Path
import pty
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
import h7_protocol as wire
from h7_debug_bridge import JointStillness


class DebugBridgeTests(unittest.TestCase):
    def test_stillness_uses_device_time_and_joint_displacement(self):
        settle = JointStillness()
        sample = dict(session=1, sample_fresh=True, motion_feedback_mask=255,
                      position=[0.] * 8, velocity_rad_s=[.0305] * 8)
        for tick in range(15):
            sample['sample_time_s'] = tick * .01
            stationary = settle.update(sample)
        self.assertTrue(stationary)
        for tick in range(15, 31):
            sample['sample_time_s'] = tick * .01
            sample['position'] = [.0004 * (tick - 14)] + [0.] * 7
            stationary = settle.update(sample)
        self.assertFalse(stationary)
        sample['sample_time_s'] += .07
        self.assertFalse(settle.update(sample))
        sample['session'] = 2
        self.assertFalse(settle.update(sample))

    def test_sparse_motor_targets_pair_boundary_and_leases(self):
        """Yaw and the other RS05 may be absent for motor tests; center operations require both."""
        master, slave = pty.openpty()
        os.set_blocking(master, False)
        listener = socket.socket(); listener.bind(('127.0.0.1',0))
        port = listener.getsockname()[1]; listener.close()
        ended = threading.Event()
        commands = []
        home_payloads = []
        timed_payloads = []
        effort_payloads = []
        device = dict(flags=3, links=[2]+[4]*7, errors=[1]+[0]*7, replies=True, sampling=False)
        def peer():
            parser = wire.Parser(); stamp = 0
            while not ended.is_set():
                try: data=os.read(master,4096)
                except BlockingIOError: data=b''
                except OSError: break
                for kind, sequence, payload in parser.feed(data):
                    if kind!=wire.CONTROL: continue
                    if payload[8]==wire.ACTIONS['joint_effort']:
                        effort_payloads.append(struct.unpack('<IIBB3I7hH',payload))
                        fields=struct.unpack_from('<IIBB',payload)
                    else:
                        fields=struct.unpack('<IIBB8f',payload[:42])
                    commands.append(fields)
                    if fields[2]==5: home_payloads.append(payload)
                    if fields[2]==9: timed_payloads.append(payload)
                    if not device['replies']: continue
                    stamp+=10
                    feedback=bytearray(193)
                    full = device['sampling']
                    struct.pack_into('<IIIBBB',feedback,0,stamp,fields[0],fields[1],0,device['flags'],255 if full else 126)
                    struct.pack_into('<8f',feedback,15,0. if full else float('nan'),*([0.0]*6),0.4 if device['flags']&4 else float('nan'))
                    struct.pack_into('<f',feedback,79,0.2)
                    feedback[91:99] = bytes(device['links'])
                    feedback[99] = sum((1 << i) for i, error in enumerate(device['errors']) if error)
                    struct.pack_into('<IBBBB',feedback,100,1,1,1,0,0)
                    struct.pack_into('<II',feedback,120,0x80000000 if full else 0,3)
                    struct.pack_into('<8f',feedback,128,*([0. if full else .125]*8))
                    struct.pack_into('<8f',feedback,160,*([-1.25]*8))
                    feedback[192]=0xFF if full else 0xFE
                    if full:
                        mode = int(fields[-1]) if fields[2] == wire.ACTIONS['torque_mode'] else 0
                        torque = struct.pack('<IIBB24f', stamp, fields[0], mode, 255,
                                             *([1.0] * 8 + [2.0] * 8 + [3.0] * 8))
                        kind = wire.SELECTED_TORQUE if mode >= 16 else wire.TORQUE
                        packet = struct.pack('<2sBBHH', b'\xa5\x5a', 1, kind, len(torque), sequence) + torque
                        os.write(master, packet + struct.pack('<H', wire.crc16(packet)))
                        terms = struct.pack('<IIB16f', stamp, fields[0], 255, *([.25]*8 + [-.125]*8))
                        packet = struct.pack('<2sBBHH', b'\xa5\x5a', 1, wire.DYNAMICS, len(terms), sequence) + terms
                        os.write(master, packet + struct.pack('<H', wire.crc16(packet)))
                    fault = device.pop('fault', None)
                    if fault is not None:
                        error = struct.pack('<IIII',fields[0], fields[1], 1, fault)
                        packet = struct.pack('<2sBBHH',b'\xa5\x5a',1,wire.FAULT,len(error),sequence)+error
                        # Duplicate one event to verify that the bridge forwards it once.
                        packet += struct.pack('<H',wire.crc16(packet))
                        os.write(master,packet+packet)
                        mode=struct.pack('<5I4B16f',stamp,fields[0],77,fields[1],1,1,0,0,0,*([0.]*16))
                        os.write(master,wire.stream_frame((wire.CARTESIAN,mode),sequence))
                    frame=struct.pack('<2sBBHH',b'\xa5\x5a',1,wire.DIAGNOSTICS,len(feedback),sequence)+feedback
                    os.write(master,frame+struct.pack('<H',wire.crc16(frame)))
                time.sleep(0.002)
        thread=threading.Thread(target=peer);thread.start()
        with tempfile.TemporaryFile(mode='w+') as log:
            process=subprocess.Popen([sys.executable,str(ROOT/'scripts/h7_debug_bridge.py'),
                '--usb-device',os.ttyname(slave),'--tcp-host','127.0.0.1','--tcp-port',str(port),
                '--web-host','127.0.0.1','--web-port','0'],stdout=log,stderr=log)
            client=None
            try:
                deadline=time.monotonic()+3
                while time.monotonic()<deadline:
                    try: client=socket.create_connection(('127.0.0.1',port),timeout=.1);break
                    except OSError: time.sleep(.02)
                self.assertIsNotNone(client)
                client.settimeout(.1);buffer=bytearray()
                def exchange(message, condition, seconds=3):
                    client.sendall(json.dumps(message).encode()+b'\n')
                    deadline=time.monotonic()+seconds;heartbeat=0.0;latest={}
                    while time.monotonic()<deadline:
                        now=time.monotonic()
                        if now-heartbeat>.05:
                            client.sendall(json.dumps(dict(v=1,id=message['id'],action='heartbeat')).encode()+b'\n');heartbeat=now
                        try: buffer.extend(client.recv(16384))
                        except socket.timeout: pass
                        while b'\n' in buffer:
                            line,_,rest=buffer.partition(b'\n');buffer[:]=rest
                            packet=json.loads(line)
                            if packet.get('kind')=='status': latest=packet
                            if (packet.get('feedback') or {}).get('faults') and condition(packet):
                                return packet
                        if condition(latest): return latest
                    self.fail((message,latest,commands[-4:]))
                def send(identifier,action,**kwargs): return dict(v=1,id=identifier,action=action,**kwargs)
                limits={}  # Motion settings cannot be supplied by this transport.
                state=exchange(send(1,'stop'),lambda s:s.get('usb_feedback_live'))
                self.assertEqual(state['mode'],'single_axis_debug')
                first=len(commands)
                exchange(send(2,'axis_target',joint=2,value=1.2,**limits),lambda _:any(x[2:4]==(8,4) for x in commands[first:]))
                motor=[x for x in commands[first:] if x[2]==8]
                device['fault'] = 0x01203031
                fault = exchange(send(2,'heartbeat'), lambda packet: bool(
                    (packet.get('feedback') or {}).get('faults')))
                self.assertEqual([(event['request_id'], event['code'])
                                  for event in fault['feedback']['faults']], [(2, 0x01203031)])
                self.assertAlmostEqual(motor[-1][11],1.2,places=6)
                self.assertEqual(motor[-1][4:11],(0.0,)*7)
                # A changed payload with the same external id cannot replay a new action.
                first=len(commands)
                exchange(send(2,'axis_target',joint=3,value=9,**limits),lambda _:any(x[2]==8 for x in commands[first:]))
                self.assertTrue(all(x[2]!=8 or x[3]==4 for x in commands[first:]))
                first=len(commands)
                exchange(send(3,'axis_target',joint=0,value=1,**limits),lambda s:'未就绪' in s.get('owner',''))
                self.assertFalse(any(x[2]==8 and x[3]==1 for x in commands[first:]))
                device['links'][7]=2; time.sleep(.07)
                first=len(commands)
                exchange(send(4,'axis_target',joint=6,value=2,**limits),lambda _:any(x[2:4]==(8,64) for x in commands[first:]))
                device['links'][7]=4;device['links'][6]=2;time.sleep(.07)
                first=len(commands)
                exchange(send(5,'axis_target',joint=7,value=-2,**limits),lambda _:any(x[2:4]==(8,128) for x in commands[first:]))
                exchange(send(6,'coupled_roll',value=1,**limits),lambda s:'未就绪' in s.get('owner',''))
                device['links'][6]=4;time.sleep(.07)
                first=len(commands)
                exchange(send(7,'coupled_roll',value=1,**limits),lambda _:any(x[2:4]==(0,64) for x in commands[first:]))
                exchange(send(8,'opening',opening=.3,**limits),lambda s:'记录闭合' in s.get('owner',''))
                device['flags']=7;time.sleep(.07);first=len(commands)
                exchange(send(9,'opening',opening=.3,**limits),lambda _:any(x[2:4]==(0,128) for x in commands[first:]))
                device['flags']=2;time.sleep(.07);first=len(commands)
                exchange(send(10,'axis_target',joint=1,value=1,**limits),lambda s:'SW2' in s.get('owner',''))
                self.assertFalse(any(x[2]==8 for x in commands[first:]))
                first=len(commands)
                exchange(send(11,'set_zero',mask=2),lambda _:any(x[2]==6 for x in commands[first:]))
                exchange(send(11,'set_zero',mask=2),lambda _:len(commands)>first+4)
                self.assertEqual(len([x for x in commands[first:] if x[2]==6]),1)
                device['flags']=3;time.sleep(.07);first=len(commands)
                exchange(send(12,'axis_target',joint=1,value=.5,**limits),lambda _:any(x[2:4]==(8,2) for x in commands[first:]))
                home=dict(home_speed_rad_s=.3,home_acceleration_rad_s2=.6,grip_torque_limit_nm=1.,
                    contact_torque_nm=.4,contact_speed_rad_s=.02,home_max_travel_rad=2.,level_speed_rad_s=.2,
                    contact_duration_ms=100,home_timeout_ms=5000)
                exchange(send(13,'home',home_parameters=home),lambda _:bool(home_payloads))
                self.assertEqual(len(home_payloads[-1]),42)
                device.update(flags=7, links=[4]*8, errors=[0]*8, sampling=True)
                exchange(send(14,'stop'),lambda status: (status.get('feedback') or {}).get('motion_feedback_mask')==255)
                first=len(commands)
                waypoint=dict(joint=6,start=[0.]*7,opening=.4)
                exchange(send(15,'sample_waypoint',value=.05,**waypoint),
                         lambda status:'0.02 rad' in status.get('owner',''))
                self.assertFalse(any(item[2]==0 for item in commands[first:]))
                rejection = exchange(send(15,'heartbeat'), lambda status:
                                     bool((status.get('feedback') or {}).get('bridge_rejection')))
                self.assertEqual(rejection['feedback']['request_id'], 15)
                self.assertIn('0.02 rad', rejection['feedback']['bridge_rejection'])
                first=len(commands)
                exchange(send(16,'sample_waypoint',value=.02,**waypoint),
                         lambda _:any(item[2:4]==(0,64) for item in commands[first:]))
                motion=next(item for item in commands[first:] if item[2:4]==(0,64))
                self.assertAlmostEqual(motion[10],.02,places=6)
                exchange(send(17,'stop'), lambda status:
                         (status.get('feedback') or {}).get('joints_still') is True)
                first = len(commands)
                # 20 ms nominal rate: omit the samples at 20 and 40 ms.
                def reference(identifier, stamp, value, speed):
                    client.sendall(json.dumps(send(identifier, 'timed_reference',
                        trajectory_time_ms=stamp, joint_rad=[value]*7,
                        joint_velocity_rad_s=[speed]*7)).encode() + b'\n')

                reference(18, 0, 0., 0.)
                time.sleep(.060)
                reference(19, 60, .001, .03)
                deadline = time.monotonic() + .085
                while time.monotonic() < deadline and not any(
                        struct.unpack_from('<I', payload, 42)[0] == 60 for payload in timed_payloads):
                    time.sleep(.002)
                stamps = [struct.unpack_from('<I', payload, 42)[0] for payload in timed_payloads]
                self.assertIn(0, stamps)
                self.assertIn(60, stamps)
                self.assertFalse(any(item[2] == 1 for item in commands[first:] if item[1] > commands[first][1]))
                latest = timed_payloads[-1]
                self.assertAlmostEqual(struct.unpack_from('<f', latest, 46)[0], .03, places=6)
                timed_out = exchange(send(19,'heartbeat'), lambda status:
                                     '100 ms' in status.get('owner',''))
                self.assertIn('100 ms', timed_out['owner'])
                # Status announces cancellation on enqueue. Wait for its independent USB receipt.
                deadline=time.monotonic()+.10
                while time.monotonic()<deadline and not any(item[2]==1 for item in commands[first:]):
                    time.sleep(.001)
                self.assertTrue(any(item[2] == 1 for item in commands[first:]))
                mode = exchange(send(20, 'torque_mode', mode=2), lambda status:
                                ((status.get('feedback') or {}).get('torque') or {}).get('mode') == 2)
                observed = mode['feedback']['torque']
                self.assertEqual(observed['time_ms'], mode['feedback']['time_ms'])
                self.assertEqual(observed['output_nm'], [3.0] * 8)
                self.assertTrue(any(item[2] == 10 and item[-1] == 2.0 for item in commands))
                for mask in range(16):
                    observation = exchange(send(21+mask, 'torque_mode', mode=16+mask), lambda status:
                        ((status.get('feedback') or {}).get('torque') or {}).get('mode') == 16+mask)
                    terms = observation['feedback']['torque']
                    self.assertEqual(terms['friction_nm'], [.25]*8)
                    self.assertEqual(terms['inertia_nm'], [-.125]*8)
                device.update(flags=3, links=[2]+[4]*7, errors=[1]+[0]*7, sampling=False)
                first=len(commands);client.close();client=None;time.sleep(.15)
                self.assertTrue(any(x[2]==1 for x in commands[first:]))
                self.assertTrue(all(x[2]!=8 for x in commands[first+2:]))
                # HTTP can block longer than the deliberately short TCP lease on the Pi.
                # Check it after explicit TCP disconnection, not as an accidental missing heartbeat.
                with urlopen('http://127.0.0.1:%d/api/state'%state['web_port']) as response:
                    self.assertTrue(json.load(response)['usb_feedback_live'])
                with urlopen('http://127.0.0.1:%d/api/arm'%state['web_port']) as response:
                    observation=json.load(response)
                    self.assertTrue(observation['usb_feedback_live'])
                    self.assertEqual(observation['feedback']['motion_feedback_mask'], 0xFE)
                    self.assertEqual(observation['feedback']['feedback_torque_nm'][2], -1.25)
                    self.assertIsNone(observation['feedback']['velocity_rad_s'][0])
                base = 'http://127.0.0.1:%d/api/weighing' % state['web_port']
                with urlopen(base) as response:
                    batch = json.load(response)
                self.assertEqual(len(batch['frames']), 1)
                cursor = batch['frames'][0]['ms']
                time.sleep(.08)
                with urlopen(f"{base}?session={batch['session']}&after={cursor}") as response:
                    block = json.load(response)
                times = [frame['ms'] for frame in block['frames']]
                self.assertTrue(times and min(times) > cursor)
                self.assertEqual(times, sorted(set(times)))
                self.assertFalse(block['gap'])
                self.assertTrue(all(f['feedback_torque_nm'][0] is None for f in block['frames']))
                self.assertTrue(all(x[2] == 1 for x in commands[first+2:]))
                # Compact peers receive independent status and a 20 ms sample cadence.
                client=socket.create_connection(('127.0.0.1',port),timeout=.2)
                client.settimeout(.06)
                buffer.clear()
                compact=exchange(send(1,'stop',feedback_stream='compact'),
                                 lambda packet: packet.get('feedback_in_samples'))
                self.assertNotIn('feedback', compact)
                self.assertNotIn('remote', compact)
                samples=[]
                deadline=time.monotonic()+1.2
                while len(samples)<8 and time.monotonic()<deadline:
                    client.sendall(json.dumps(send(1,'heartbeat')).encode()+b'\n')
                    try: buffer.extend(client.recv(8192))
                    except TimeoutError: continue
                    while b'\n' in buffer:
                        line,_,rest=buffer.partition(b'\n');buffer[:]=rest
                        packet=json.loads(line)
                        if packet['kind']=='sample':
                            samples.append(packet['feedback']['time_ms'])
                self.assertGreaterEqual(len(samples), 8)
                self.assertTrue(all(b-a>=20 for a,b in zip(samples,samples[1:])),samples)
                client.close();client=None;time.sleep(.04)
                bad=socket.create_connection(('127.0.0.1',port),timeout=.2)
                bad.sendall(b'[]\n');time.sleep(.06);bad.close()
                self.assertIsNone(process.poll())
            finally:
                if client is not None: client.close()
                process.terminate();process.wait(timeout=3)
                ended.set();thread.join(timeout=2)
                os.close(master);os.close(slave)
                log.seek(0);output=log.read()
                self.assertEqual(process.returncode,0,output)
        print('PASS real standalone TCP/PTY, missing Yaw, independent RS05, center pair gate, zero once and disconnect STOP')


if __name__=='__main__': unittest.main()
