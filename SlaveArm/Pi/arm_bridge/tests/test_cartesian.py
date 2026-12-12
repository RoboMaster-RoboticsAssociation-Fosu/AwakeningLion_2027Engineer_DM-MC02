"""Protocol compatibility, invalid requests and telemetry round trips."""
import struct
import sys
from pathlib import Path
import unittest
sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
from h7_protocol import decode_effort_state, Parser, encode_control, decode_cartesian


class CartesianProtocol(unittest.TestCase):

    def test_motion_trip_extension(self):
        from h7_protocol import decode_motion_trip
        data=struct.pack('<4I2B2f',102,3,9,101,5,2,-1.45,-1.4)
        trip=decode_motion_trip(data)
        self.assertEqual((trip['axis'],trip['kind'],trip['event_ms']),(5,2,101))
        self.assertAlmostEqual(trip['boundary'],-1.4)
        self.assertIsNone(decode_motion_trip(data[:-1]))
        self.assertIsNone(decode_motion_trip(data[:16]+bytes([8])+data[17:]))

    def test_hold_survives_ros_exit_and_unrelated_samples(self):
        # Exercise USB parsing without a TCP operator. Losing the reader must not
        # lose the reason or start a new motion-control session.
        import json
        import socket
        import time
        from types import SimpleNamespace
        from urllib.request import urlopen
        from h7_debug_bridge import DebugBridge
        import h7_protocol as wire
        b = DebugBridge(SimpleNamespace(usb_device='/dev/null', tcp_host='127.0.0.1', tcp_port=0,
                        web_page=__file__, web_host='127.0.0.1', web_port=0))
        self.addCleanup(b.close)
        writer, reader = socket.socketpair(type=socket.SOCK_SEQPACKET)
        self.addCleanup(writer.close)
        reader.setblocking(False)
        b.fd = reader.fileno()
        self.addCleanup(reader.close)
        b.session = 123
        def send(*packets):
            # Each device reply echoes the fresh USB frame that prompted it.
            received = time.monotonic_ns()//1000
            for kind,payload in packets:
                writer.sendall(struct.pack('<BHQB',kind,15,received,0)+payload)
            b.tick()
        def fast(stamp, session, epoch, phase=3):
            return wire.WIRED_STATE, struct.pack('<3I2B6hi8h', stamp,session,epoch,phase,255,*([0]*15))+bytes(40)
        def mode(stamp, epoch, reason):
            return wire.CARTESIAN, struct.pack('<5I4B16f',stamp,123,epoch,8,1,3,0,reason<<1,255,*([0.]*16))
        def positions(stamp):
            payload=bytearray(193)
            struct.pack_into('<3I',payload,0,stamp,123,8)
            struct.pack_into('<I',payload,124,3)
            return wire.DIAGNOSTICS,payload
        send(fast(0xfffffff0,123,9))
        self.assertIsNone(b.last_impedance_hold['reason'])
        send(mode(0xfffffff2,9,6),positions(0xfffffff3))
        self.assertIsNone(b.last_impedance_hold['reason'])
        send(mode(0xfffffff4,9,5),positions(0xfffffff4))
        confirmed=dict(b.last_impedance_hold)
        self.assertEqual((confirmed['time_ms'],confirmed['diagnostic_ms'],confirmed['reason']),
                         (0xfffffff0,0xfffffff4,5))
        send(mode(0xfffffff6,9,6),positions(0xfffffff6))
        send(positions(0xfffffff8),fast(2,123,10,1),fast(3,125,10))
        with urlopen(f'http://127.0.0.1:{b.web.http.server_port}/api/arm',timeout=1) as response:
            observed=json.load(response)
        self.assertEqual(observed['last_impedance_hold'],confirmed)
        self.assertNotIn('cartesian',observed['feedback'])
        self.assertIsNone(b.peer)
        self.assertIsNone(b.impedance_session.child)
        send(fast(16,123,10),fast(0xfffffff9,123,9))
        self.assertEqual((b.last_impedance_hold['epoch'],b.last_impedance_hold['reason']),(10,None))
        send(mode(20,10,0),positions(20))
        send(mode(24,10,6),positions(24))
        self.assertEqual(b.last_impedance_hold['reason'],6)

    def test_history_pressure_preserves_fault_and_motion(self):
        from h7_debug_bridge import DebugBridge
        from collections import deque
        b=DebugBridge.__new__(DebugBridge)
        b.history=deque([dict(time_ms=0,faults=[dict(code=123)])])
        b.history_dropped=0
        for t in range(1,310):
            b.queue_history(dict(time_ms=t))
        self.assertEqual(b.history_dropped,255)
        self.assertEqual(len(b.history),55)
        self.assertTrue(b.history[1]['history_gap'])
        self.assertEqual(b.history[0]['faults'][0]['code'],123)
        self.assertEqual(b.history[-1]['time_ms'],309)

    def test_motion_socket_expiry_keeps_acknowledged_web_remote(self):
        import socket
        import time
        from types import SimpleNamespace
        from h7_debug_bridge import DebugBridge
        from h7_web_remote import WebRemoteState
        b=DebugBridge(SimpleNamespace(usb_device='/dev/null',tcp_host='127.0.0.1',tcp_port=0,
                      web_page=__file__,web_host='127.0.0.1',web_port=0))
        self.addCleanup(b.close)
        now=time.monotonic()
        b.web_state=WebRemoteState(clock=lambda:now)
        b.web_state.observe(dict(usb_feedback_live=True,remote={'physical_live':False}))
        page=b.web_state.attach()
        b.web_state.acknowledge(page,b.web_state.read(page)['event'])
        original=b.web_state.controller
        with socket.create_connection(b.listener.getsockname(),timeout=.5):
            deadline=time.monotonic()+1.
            while b.peer is None and time.monotonic()<deadline:
                b.receive_requests(now)
                b.send_feedback(now)
                time.sleep(.001)
            self.assertIsNotNone(b.peer)
            for _ in range(4):
                now+=.08
                b.web_state.acknowledge(page,b.web_state.read(page)['event'])
            b.receive_requests(now)
            b.send_feedback(now)
        self.assertIsNone(b.peer)
        self.assertEqual(b.wire_command['action'],'stop')
        self.assertEqual(b.web_state.take_packet()['controller'],original)
        self.assertTrue(b.web_state.read(page)['can_input'])

    def test_remote_authority_change_does_not_disconnect_or_replay_input(self):
        from h7_web_remote import WebRemoteState
        now=1.
        web=WebRemoteState(clock=lambda:now)
        page=web.attach()
        web.observe(dict(usb_feedback_live=True,remote={'physical_live':False}))
        web.acknowledge(page,web.read(page)['event'])
        web.observe(dict(usb_feedback_live=True,remote={'physical_live':True}))
        web.update(page,'wheel',140)
        self.assertFalse(web.read(page)['can_input'])
        self.assertEqual(web.controls['wheel'],0)
        web.observe(dict(usb_feedback_live=True,remote={'physical_live':False}))
        self.assertTrue(web.read(page)['can_input'])
        self.assertEqual(web.controls['wheel'],0)
        now+=.51
        self.assertTrue(web.read(page)['input_backoff'])
        self.assertFalse(web.read(page)['can_input'])
        now+=.50
        with self.assertRaisesRegex(ValueError,'disconnected'):
            web.read(page)
        self.assertFalse(web.controller)

    def test_wide_roll3_keeps_turns(self):
        from h7_protocol import WIRED_STATE
        for code in (-100000,100000):
            payload=struct.pack('<3I2B6hi8h',1,2,3,2,255,*range(6),code,*range(7),5000)
            state=decode_effort_state(payload+bytes(40),WIRED_STATE)
            self.assertEqual(state['position'][6:],[code/5000,.5])
            self.assertEqual(state['velocity_rad_s'],[v/1000 for v in range(7)])

    def test_packet(self):
        ref=dict(action='cartesian_reference',session=1,request_id=2,epoch=3,revision=4,feedback_ms=100,
                 pose=[0,0,.3,0,0,0,1],twist=[0]*6,stiffness=[400]*3+[4]*3,damping=[36]*3+[1]*3,
                 payload_kg=.4,opening=.5)
        packet=encode_control(ref,16)
        parser=Parser()
        self.assertEqual(parser.feed(packet[:95]),[])
        kind,seq,payload=parser.feed(packet[95:])[0]
        self.assertEqual((kind,seq,len(payload)),(32,16,130))
        self.assertEqual(struct.unpack_from('<IIBB3I',payload),(1,2,11,0,3,100,4))
        for edit in [dict(epoch=0),dict(opening=1.1),dict(pose=[0]*7),dict(twist=[float('nan')]*6)]:
            with self.assertRaises(ValueError):encode_control(dict(ref,**edit),2)
        base=struct.pack('<5I4B16f',100,1,3,2,4,2,4,1,255,*range(16))
        obs=decode_cartesian(base)
        self.assertEqual((obs['accepted'],obs['braking'],obs['sent'][7],obs['cap'][0]),(2,4,7.,8.))

    def test_joint_effort_and_fast_observation(self):
        command=dict(action='joint_effort',session=3,request_id=19,epoch=8,feedback_ms=41,
                     revision=2,joint_nm=[-54,120,.5,-.5,3,-2,1])
        wire=encode_control(command,17)
        self.assertEqual(len(wire),48)
        _,_,data=Parser().feed(wire)[0]
        self.assertEqual(struct.unpack('<IIBB3I7hH',data),
                         (3,19,12,0,8,41,2,-10800,24000,100,-100,600,-400,200,65535))
        for invalid in (dict(opening=1.1),dict(joint_nm=[float('nan')]*7),dict(joint_nm=[170]*7)):
            with self.assertRaises(ValueError):
                encode_control(dict(command,**invalid),17)
        data=struct.pack('<3I2B6hi8h',41,3,8,2,255,*([-7000]*7),*([250]*7),-12)+bytes(40)
        state=decode_effort_state(data)
        self.assertEqual(state['position'],[-1.4]*7+[-.0012])
        self.assertEqual(state['velocity_rad_s'],[.25]*7)
