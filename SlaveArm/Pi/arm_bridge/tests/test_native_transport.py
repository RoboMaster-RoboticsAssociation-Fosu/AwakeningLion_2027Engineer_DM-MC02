"""Drive the installed USB reactor through Linux PTYs and the actual record socket."""
import os
import pty
import select
import socket
import struct
import sys
import time
import unittest
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'scripts'))
from arm_usb_port import Port
from h7_protocol import (CONTROL, HOST_LOAD_PHASE, HOST_LOAD_STATE, REMOTE, WIRED_STATE,
                         Parser, decode_host_load, encode_control, stream_frame)


class WiredTransport(unittest.TestCase):
    def setUp(self):
        master,slave=pty.openpty()
        self.master=master
        self.addCleanup(os.close,master)
        self.addCleanup(os.close,slave)
        self.port_number=os.getpid()
        self.io=Port(os.ttyname(slave),self.port_number,9)
        self.addCleanup(self.io.close)
        self.peer=self.socket()
        self.parser=Parser()
        self.stamp=0xfffffffb
        self.epoch=3
        self.id=0
        self.seq=0
        self.cold_stop()
        kind,self.seq,_=self.read_wire()
        self.assertEqual(kind,CONTROL)

    def socket(self):
        peer=socket.socket(socket.AF_UNIX,socket.SOCK_SEQPACKET)
        self.addCleanup(peer.close)
        peer.settimeout(1)
        peer.connect(f'\0arm.bridge.effort.{os.getuid()}.{self.port_number}')
        return peer

    def cold_stop(self):
        os.write(self.io.fileno(),encode_control(dict(action='stop',session=9,request_id=self.io.allocate()),1))

    def state(self,phase=1,valid=255):
        body=struct.pack('<3I2B6hi8h8h24B',self.stamp,9,self.epoch,phase,valid,*([0]*6),
                         100000,*([0]*7),4500,*([0]*8),*([1]*24))
        frame=stream_frame((WIRED_STATE,body),self.seq)
        os.write(self.master,b'bad'+frame[:7])
        os.write(self.master,frame[7:])
        return body

    def read_wire(self):
        self.assertTrue(select.select([self.master],[],[],1)[0])
        return self.parser.feed(os.read(self.master,4096))[0]

    def join(self):
        body=self.state()
        self.assertTrue(select.select([self.io.fileno()],[],[],1)[0])
        record=os.read(self.io.fileno(),512)
        self.assertEqual(record[12:],body)
        self.assertGreater(struct.unpack_from('<Q',record,3)[0],0)
        self.peer.sendall(struct.pack('<II',9,self.epoch))
        self.assertEqual(self.peer.recv(256)[8:],body)

    def send(self,stamp,tau=.75,extra=False):
        self.id+=1
        cmd=dict(action='joint_effort',session=9,request_id=self.id,epoch=self.epoch,revision=1,
                 feedback_ms=stamp,joint_nm=[tau]*7,opening=.45)
        if extra:cmd['contact_nm']=[-.5]*7
        raw=encode_control(cmd,0)[8:-2]
        self.peer.sendall(raw)
        return raw

    def test_reject_one_frame_without_ending_grant(self):
        self.join()
        self.send((self.stamp-151)&0xffffffff)
        self.assertFalse(select.select([self.master],[],[],.01)[0])
        raw=self.send(self.stamp)
        kind,self.seq,body=self.read_wire()
        self.assertEqual((kind,body[8:]),(CONTROL,raw[8:]))
        wire_id = struct.unpack_from('<I',body,4)[0]
        origin = self.io.origin(wire_id)
        deadline = time.monotonic() + .2
        while origin[4] == 0 and time.monotonic() < deadline:
            # The PTY reader may run before the writer records its completed write.
            time.sleep(.001)
            origin = self.io.origin(wire_id)
        self.assertEqual(origin[:3],(3,self.stamp,self.id))
        self.assertGreaterEqual(origin[4],origin[3])
        self.assertGreater(origin[3],0)
        self.send(self.stamp)
        self.stamp=4
        self.state(phase=2)
        self.peer.recv(256)
        raw=self.send(self.stamp,extra=True)
        kind,self.seq,body=self.read_wire()
        self.assertEqual((len(body),body[8:]),(52,raw[8:]))
        self.cold_stop()  # desktop connected / disconnected and requested idle status
        self.assertFalse(select.select([self.master],[],[],.01)[0])
        os.write(self.io.fileno(),stream_frame((REMOTE,bytes(31)),1))
        self.assertEqual(self.read_wire()[0],REMOTE)
        self.stamp+=5
        self.state(phase=3)
        self.assertEqual(self.peer.recv(256),b'')
        self.peer.close()
        self.peer=self.socket()
        self.peer.sendall(struct.pack('<II',9,3))
        self.assertEqual(self.peer.recv(256),b'')

    def test_host_load_and_position_share_usb_without_sharing_leases(self):
        def board_receipt(id):
            receipt = struct.pack('<4I2B15f', self.stamp, 9, self.epoch, id, 255, 0,
                                  *([.5]*7), *([1.]*8))
            os.write(self.master,stream_frame((HOST_LOAD_STATE,receipt),self.seq))
        self.state(phase=HOST_LOAD_PHASE | 1)
        self.peer.sendall(struct.pack('<II',9,self.epoch))
        board_receipt(0)
        data = self.peer.recv(256)
        self.assertEqual(len(data),172)
        previous_motion_id = self.io.allocate()
        raw = struct.pack('<IIBBIII8h',9,78,13,0,self.epoch,self.stamp,1,*([100]*7),-1)
        self.peer.sendall(raw)
        kind,self.seq,sent = self.read_wire()
        self.assertEqual(kind,CONTROL)
        self.assertEqual(sent[8:],raw[8:])
        wire_id = struct.unpack_from('<I',sent,4)[0]
        self.stamp = (self.stamp + 5) & 0xffffffff
        self.state(phase=HOST_LOAD_PHASE | 2)
        board_receipt(wire_id)
        applied = decode_host_load(self.peer.recv(256)[94:])
        self.assertEqual((applied['receipt'], applied['valid']), (78,255))
        self.assertEqual(applied['applied_nm'],[.5]*7)
        next_motion_id = self.io.allocate()
        self.assertEqual(next_motion_id, previous_motion_id + 1)
        position = encode_control(dict(action='timed_reference',session=9,request_id=next_motion_id,
            mask=127,joint_rad=[0.]*7,joint_velocity_rad_s=[0.]*7,trajectory_time_ms=0),1)
        os.write(self.io.fileno(),position)
        kind,self.seq,sent = self.read_wire()
        self.assertEqual((kind,sent[8]),(CONTROL,9))

    def test_local_owner_loss_stops_and_new_selection_can_join(self):
        self.join()
        self.send(self.stamp)
        _,self.seq,_=self.read_wire()
        self.peer.close()
        kind,self.seq,payload=self.read_wire()
        self.assertEqual((kind,payload[8]),(CONTROL,1))
        self.epoch+=1
        self.stamp+=1
        self.state()
        self.peer=self.socket()
        self.peer.sendall(struct.pack('<II',9,self.epoch))
        self.assertEqual(len(self.peer.recv(256)),94)
        self.send(self.stamp)
        self.assertEqual(self.read_wire()[2][8],12)

    def test_position_reclaims_same_active_epoch_without_allowing_effort(self):
        def feedback(phase):
            self.stamp = (self.stamp + 2) & 0xffffffff
            self.state(phase=HOST_LOAD_PHASE | phase)
            receipt = struct.pack('<4I2B15f', self.stamp, 9, self.epoch, 0, 255, 0, *([0.] * 15))
            os.write(self.master, stream_frame((HOST_LOAD_STATE, receipt), self.seq))

        claim = struct.pack('<III', 9, self.epoch, 2)
        feedback(1)
        self.peer.sendall(claim)
        self.assertEqual(len(self.peer.recv(256)), 172)
        self.peer.close()
        kind, self.seq, payload = self.read_wire()
        self.assertEqual((kind, payload[8]), (CONTROL, 1))

        self.peer = self.socket()
        feedback(2)
        self.peer.sendall(claim)
        state = self.peer.recv(256)
        self.assertEqual(struct.unpack_from('<IB', state, 16), (self.epoch, HOST_LOAD_PHASE | 2))

        # A reclaimed PID socket can carry opening but cannot switch revisions or send torque.
        effort = struct.pack('<IIBBIII7hH', 9, 1, 13, 0, self.epoch, self.stamp, 2,
                             1, *([0] * 6), 65535)
        self.peer.sendall(effort)
        self.assertFalse(select.select([self.master], [], [], .006)[0])
        opening = struct.pack('<IIBBIII14xH', 9, 1, 13, 0, self.epoch, self.stamp, 2, 65535)
        self.peer.sendall(opening)
        kind, self.seq, sent = self.read_wire()
        self.assertEqual((kind, sent[8:]), (CONTROL, opening[8:]))

        feedback(3)
        self.assertEqual(self.peer.recv(256), b'')
        self.peer.close()
        self.peer = self.socket()
        self.peer.sendall(claim)
        self.assertEqual(self.peer.recv(256), b'')

    def test_invalid_axes_and_expired_link_do_not_dispatch(self):
        self.join()
        self.stamp+=1
        self.state(valid=0x7f)
        self.peer.recv(256)
        self.send(self.stamp)
        self.assertFalse(select.select([self.master],[],[],.02)[0])
        self.stamp+=1
        self.state()
        self.peer.recv(256)
        time.sleep(.155)
        self.send(self.stamp)
        self.assertFalse(select.select([self.master],[],[],.01)[0])
