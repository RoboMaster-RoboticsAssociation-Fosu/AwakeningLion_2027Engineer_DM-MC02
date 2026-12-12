"""Exercise the production board controller, installed joint model, IPC and USB codec on a PTY."""
import os
from pathlib import Path
import pty
import runpy
import select
import struct
import sys
import time
import unittest
import numpy as np
from trajectory_msgs.msg import JointTrajectoryPoint
from arm_usb_port import Port
from h7_protocol import Parser, stream_frame, encode_control, WIRED_STATE

entry=Path(os.environ['H7_COMPARE_UNDER_TEST'])
sys.path.insert(0,str(entry.parent))
api=runpy.run_path(str(entry))


class BoardLoop(unittest.TestCase):
    def test_measured_takeover_checked_reference_hold_and_release(self):
        session,epoch,port=25,71,os.getpid()
        os.environ.update(ARM_IMPEDANCE_GRANT=f'{session}/{epoch}', ARM_IMPEDANCE_IPC_PORT=str(port))
        arm=api['Arm']()
        main,slave=pty.openpty()
        self.addCleanup(os.close,main)
        self.addCleanup(os.close,slave)
        transport=Port(os.ttyname(slave),port,session)
        self.addCleanup(transport.close)
        parser=Parser()
        seq=0
        stamp=0xffffff00
        def idle():
            os.write(transport.fileno(),encode_control(dict(action='stop',session=session,request_id=1),1))
        def sample(phase):
            nonlocal stamp
            stamp=(stamp+5)&0xffffffff
            timing = ([1]*8+[11]*8+[9]*8) if phase==2 else ([1]*8+[255]*16)
            body=struct.pack('<3I2B6hi8h8h24B',stamp,session,epoch,phase,255,*([0]*6),0,
                             *([0]*7),5000,*([0]*8),*timing)
            os.write(main,stream_frame((WIRED_STATE,body),seq))
        def read_wire(wait):
            nonlocal seq
            if not select.select([main],[],[],wait)[0]:return []
            frames=parser.feed(os.read(main,4096))
            if frames:seq=frames[-1][1]
            return [p for _,_,p in frames if p[8]==12]
        idle();read_wire(1);sample(1)
        deadline=time.monotonic()+1
        while not transport.selection()[1] and time.monotonic()<deadline:time.sleep(.001)
        link=api['PiLink']('127.0.0.1',None,arm)
        self.addCleanup(link.close)
        gains=arm.config['combined_impedance']
        def plan(q):
            at=time.monotonic()
            point=JointTrajectoryPoint(positions=list(q)+[0.,0.],velocities=[0.]*9)
            link.reference(at,dict(epoch=epoch,revision=1,pose=[0.]*7,
                stiffness=gains['linear_stiffness']+gains['angular_stiffness'],
                damping=gains['linear_damping']+gains['angular_damping'],payload_kg=0.,opening=.45),point)
        plan([1.]*7)
        efforts=[];times=[]
        for i in range(240):
            if not efforts:idle()
            read_wire(0)
            sample(2 if efforts else 1)
            at=time.monotonic_ns()
            if i==5:
                self.assertFalse(efforts, 'unaligned first reference produced torque')
                plan([0.]*7)
            if i==20:plan([.005]*7)
            incoming=read_wire(.004)
            if incoming:
                for payload in incoming:
                    wire_id=struct.unpack_from('<I',payload,4)[0]
                    origin=transport.origin(wire_id)
                    if origin and origin[4]>=origin[3]>0:
                        times.append(origin[4]-origin[3])
                efforts.extend(incoming)
            link.refresh(time.monotonic())
            time.sleep(max(0,.005-(time.monotonic_ns()-at)*1e-9))
        self.assertGreater(len(efforts),200,link.end_reason)
        self.assertGreater(len(times),200)
        self.assertTrue(link.dispatched[3]['holding'])
        self.assertAlmostEqual(link.dispatched[3]['prediction_ms'],9.)
        self.assertEqual(len(efforts[0]),38)
        self.assertEqual(struct.unpack_from('<H',efforts[0],36)[0],4500)
        sources=[struct.unpack_from('<I',f,14)[0] for f in efforts]
        self.assertTrue(all(0<(b-a)%2**32<2**31 for a,b in zip(sources,sources[1:])))
        self.assertGreater(len({p[22:36] for p in efforts}),1)
        sample(3)
        deadline=time.monotonic()+.3
        while not link.end_reason and time.monotonic()<deadline:
            link.refresh(time.monotonic());time.sleep(.002)
        self.assertIsNone(link.window)
        print(f'bridge USB-state read to matching complete USB-effort write, us: n={len(times)} '
              f'p50/p99/p99.9={np.percentile(times,[50,99,99.9]).round().astype(int).tolist()}')


if __name__=='__main__':unittest.main()
