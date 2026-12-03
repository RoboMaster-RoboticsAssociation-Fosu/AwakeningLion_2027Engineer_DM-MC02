"""Golden vectors shared with H7 C tests; only byte streams, no robot or device IO."""
import importlib.util
from pathlib import Path
import struct
import unittest

spec = importlib.util.spec_from_file_location('h7_protocol',
    Path(__file__).resolve().parents[1] / 'scripts/h7_protocol.py')
protocol = importlib.util.module_from_spec(spec)
spec.loader.exec_module(protocol)


class H7ProtocolTests(unittest.TestCase):
    def test_stop_golden(self):
        expected = bytes.fromhex('a55a01202a004523785634120100000001' + '00' * 33 + 'cc81')
        encoded = protocol.encode_control({'action': 'stop', 'session': 0x12345678, 'request_id': 1}, 0x2345)
        self.assertEqual(encoded, expected)
        self.assertEqual(protocol.crc16(b'123456789'), 0x6f91)

    def test_every_boundary_and_crc_recovery(self):
        frame = protocol.encode_control({'action': 'stop', 'session': 1, 'request_id': 2}, 65535)
        for boundary in range(len(frame) + 1):
            parser = protocol.Parser()
            self.assertEqual(parser.feed(frame[:boundary]) + parser.feed(frame[boundary:]),
                             [(protocol.CONTROL, 65535, frame[8:-2])])
        parser = protocol.Parser()
        broken = bytearray(frame)
        broken[12] ^= 1
        frames = parser.feed(b'noise' + broken + frame + frame)
        self.assertEqual(len(frames), 2)

    def test_invalid_requests(self):
        for change in ({'session': 0}, {'request_id': -1}, {'joint_rad': [0] * 8},
                       {'value': float('nan')}, {'action': 'target', 'mask': 128, 'value': 2}):
            with self.subTest(change=change), self.assertRaises((ValueError, KeyError, OverflowError)):
                protocol.encode_control(dict({'action': 'stop', 'session': 1, 'request_id': 1}, **change), 0)

    def test_single_motor_zero(self):
        for joint in range(8):
            frame = protocol.encode_control({'action': 'set_zero', 'mask': 1 << joint,
                'session': 1, 'request_id': 2}, 3)
            self.assertEqual(frame[16:18], bytes((6, 1 << joint)))
        for mask in (0, 3, 255):
            with self.assertRaises(ValueError):
                protocol.encode_control({'action': 'set_zero', 'mask': mask,
                    'session': 1, 'request_id': 2}, 3)

    def test_drive_target_has_distinct_angle_semantics(self):
        command={'action':'target_drive','mask':255,'session':1,'request_id':2,
                 'joint_rad':[0.0]*7,'value':3.0,'speed_rad_s':0.1,
                 'acceleration_rad_s2':0.2,'torque_limit_nm':0.05}
        frame=protocol.encode_control(command,3)
        fields=struct.unpack('<IIBB8f',frame[8:-2])
        self.assertEqual(fields[2:4],(7,255));self.assertEqual(fields[11],3.0)
        for change in ({'mask':127},{'value':float('inf')},{'action':'target'}):
            with self.subTest(change=change),self.assertRaises(ValueError):
                protocol.encode_control(dict(command,**change),3)

    def test_independent_motor_target_is_single_bit_and_never_opening(self):
        command=dict(action='motor_target',session=1,request_id=2,value=3.0,
                     speed_rad_s=.1,acceleration_rad_s2=.2,torque_limit_nm=.05)
        for axis in range(8):
            frame=protocol.encode_control(dict(command,mask=1<<axis),3)
            fields=struct.unpack('<IIBB8f',frame[8:-2])
            self.assertEqual(fields[2:4],(8,1<<axis))
            self.assertEqual(fields[11],3.0)
        for mask in (0,3,192,255):
            with self.assertRaises(ValueError):
                protocol.encode_control(dict(command,mask=mask),3)
        with self.assertRaises(ValueError):
            protocol.encode_control(dict(command,mask=128,value=float('nan')),3)

    def test_timed_reference_commits_seven_positions_velocities_and_time(self):
        command = dict(action='timed_reference', session=1, request_id=2, mask=127,
                       joint_rad=[0.125] * 7, joint_velocity_rad_s=[-0.25] * 7, trajectory_time_ms=60)
        frame = protocol.encode_control(command, 3)
        self.assertEqual(len(frame), 84)
        self.assertEqual(struct.unpack_from('<I7f', frame, 50), (60, *([-0.25] * 7)))
        for change in ({'mask':255}, {'trajectory_time_ms':-1}, {'joint_velocity_rad_s':[float('nan')]*7}):
            with self.subTest(change=change), self.assertRaises(ValueError):
                protocol.encode_control(dict(command, **change), 3)

    def test_home_uses_the_firmware_defaults(self):
        frame = protocol.encode_control(dict(action='home', session=1, request_id=2), 3)
        self.assertEqual(len(frame), 52)
        self.assertEqual(struct.unpack_from('<H', frame, 4)[0], 42)
        self.assertEqual(frame[16:18], bytes((5, 0)))

    def test_diagnostic_offsets_and_nan(self):
        payload = bytearray(193)
        struct.pack_into('<IIIBBB', payload, 0, 123, 456, 17, 2, 7, 127)
        struct.pack_into('<f', payload, 43, float('nan'))
        struct.pack_into('<f', payload, 79, -3.0)
        payload[98] = 4
        payload[99] = 0x80
        struct.pack_into('<IBBBB', payload, 100, 9, 2, 0, 1, 1)
        struct.pack_into('<I', payload, 124, 3)
        struct.pack_into('<f', payload, 156, .75)
        struct.pack_into('<f', payload, 188, -2.)
        payload[192] = 128
        decoded = protocol.decode_diagnostics(payload)
        self.assertEqual(decoded['feedback_torque_nm'], [None] * 7 + [-2.])
        self.assertEqual(decoded['velocity_rad_s'], [None] * 7 + [.75])
        self.assertEqual(decoded['grip_drive_rad'], -3.0)
        self.assertEqual(decoded['motor_link'][7], 4)
        self.assertEqual(decoded['motor_fault_mask'], 0x80)
        self.assertEqual(decoded['remote'], dict(time_ms=123, session=456, generation=9,
                         source=2, physical_live=False, web_live=True, rearm_required=True))
        self.assertIsNone(protocol.json_values(decoded)['position'][7])


class CompactStreamTests(unittest.TestCase):
    def test_lossless_wire_and_retransmission(self):
        """Use the same exact delta bytes as the board RX test, including the smallest normal float."""
        import h7_protocol as wire
        from h7_debug_bridge import TrajectorySender
        import struct
        base = bytes(56)
        raw = bytes((0, 0, 128, 0)) + bytes(52)
        packet = wire.stream_point(19, 21, 1, 20, raw, base)
        self.assertEqual(packet, (0x27, struct.pack('<4I', 19, 21, 1, 20) + bytes((1, 0, 4, 128))))
        sender = TrajectorySender(21, 5)
        for index, value in enumerate((base, raw)):
            q = struct.unpack('<14f', value)
            sender.append(dict(session=19, request_id=21+index, trajectory_time_ms=20*index,
                               joint_rad=q[:7], joint_velocity_rad_s=q[7:]), index*.020)
        def point_at(seq, now):
            data = sender.next_frame(seq, now)
            return list(wire.Parser().feed(data))[0][2]
        key = point_at(1, .020)
        self.assertEqual(point_at(2, .021), packet[1])
        self.assertEqual(point_at(3, .046), key)
        sender.acknowledge(2, 0)
        self.assertEqual(point_at(4, .072), key)
        sender.acknowledge(2, 2)
        self.assertIsNone(sender.next_frame(5, .080))


if __name__ == '__main__':
    unittest.main()
