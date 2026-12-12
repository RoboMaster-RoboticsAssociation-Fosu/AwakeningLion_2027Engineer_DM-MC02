"""Independent wire vectors and malformed-stream regressions for the Pi client."""
from pathlib import Path
import struct
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'Pi'/'arm_bridge'/'scripts'))
import h7_protocol as wire


ANGLES = [0.0, 1.0, -1.0, 2.0, -2.0, 0.5, -0.5, 12.5]
COMMAND_VECTOR = bytes.fromhex(
    'a55a01102000cdab000000000000803f000080bf00000040000000c0'
    '0000003f000000bf00004841f267'
)
FEEDBACK_VECTOR = bytes.fromhex(
    'a55a011161003412000000000000803f000080bf00000040000000c00000003f000000bf000048410000000000000000000000000000000000000000000000000000000000000000000000000000803f000080bf00000040000000c00000003f000000bf00004841ff4758'
)


class UsbProtocolTests(unittest.TestCase):
    """The serial hardware is not replaced: these tests exercise pure wire codecs only."""

    def test_crc_and_command_golden_vector(self):
        self.assertEqual(wire.crc16(b'123456789'), 0x6F91)
        self.assertEqual(wire.stream_frame((0x10,struct.pack('<8f',*ANGLES)),0xABCD), COMMAND_VECTOR)
        self.assertEqual(len(COMMAND_VECTOR), 42)

    def test_every_fragment_boundary(self):
        for boundary in range(len(FEEDBACK_VECTOR) + 1):
            parser = wire.Parser()
            frames = parser.feed(FEEDBACK_VECTOR[:boundary])
            frames += parser.feed(FEEDBACK_VECTOR[boundary:])
            self.assertEqual(len(frames), 1)
            message_type, sequence, payload = frames[0]
            self.assertEqual((message_type, sequence), (0x11, 0x1234))
            self.assertEqual(struct.unpack('<24fB',payload),tuple(ANGLES+[0.]*8+ANGLES+[255]))

    def test_bytewise_noise_bad_crc_and_concatenation(self):
        corrupted = bytearray(FEEDBACK_VECTOR)
        corrupted[20] ^= 1
        stream = b'noise\xa5\x00' + corrupted + COMMAND_VECTOR + FEEDBACK_VECTOR
        parser = wire.Parser()
        frames = []
        for byte in stream:
            frames.extend(parser.feed(bytes([byte])))
        self.assertEqual([(message, sequence) for message, sequence, _ in frames],
                         [(0x10, 0xABCD), (0x11, 0x1234)])
        self.assertFalse(parser.buffer)

    def test_bad_version_and_length_recover(self):
        bad_version = bytearray(COMMAND_VECTOR)
        bad_version[2] = 2
        oversized = struct.pack('<2sBBHH',b'\xa5\x5a', 1, 0x11, 257, 0)
        frames = wire.Parser().feed(bad_version + oversized + FEEDBACK_VECTOR)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0][1], 0x1234)

if __name__ == '__main__':
    unittest.main()
