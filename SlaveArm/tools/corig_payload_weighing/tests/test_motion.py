"""Exercise ROS request acknowledgement, interlocks and recovery without opening a hardware link."""
import json
from pathlib import Path
import socket
import sys
import time
import unittest
from unittest.mock import Mock, patch

TOOLS = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(TOOLS))
import corig_payload_weighing
# The project builder embeds the existing Pitch transport in the weighing package.
corig_payload_weighing.__path__ = [str(TOOLS / name) for name in ('corig_payload_weighing', 'corig_pitch_gravity_tuning')]
from corig_payload_weighing import motion


class MotionTests(unittest.TestCase):
    def test_retry_requires_new_request_and_reconnect_never_replays(self):
        peer = dict(ros_planning=True, ros_ready=True, usb_feedback_live=True, bench_floor_top_m=motion.FLOOR_TOP_M)
        state = dict(connected=True, transport=peer, feedback=dict(session=18, joints_still=True, flags=103, sample_fresh=True,
                timed_reference=True, motor_link=[4]*8, motor_fault_mask=0, valid_mask=255,
                motion_feedback_mask=255, applied_target=[0.0]*8))
        process = Mock()
        process.poll.return_value = None
        self.addCleanup(motion.reset_request, '')
        with socket.socket() as connection, socket.socket() as replacement, patch.multiple(
                motion.control, _socket=connection, _ros_process=process, _connected_via_ros=True,
                _current=state, _last_feedback=time.monotonic(), _connecting=False, _tx=bytearray()):
            with self.assertRaises(ValueError):
                motion.move(0, 17)
            peer.update(ros_ready=False,ros_ready_reason='ROS 实机规划服务未就绪')
            self.assertIn(peer['ros_ready_reason'],motion.status(18)['message'])
            with self.assertRaises(ValueError):
                motion.move(0, 18)
            self.assertFalse(motion.control._tx)
            peer['ros_ready'] = True
            # Raw feedback from the reported interlock: permitted, stationary, no accepted/completed hold.
            feedback = state['feedback']
            feedback['flags'] = 159
            peer['ros_ready'] = False
            self.assertTrue(motion.status(18)['can_prepare'])
            self.assertTrue(motion.request_hold(18))
            self.assertEqual(json.loads(motion.control._tx)['action'], 'stop')
            hold_id = state['request_id']
            motion.control._tx.clear()
            feedback.update(flags=255, request_id=hold_id-1)
            peer['ros_ready'] = True
            self.assertFalse(motion.status(18)['ready'])
            feedback['request_id'] = hold_id
            self.assertTrue(motion.status(18)['ready'])
            self.assertFalse(motion.control._tx)
            feedback['flags'] = 159
            self.assertTrue(motion.request_hold(18))
            motion.control._tx.clear()
            with patch.object(motion.time, 'monotonic', return_value=time.monotonic()+3.1):
                motion.control._last_feedback = time.monotonic()
                self.assertIn('超时',motion.status(18)['message'])
            self.assertFalse(motion.control._tx)
            feedback.update(flags=255, request_id=state['request_id'])
            first = motion.move(0, 18)
            self.assertEqual(json.loads(motion.control._tx), dict(v=1, id=first, action='ros_move', joint_rad=list(motion.POSES[0])))
            motion.control._tx.clear()
            with self.assertRaises(ValueError):
                motion.move(1, 18)
            peer['ros_motion'] = dict(id=first, phase='failed', message='规划失败：路径碰撞')
            view = motion.status(18)
            self.assertFalse(view['pending'])
            self.assertIn('路径碰撞', view['message'])
            self.assertFalse(motion.control._tx)
            second = motion.move(0, 18)
            self.assertEqual(second, first + 1)
            motion.control._tx.clear()
            motion.control._socket = replacement
            self.assertFalse(motion.status(18)['pending'])
            self.assertFalse(motion.control._tx)
            third = motion.move(0, 18)
            peer['ros_motion'] = dict(id=third, phase='completed', message='已到位')
            self.assertEqual(motion.status(18)['message'], '已到位')


if __name__ == '__main__':
    unittest.main()
