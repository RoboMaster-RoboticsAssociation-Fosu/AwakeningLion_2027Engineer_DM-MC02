"""A stopped grant still has independent observations; replay cannot make a frozen pose live."""
import math
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from desktop_observation import DesktopObservation, JOINTS
from builtin_interfaces.msg import Time


class DesktopHold(unittest.TestCase):
    def test_hold_repeat_disconnect_and_recovery(self):
        observer = DesktopObservation.__new__(DesktopObservation)
        observer.node = Mock()
        observer.node.get_clock().now().to_msg.return_value = Time()
        observer.joints = Mock()
        observer.notice = Mock()
        observer.board_at = observer.last_pose_at = -math.inf
        observer.last_key = None
        observer.reason = ''
        feedback = dict(position=[.1] * 7 + [.5], valid_mask=255, sample_fresh=True,
                        session=12, time_ms=0xffffffff, flags=1,
                        cartesian=dict(session=12, epoch=5761130, phase=3, reason=5))
        observer.result = (10., feedback, None)
        self.assertIn('原因 5', observer.update(10.1))
        msg = observer.joints.publish.call_args.args[0]
        self.assertEqual(msg.name, JOINTS)
        self.assertEqual(list(msg.position), [.1] * 7 + [0., 0.])
        observer.result = (11., feedback, None)
        self.assertIn('最后实测姿态', observer.update(11.1))
        self.assertEqual(observer.joints.publish.call_count, 1)
        observer.result = (12., dict(feedback, time_ms=0), None)
        self.assertIn('只读显示实测', observer.update(12.1))
        self.assertEqual(observer.joints.publish.call_count, 2)
        observer.board_at = 12.05
        observer.result = (12.0, dict(feedback, time_ms=2), None)
        observer.update(12.15)
        self.assertEqual(observer.joints.publish.call_count, 2)

        # A stale desktop cannot infer a physical stop. A fresh board observation can.
        self.assertIn('正在重连', observer.update(13.))
        self.assertNotIn('已保持', observer.update(13.))
        record = dict(session=12, epoch=7, reason=5)
        observer.result = (14., dict(feedback, time_ms=2, flags=0, cartesian=None), record)
        self.assertIn('上次保持（选择 7，原因 5）', observer.update(14.1))
        observer.result = (15., dict(feedback, time_ms=3, cartesian=dict(session=12, epoch=8, phase=2)), record)
        self.assertIn('阻抗仍在运行', observer.update(15.1))
        self.assertNotIn('上次保持', observer.update(15.1))
