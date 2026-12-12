import os
from pathlib import Path
import signal
import sys
import tempfile
import time
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from impedance_session import ImpedanceSession


class TestImpedanceSession(unittest.TestCase):
    def test_grant_lifecycle(self):
        with tempfile.TemporaryDirectory() as directory:
            entry = Path(directory) / 'probe'
            entry.write_text('#!/bin/sh\nexec sleep 20\n')
            entry.chmod(0o755)
            session = ImpedanceSession(str(entry))
            self.addCleanup(session.close)
            feedback = dict(flags=0, sample_fresh=True, host_effort=True, session=5)
            mode = dict(phase=1, session=5, epoch=10)
            feedback['cartesian'] = mode
            session.update(True, feedback)
            self.assertIsNone(session.child)
            feedback['flags'] = 1
            session.update(True, feedback)
            first = session.child
            self.assertIsNotNone(first)
            mode['phase'] = 2
            session.update(True, feedback)
            session.update(True, dict(flags=1, session=5))
            self.assertIsNone(first.poll())
            mode['phase'] = 3
            session.update(True, feedback)
            first.wait(2)
            mode['phase'] = 1
            session.update(True, feedback)
            self.assertIsNone(session.child)
            mode['epoch'] += 1
            session.update(True, feedback)
            second = session.child
            self.assertIsNotNone(second)
            os.killpg(second.pid, signal.SIGKILL)
            second.wait(2)
            session.update(True, feedback)
            self.assertIsNone(session.child)
            mode['epoch'] += 1
            session.update(True, feedback)
            third = session.child
            session.update(False, feedback)
            third.wait(2)
            session.update(False, feedback)
            self.assertIsNone(session.child)
