"""Fault-injection regressions for archived motion export; all outputs use a temporary folder."""
from collections import Counter
from pathlib import Path
import hashlib
import json
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'data/analysis'))
import export_replay


class ExportTests(unittest.TestCase):
    def test_unmatched_sample_only_skips_its_own_row(self):
        def frame(i):
            stamp = 10*i
            feedback = dict(session=1, time_ms=stamp, position=[0.]*8, feedback_torque_nm=[1.]*8,
                            matrix_reference=dict(trajectory_time_ms=stamp, joint_velocity_rad_s=[i]*7),
                            torque=dict(session=1, time_ms=stamp, valid_mask=127, gravity_nm=[0.]*7))
            return dict(event='frame', usable=True, contiguous=bool(i), leg=1, goal=1, feedback=feedback)
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)/'01.jsonl'
            for field, value in [('absent', None), ('session', 2), ('time_ms', -1),
                                 ('valid_mask', None), ('gravity_nm', [])]:
                with self.subTest(field=field):
                    samples = [frame(i) for i in range(5)]
                    feedback = samples[2]['feedback']
                    if field == 'absent':
                        del feedback['torque']
                    else:
                        feedback['torque'][field] = value
                    path.write_text('\n'.join(map(json.dumps, samples)), encoding='utf8')
                    dropped = Counter()
                    output = list(export_replay.motion_rows(path, dropped))
                    self.assertEqual([row[3] for row in output], [10, 30, 40])
                    self.assertEqual(dropped['unmatched_torque'], 1)
                    # The previous velocity belongs to the contiguous reference at 20 ms.
                    self.assertEqual(output[1][19:26], [2]*7)

    def test_write_failure_preserves_all_previous_products(self):
        with tempfile.TemporaryDirectory() as folder:
            data = Path(folder)
            out = data/'analysis'
            out.mkdir()
            for name in ('motion_train.csv', 'motion_validation.csv'):
                (out/name).write_bytes(name.encode())
            def hashes():
                return {path.name: hashlib.sha256(path.read_bytes()).digest() for path in out.iterdir()}
            def disk_failure(stage):
                (stage/'motion_train.csv').write_bytes(b'partial')
                raise OSError('injected write failure')
            before = hashes()
            with patch.object(export_replay, 'DATA', data), patch.object(export_replay, 'write_reports', disk_failure):
                with self.assertRaises(OSError):
                    export_replay.export()
            self.assertEqual(hashes(), before)


if __name__ == '__main__':
    unittest.main()
