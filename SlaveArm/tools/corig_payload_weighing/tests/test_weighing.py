"""Replay stationary telemetry without connecting a controller or writing to a user's calibration."""
import copy
import importlib
import json
from contextlib import closing
import os
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
from corig_payload_weighing.weighing import POSES, WeightWindow, estimate, fit, means

# Independent deterministic joint torques for the three bench poses, in N·m/kg.
SLOPES = ((0,-.83,.09,3.99,-.12,1.27,0),(0,.45,2.46,2.91,.09,1.19,0),(0,-3.77,1.48,3.60,-1.04,.58,0))


def sample(pose, grams, ms):
    q = [*POSES[pose], .45]
    tau = [.2*i+grams/1000*s for i,s in enumerate(SLOPES[pose])]
    return dict(ms=ms, position=q, feedback_torque_nm=tau+[.04], velocity_rad_s=[0.]*8,
                flags=1,valid_mask=255,motion_feedback_mask=255,motor_link=[4]*8,
                motor_fault_mask=0,joints_still=True,grip_drive_rad=q[6]+.15,phase=0,sample_fresh=True,age_ms=0)


def trial(pose, label):
    return dict(pose=pose, label=label, frames=[sample(pose,label,i) for i in range(0,501,10)])


class WeighingTests(unittest.TestCase):
    def test_three_pose_blind_mass_and_unobservable_load(self):
        rows = [trial(p,l) for p in range(3) for l in (0,400)]
        models = fit(rows)
        for p in range(3):
            blind=trial(p,800)
            grams,res=estimate(models[str(p)],means(blind['frames'],'feedback_torque_nm'))
            self.assertAlmostEqual(grams,800)
            self.assertLess(res,1e-8)
            blind['frames'][0]['feedback_torque_nm'][2]+=300
            self.assertEqual(fit(rows+[blind]),models)
        same=copy.deepcopy(rows[0]);same['label']=400
        self.assertEqual(fit([rows[0],same]),{})

    def test_wrist_coupling_and_drive_eight_health(self):
        from corig_payload_weighing.weighing import joint_effort
        frame = sample(0, 400, 10)
        initial = joint_effort(frame)
        frame['feedback_torque_nm'][6] -= .75
        frame['feedback_torque_nm'][7] += .75
        self.assertAlmostEqual(joint_effort(frame)[6], initial[6])
        for change in (dict(motion_feedback_mask=127), dict(motor_fault_mask=128),
                       dict(motor_link=[4]*7+[0]), dict(feedback_torque_nm=[0]*7)):
            invalid = dict(frame, **change)
            self.assertIsNone(joint_effort(invalid))
            self.assertFalse(WeightWindow().push(invalid))
            self.assertEqual(fit([trial(0, 0), dict(pose=0, label=400, frames=[invalid])]), {})

    def test_migrate_only_active_and_observable_presets(self):
        from corig_payload_weighing.records import Records
        with tempfile.TemporaryDirectory() as directory:
            store = Records('a', Path(directory)/'samples.sqlite3')
            rows = [trial(p, grams) for p in (0, 1) for grams in (0, 400)]
            for row in rows:
                store.save_trial(row)
            before = store.trials()
            with closing(store.connect()) as db, db:
                db.execute('INSERT INTO calibration_400g VALUES(?,?)',
                           ('a', json.dumps({'0': {}, '2': {}})))
            expected = {'0': fit(rows)['0']}
            self.assertEqual(store.model(), expected)
            self.assertEqual(Records('a', store.path).model(), expected)
            self.assertEqual(store.trials(), before)

    def test_gripper_and_gaps_restart_window(self):
        window=WeightWindow()
        for i in range(0,500,10): self.assertFalse(window.push(sample(0,400,i)))
        self.assertTrue(window.push(sample(0,400,500)))
        self.assertFalse(window.push(sample(0,400,500)))
        self.assertTrue(window.push(sample(0,400,570)))
        f=sample(0,400,580);f['grip_drive_rad']+=.02
        self.assertFalse(window.push(f));self.assertIn('夹爪',window.reason)
        f=sample(0,400,590);f['flags']=0
        self.assertFalse(window.push(f));self.assertEqual(window.reason,'H7 未使能')

    def test_sparse_endpoints_and_actual_timeout(self):
        window=WeightWindow()
        for stamp in (0,250,501,1001):
            self.assertFalse(window.push(sample(0,400,stamp)))
        self.assertEqual(len(window.frames),1)

    def test_delete_only_confirmed_row_and_invalidate_one_pose(self):
        from corig_payload_weighing.records import Records
        with tempfile.TemporaryDirectory() as temp:
            db = Path(temp)/'weights.sqlite3'
            store, other = Records('a',db), Records('b',db)
            for pose in (0,1):
                for label in (0,400):
                    store.save_trial(trial(pose,label))
            models = store.calibrate()
            rid, token = store.save_trial(trial(1,800))
            self.assertFalse(other.delete_trial(rid,token))
            self.assertTrue(store.delete_trial(rid,token))
            self.assertEqual(store.model(),models)
            # SQLite may reuse a deleted last row ID. An older confirmation cannot delete its replacement.
            newer, key = store.save_trial(trial(0,800))
            self.assertEqual(newer,rid)
            self.assertFalse(store.delete_trial(newer,token))
            row = store.trials()[1]
            self.assertTrue(store.delete_trial(row['id'],row['token']))
            self.assertEqual(store.model(),{'1':models['1']})
            self.assertFalse(store.delete_trial(row['id'],row['token']))
            self.assertTrue(store.delete_trial(newer,key))
            self.assertEqual(len(Records('a',db).trials()),3)

    def test_capture_warning_storage_and_timeout(self):
        with tempfile.TemporaryDirectory() as temp, patch.dict(os.environ,LOCALAPPDATA=temp):
            plugin=importlib.import_module('corig_payload_weighing.observer')
            live=plugin.Observer()
            for p in range(3):
                for label in (0,400):
                    rec=trial(p,label)
                    rec.update(at='test',session=101,nearest=p,error_rad=0.,grams=None)
                    live.store.save_trial(rec)
            live.models = fit(live.store.trials()[:2])
            self.assertEqual(live.calibration_pose(POSES[2]),0)
            live.store.calibrate()
            live=plugin.Observer()
            # The CoRig host retains this published state until the next transaction commits.
            published_trials = live.tick()['trials']
            for i in range(0,1101,10):
                at=20+i*.001
                f=sample(2,800,i);f['position'][0]+=.03
                live.consume(dict(session=17,gap=False,frames=[f]),at,at)
                if i==500: live.pending=(2,800,at+.001)
            self.assertIsNone(live.pending)
            rows=live.store.trials()
            self.assertEqual(len(rows),7)
            self.assertEqual(len(published_trials),6)
            self.assertEqual(len(live.summaries),7)
            self.assertGreater(rows[-1]['frames'][0]['ms'],500)
            self.assertAlmostEqual(rows[-1]['grams'],800)
            self.assertGreater(rows[-1]['error_rad'],.01)
            with patch.object(plugin.time,'monotonic',return_value=21.599):
                view=live.tick()
                self.assertTrue(view['warn']);self.assertAlmostEqual(view['grams'],800)
            with patch.object(plugin.time,'monotonic',return_value=21.601):
                self.assertIsNone(live.tick()['grams'])
            live.pending=(0,400,22.)
            live.consume(dict(session=18,gap=False,frames=[sample(0,0,0)]),22.,22.)
            self.assertIsNone(live.pending)
            self.assertEqual(len(live.store.trials()),7)


if __name__=='__main__':
    unittest.main()
