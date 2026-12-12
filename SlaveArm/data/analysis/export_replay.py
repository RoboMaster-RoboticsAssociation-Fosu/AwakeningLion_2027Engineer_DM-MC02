"""Convert accepted device feedback into matched trajectory samples and stationary weighing means."""
import csv
import json
import os
from tempfile import TemporaryDirectory
from collections import Counter
from contextlib import closing
from pathlib import Path
import sqlite3
from statistics import mean
import sys

import numpy as np

DATA = Path(__file__).resolve().parents[1]
def motion_rows(path, dropped):
    """Differentiate only two distinct contiguous references on one goal, leg and device session."""
    last = None
    with path.open(encoding='utf8') as frames:
        for line in frames:
            row = json.loads(line)
            if row['event'] != 'frame' or not row['usable']:
                if row['event'] == 'frame': dropped['unusable'] += 1
                last = None
                continue
            fb = row['feedback']
            ref = fb['matrix_reference']
            key = fb['session'], row['leg'], row['goal']
            stamp = ref['trajectory_time_ms']
            speed = ref['joint_velocity_rad_s']
            old = last
            last = key, stamp, speed
            if old is None or old[0] != key or not row['contiguous']:
                dropped['no_previous_contiguous_reference'] += 1
                continue
            elapsed = stamp-old[1]
            if not 0 < elapsed <= 30:
                dropped['repeated_or_gapped_reference'] += 1
                continue
            t = fb.get('torque')
            gravity = t.get('gravity_nm') if isinstance(t, dict) else None
            if (not isinstance(t, dict) or t.get('session') != fb['session']
                    or t.get('time_ms') != fb['time_ms'] or type(t.get('valid_mask')) is not int
                    or t['valid_mask'] & 127 != 127 or not isinstance(gravity, list) or len(gravity) < 7):
                dropped['unmatched_torque'] += 1
                continue
            effort = np.array(fb['feedback_torque_nm'],dtype=float)
            effort[6] += effort[7]  # Fixed-opening wrist; feedback is already in signed joint coordinates.
            vals = [*fb['position'][:7], *speed, *old[2], *effort[:7], *gravity[:7]]
            if not all(isinstance(v, (float, int, np.number)) for v in vals) or not np.isfinite(vals).all():
                dropped['nonfinite'] += 1
                continue
            yield [path.name[:2],row['leg'],fb['session'],fb['time_ms'],elapsed/1000,*vals]


def export():
    """Finish calculating all products before replacing any previous output."""
    target = DATA / 'analysis'
    with TemporaryDirectory(dir=target) as folder:
        staged = Path(folder)
        write_reports(staged)
        for report in staged.iterdir():
            os.replace(report, target / report.name)


def write_reports(out):
    """Write motion and weighing results from the original, read-only samples."""
    skips = {}
    prefix = ['stage','leg','session','ms','dt_s']
    header = prefix+[f'{name}{i}' for name in ('q','v','prev_v','tau','logged_g') for i in range(7)]
    for role in ('train','validation','transition'):
        dropped = Counter()
        with (out/f'motion_{role}.csv').open('w',newline='',encoding='utf8') as f:
            writer = csv.writer(f); writer.writerow(header)
            for mark in sorted((DATA/'motion'/role).rglob('*.complete.json')):
                path = mark.with_name(json.loads(mark.read_text(encoding='utf8'))['file'])
                writer.writerows(motion_rows(path,dropped))
        skips[role] = dict(dropped)
    with closing(sqlite3.connect((DATA/'weighing/samples.sqlite3').as_uri()+'?mode=ro',uri=True)) as db, (out/'hold_samples.csv').open('w',newline='',encoding='utf8') as f:
        w = csv.writer(f);w.writerow(['id','pose','mass_g']+[f'q{i}' for i in range(7)]+[f't{i}' for i in range(8)])
        for ident, raw in db.execute('select id,data from trials order by id'):
            trial = json.loads(raw)
            frames = trial['frames']
            q = np.array([x['position'][:7] for x in frames])
            t = np.array([x['feedback_torque_nm'] for x in frames])
            assert np.isfinite(q).all() and np.isfinite(t).all() and t.shape==(len(frames),8)
            w.writerow([ident,trial['pose']+1,trial['label'],*q.mean(axis=0),*t.mean(axis=0)])
    # Reuse the thresholds, noise model and seven feedback channels used by the
    # weighing interface so old on-screen readings and final calibration stay distinguishable.
    sys.path.insert(0,str(DATA.parent/'tools/corig_payload_weighing'))
    from weighing import TORQUE_BASIS, estimate, joint_effort, means
    with closing(sqlite3.connect((DATA/'weighing/samples.sqlite3').as_uri()+'?mode=ro',uri=True)) as db, (out/'weighing_validation.csv').open('w', newline='',encoding='utf8') as f:
        w = csv.writer(f)
        w.writerow(['id','pose','actual_g','acquisition_state','acquisition_estimate_g','final_fit_estimate_g','normalized_residual','final_fit_consistent'])
        for ident, raw, calibration in db.execute('select t.id,t.data,c.data from trials t join calibration_400g c on c.host=t.host order by t.id'):
            trial = json.loads(raw)
            if trial['label'] != 800:
                continue
            model = json.loads(calibration).get(str(trial['pose']))
            if not model:
                continue
            if 'torque_basis' not in model:
                # The archived calibration used the first seven drives directly.
                tau = [mean(axis) for axis in zip(*(f['feedback_torque_nm'][:7] for f in trial['frames']))]
            elif model['torque_basis'] == TORQUE_BASIS:
                if not all(joint_effort(f) is not None for f in trial['frames']):
                    continue
                tau = means(trial['frames'], 'feedback_torque_nm')
            else:
                raise ValueError('Unsupported weighing torque basis')
            mass, residual = estimate(model, tau)
            w.writerow([ident,trial['pose']+1,800,trial['state'],trial['grams'],mass,residual,residual<=3])
    (out/'motion_frame_exclusions.json').write_text(json.dumps(skips,indent=2)+'\n',encoding='utf8')
if __name__=='__main__':
    export()
