"""Convert accepted device feedback into matched trajectory samples and stationary weighing means."""
import csv
import json
from collections import Counter
from pathlib import Path
import sqlite3
import sys

import numpy as np

DATA = Path(__file__).resolve().parents[1]
def motion_rows(path, dropped):
    """Differentiate only two distinct contiguous references on one goal, leg and device session."""
    last = None
    for line in path.open(encoding='utf8'):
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
        t = fb['torque']
        if t.get('session') != fb['session'] or t.get('time_ms') != fb['time_ms'] or t['valid_mask'] & 127 != 127:
            dropped['unmatched_torque'] += 1
            continue
        effort = np.array(fb['feedback_torque_nm'],dtype=float)
        effort[6] += effort[7]  # Fixed-opening wrist; feedback is already in signed joint coordinates.
        vals = [*fb['position'][:7], *speed, *old[2], *effort[:7], *t['gravity_nm'][:7]]
        if not np.isfinite(vals).all():
            dropped['nonfinite'] += 1
            continue
        yield [path.name[:2],row['leg'],fb['session'],fb['time_ms'],elapsed/1000,*vals]

def export():
    out = DATA/'analysis'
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
    with sqlite3.connect((DATA/'weighing/samples.sqlite3').as_uri()+'?mode=ro',uri=True) as db, (out/'hold_samples.csv').open('w',newline='',encoding='utf8') as f:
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
    from weighing import estimate, means
    with sqlite3.connect((DATA/'weighing/samples.sqlite3').as_uri()+'?mode=ro',uri=True) as db, (out/'weighing_validation.csv').open('w', newline='',encoding='utf8') as f:
        w = csv.writer(f)
        w.writerow(['id','pose','actual_g','acquisition_state','acquisition_estimate_g','final_fit_estimate_g','normalized_residual','final_fit_consistent'])
        for ident, raw, calibration in db.execute('select t.id,t.data,c.data from trials t join calibration_400g c on c.host=t.host order by t.id'):
            trial = json.loads(raw)
            if trial['label'] != 800:
                continue
            model = json.loads(calibration)[str(trial['pose'])]
            mass, residual = estimate(model,means(trial['frames'],'feedback_torque_nm'))
            w.writerow([ident,trial['pose']+1,800,trial['state'],trial['grams'],mass,residual,residual<=3])
    (out/'motion_frame_exclusions.json').write_text(json.dumps(skips,indent=2)+'\n',encoding='utf8')
if __name__=='__main__':
    export()
