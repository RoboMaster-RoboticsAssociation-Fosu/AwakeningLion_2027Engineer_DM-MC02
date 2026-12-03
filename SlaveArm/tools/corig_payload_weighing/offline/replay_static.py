"""Replay saved placements. Example: python -B replay_static.py --urdf right.urdf --output report.json"""
import argparse
import hashlib
from contextlib import closing
import json
import os
from pathlib import Path
import sqlite3
import sys

import numpy as np

# Use the same captured-window checks and original estimator as the released weighing plugin.
ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from weighing import estimate, fit, means
from static_payload import ArmGeometry, Placement, RESOLUTION_KG, calibrate, predict


def replay(records, geometry):
    """Hold out entire placements, then run the untouched 800 g validation set."""
    samples, skipped = [], {}
    for identity, record in records.items():
        try:
            samples.append(Placement.from_record(identity, record, geometry))
        except (ValueError, KeyError, IndexError, TypeError) as ex:
            skipped[identity] = str(ex)
    train = [s for s in samples if s.label in (0, 400)]
    old_models = fit([records[s.identity] for s in train])
    results, folds, models = [], [], {}
    for pose in sorted({s.pose for s in train}):
        group = [s for s in train if s.pose == pose]
        try:
            models[pose] = calibrate(group)
        except ValueError:
            continue
        for sample in group:
            try:
                prediction = predict(sample, calibrate([s for s in group if s.identity != sample.identity]))
            except ValueError as ex:
                prediction = dict(grams=None, state=str(ex))
            folds.append(dict(id=sample.identity, pose=pose+1, known_g=sample.label, **prediction))
    for sample in samples:
        if sample.label != 800:
            continue
        pose = sample.pose
        r = records[sample.identity]
        row = dict(id=sample.identity, pose=pose+1, known_g=sample.label, old_display_g=r['grams'], old_state=r['state'])
        torque = means(r['frames'], 'feedback_torque_nm')
        if r.get('model'):
            row['old_snapshot_g'], row['old_snapshot_rms'] = estimate(r['model'], torque)
        if str(pose) in old_models:
            row['old_refit_g'], row['old_refit_rms'] = estimate(old_models[str(pose)], torque)
        if pose not in models:
            results.append(dict(**row, grams=None, state='待标定'))
            continue
        row.update(predict(sample, models[pose]))
        # Post-prediction diagnostics compare two hypotheses with each one free to fit its own moments.
        bias, noise = models[pose]
        design = sample.design / noise[:, None]
        standardized = (sample.torque - bias) / noise
        row['fixed_mass_rms'] = {}
        for grams in (400, 800):
            residual = standardized - design[:, 0] * grams / 1000
            moments = np.linalg.lstsq(design[:, 1:], residual, rcond=1e-9)[0]
            residual -= design[:, 1:] @ moments
            row['fixed_mass_rms'][str(grams)] = float(np.sqrt(np.mean(residual**2)))
        local_folds = [f for f in folds if f['pose'] == pose+1]
        if any(f['grams'] is None or abs(f['grams']-f['known_g']) > RESOLUTION_KG*1000 for f in local_folds):
            if row['grams'] is not None:
                row['state'] = '低可信'
                row['reasons'].append('本姿态整次取放留一误差超限或缺少有效验证')
        results.append(row)
    return dict(training_placements=len(train), resolution_g=RESOLUTION_KG*1000,
                skipped=skipped, calibration_leave_one_out=folds, validation=results)


def main():
    """Read one consistent SQLite snapshot and write the requested standalone JSON report."""
    parser = argparse.ArgumentParser(description=__doc__)
    default_db = Path(os.environ['LOCALAPPDATA'])/'CoRig/夹持称重/samples.sqlite3' if 'LOCALAPPDATA' in os.environ else None
    parser.add_argument('--database', type=Path, default=default_db, required=default_db is None)
    parser.add_argument('--host', default='10.42.0.1:8080')
    parser.add_argument('--firmware', type=Path, default=ROOT.parents[1]/'User/Algorithm/Arm/arm_dynamics_compensation.c')
    parser.add_argument('--urdf', type=Path, required=True)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    if args.output and args.output.resolve() in {p.resolve() for p in (args.database, args.urdf, args.firmware)}:
        parser.error('报告必须与输入文件使用不同路径')
    with closing(sqlite3.connect(args.database.resolve().as_uri()+'?mode=ro', uri=True)) as db:
        records = {i: json.loads(s) for i, s in db.execute('select id,data from trials where host=? order by id', (args.host,))}
    if not records:
        parser.error('没有找到该主机的采样记录')
    report = replay(records, ArmGeometry(args.firmware, args.urdf))
    report['input_sha256'] = {p.name: hashlib.sha256(p.read_bytes()).hexdigest()
                              for p in (args.firmware, args.urdf, Path(__file__), Path(__file__).with_name('static_payload.py'),
                                        ROOT/'weighing.py')}
    text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(text+'\n', encoding='utf-8')
    else:
        print(text)


if __name__ == '__main__':
    main()
