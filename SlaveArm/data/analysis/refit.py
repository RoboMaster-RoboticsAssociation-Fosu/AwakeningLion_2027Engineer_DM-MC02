"""Refit measured gravitational first moments from paired stationary measurements.

Use the measured pre-sweep table as the prior. Compare old and new predictions
at each approach's actual angle. Each pair contributes once, regardless of dwell.
"""
import csv
import io
import json
from pathlib import Path
import sys

import numpy as np
from scipy.optimize import least_squares

DATA = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(DATA.parent / 'tools/corig_pitch_gravity_tuning'))
from gravity_identification import gravity_regressor, static_window

def load(path):
    return json.loads(path.read_text(encoding='utf-8-sig'))

def collect(swept_axes=None):
    """Keep recorded split, approach angles and measured directional uncertainty."""
    historical = load(DATA / 'gravity/pitch/pitch_completed_raw.json')
    regressor = gravity_regressor(io.BytesIO(historical['model_xml'].encode()))
    rows = []
    excluded = []
    def append(pair, group):
        try:
            endpoints = [static_window(pair[key], pair['id'], np) for key in ('positive', 'negative')]
        except ValueError as exc:
            excluded.append([group, pair['id'], str(exc)])
            return
        # The mechanically coupled wrist effort is the sum of the two signed channels.
        # Early aggregate-only small-angle records keep their original wrist convention.
        for end, side in zip(endpoints, ('positive','negative')):
            end[1][6] += np.mean([frame['feedback_torque_nm'][7] for frame in pair[side]])
        rows.append((group, pair['id'], pair['role'], [e[0] for e in endpoints], [e[1] for e in endpoints]))
    for group in ('pitch', 'roll'):
        for pair in load(DATA / f'gravity/{group}/{group}_completed_raw.json')['pairs']:
            append(pair, 'old_' + group)
    for path in sorted((DATA/'gravity/focus').rglob('*.json')):
        pair = load(path)
        if swept_axes is not None:
            key, axis = pair['group'], pair['axis']
            if swept_axes.setdefault(key,axis) != axis:
                raise ValueError(f'Mixed swept joints in {key}')
        append(pair, pair['group'])
    for p in load(DATA/'gravity/small_angle/small_angle_reference.json')['pairs']:
        mid = np.array(p['torque_mean_nm'])
        half = np.array(p['torque_half_difference_nm'])
        rows.append(('small',p['id'],'fit',[p['angle_mean_rad']]*2,[mid + half, mid - half]))
    matrices = np.array([[regressor(q) for q in row[3]] for row in rows])
    return rows, excluded, matrices

def fit():
    swept_axes = {}
    rows, excluded, mat = collect(swept_axes)
    prior = np.array(load(DATA/'analysis/baseline.json')).ravel()
    tau = np.array([r[4] for r in rows])
    group = np.array([r[0] for r in rows])
    train = np.array([r[2]=='fit' for r in rows])
    old = mat @ prior
    # Only the measured proximal/middle-link XY first moments are adjusted.
    # The wrist coefficients and all mass/Z terms keep their previous identification.
    cols = [4*i+j for i in range(1,6) for j in (1,2)]
    design = mat[...,cols]
    centre = (tau-old).mean(1)
    half = abs((tau-old)[:,0]-(tau-old)[:,1])/2
    # Retain the installed low-angle calibration while refitting shared moments.
    reference = load(DATA/'analysis/focus_reference.json')
    correction = reference['pitch1_local_Nm']
    angles = np.asarray([row[3] for row in rows])
    # Unit plateau over the sampled low-angle band and near-aligned distal chain.
    # Smoothly taper to zero over the surrounding 10 degrees / 0.20 radians.
    center = np.array([np.deg2rad(35),0,np.deg2rad(120),0,0])
    core = np.array([np.deg2rad(5),.05,.05,.05,.05])
    fade = np.array([np.deg2rad(10),.2,.2,.2,.2])
    dist = np.max((abs(angles[:,:,1:6]-center)-core)/fade,axis=-1)
    gain = 1-np.clip(dist,0,1)
    local_pitch1 = correction*gain**2*(3-2*gain)
    # The fixed local torque already supplies part of Pitch1 support. Remove
    # that portion from the physical table's fitting target, once per approach.
    fitted_target = centre.copy()
    fitted_target[:,1] -= local_pitch1.mean(1)
    # Balance batches and joints, discount pairs whose opposing approaches disagree.
    # Roll3 has coupled gripper drive effort and is deliberately outside this fit.
    axes = np.array([1,2,3,4,5])
    w = 1/np.sqrt(1+(half[:,axes]/.35)**2)
    for name in set(group):
        w[group==name] /= np.sqrt(max(1,np.sum((group==name)&train)/8))
    # A small wrist torque may reverse with wrist pitch even when a global
    # absolute-error objective is dominated by shoulder torques. Fit the
    # change along each dedicated sweep as well as the original absolute effort.
    # Every scale and mean below uses training pairs only. A flat or single-pose
    # sweep supplies no shape information; its absolute torque remains in the fit.
    mean_design = design.mean(1)[:,axes]
    sweep_design = []
    sweep_target = []
    for name,axis in sorted(swept_axes.items()):
        selected = (group == name) & train
        if axis not in axes or selected.sum() < 2:
            continue
        channel = list(axes).index(axis)
        measured = tau[selected,:,axis].mean(1)
        spread = np.std(measured)
        if spread <= np.finfo(float).eps:
            continue
        scale = max(spread, np.sqrt(np.mean(half[selected,axis]**2)))
        weight = w[selected,channel] / scale
        block = mean_design[selected,channel]
        target = fitted_target[selected,axis]
        sweep_design.extend((block-block.mean(0)) * weight[:,None])
        sweep_target.extend((target-target.mean()) * weight)
    sensitivity = np.asarray(sweep_design).reshape(-1,len(cols))
    response = np.asarray(sweep_target)

    def cost(delta):
        error = fitted_target[:,axes] - mean_design @ delta
        return np.r_[(error[train]*w[train]).ravel(), response-sensitivity@delta, 9. * delta]
    solved = least_squares(cost,np.zeros(len(cols)),loss='soft_l1',f_scale=.35)
    assert solved.success
    new = prior.copy()
    new[cols] += solved.x
    updated = mat @ new
    previous = mat @ np.array(reference['model']).ravel()
    updated[:,:,1] += local_pitch1
    previous[:,:,1] += local_pitch1
    def rms(x):return np.sqrt(np.mean(x**2,axis=0)).round(4).tolist()
    report = {'axes':['Yaw','Pitch1','Roll1','Pitch2','Roll2','Pitch3','Roll3'], 'pitch1_local_Nm':correction,'low_training_interval_edges_Nm':reference['low_training_interval_edges_Nm'],'prior':prior.reshape(7,4).tolist(),
              'model':new.reshape(7,4).tolist(),'excluded':excluded,'groups':{}}
    detail = []
    for name in sorted(set(group)):
        for split in ('fit','check'):
            mask = (group==name)&(train==(split=='fit'))
            if not mask.any():continue
            report['groups'][name+'/'+split] = {'pairs':int(mask.sum()),'old_rmse':rms((tau-old)[mask].mean(1)),
                     'previous_rmse':rms((tau-previous)[mask].mean(1)),'new_rmse':rms((tau-updated)[mask].mean(1)),'direction_half_rms':rms(half[mask])}
    for i,(name,ident,role,*_) in enumerate(rows):
        for k,axis in enumerate(report['axes']):
            detail.append([name, ident, role, axis, centre[i,k], (tau-updated)[i,:,k].mean(),
                           half[i,k], tau[i,:,k].mean(), previous[i,:,k].mean(), updated[i,:,k].mean()])
    out=DATA/'analysis'
    with (out/'paired_residuals.csv').open('w', newline='',encoding='utf8') as f:
        w=csv.writer(f);w.writerow(['group','pose','role','axis','old_signed_Nm','new_signed_Nm','direction_half_Nm','measured_Nm','previous_model_Nm','updated_model_Nm']);w.writerows(detail)
    (out/'gravity_fit.json').write_text(json.dumps(report,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    for key,row in report['groups'].items():
        print(key,row['pairs'], [(row['old_rmse'][k],row['new_rmse'][k]) for k in axes])
    print('excluded',excluded)
if __name__=='__main__':
    fit()
