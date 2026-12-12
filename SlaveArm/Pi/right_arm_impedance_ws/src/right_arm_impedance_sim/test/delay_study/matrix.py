"""Replay each condition to an independent, resumable result. Physical state is never published."""
import argparse, json, os
from concurrent.futures import ProcessPoolExecutor,as_completed
from pathlib import Path
from replay_control import Arm,run

arm=Arm()
def measure(cfg):
    file=Path(cfg.pop('out'))
    if file.exists():return
    row=run(arm,cfg)
    row.update(profile=cfg.get('jitter','periodic'),horizon_ms=cfg.get('horizon',cfg['rtt']),
               friction_scale=cfg.get('friction',1.),inertia_scale=cfg.get('inertia',1.),quantized=bool(cfg.get('quantized')))
    temp=file.with_suffix('.pending');temp.write_text(json.dumps(row));os.replace(temp,file)

if __name__=='__main__':
    import itertools,sys
    tag,mode,control,inputs,latency,conditions=sys.argv[1:7]
    delay=float(latency)
    dest=Path('outputs')/tag;dest.mkdir(parents=True,exist_ok=True)
    paths=sorted(Path('paths').glob(inputs+'_*.json'))
    if not paths:
        raise SystemExit('No frozen references matched the requested prefix')
    cases=[]
    for i,p in enumerate(paths):
        _,pt,axis,sg,kg=p.stem.split('_')
        if mode=='force' and axis not in ('x','y','z','rx','ry','rz','mixed'):continue
        cfg=dict(case=[int(pt),axis,int(sg),float(kg)],mode=mode,control=control,w=float(os.getenv('BANDWIDTH','16')),
                 obs_s=float(os.getenv('OBSERVER','.035')),rtt=delay,horizon=float(os.getenv('HORIZON',str(delay))),
                 path=str(p),out=str(dest/(p.stem+'.json')))
        if conditions in ('low','high'):
            cfg.update(friction=.5 if conditions=='low' else 1.5,inertia=.75 if conditions=='low' else 1.25,quantized=True)
        if conditions in ('causal','vary','measured','low','high'):
            cfg['estimate']=True
        if conditions=='vary':
            cfg.update(vary=True,sensor_fraction=.30,quantized=True,jitter='asymmetric_20_to_80ms')
        if conditions=='measured':
            cfg.update(sample_intervals=json.loads(Path('cadence.json').read_text()),sample_offset=i*13,jitter='recorded_device_sample_gaps',quantized=True)
        cases.append(cfg)
    with ProcessPoolExecutor(int(os.getenv('WORKERS','8'))) as pool:
        for job in as_completed([pool.submit(measure,c) for c in cases]):job.result()
    print(tag,len(cases),flush=True)
