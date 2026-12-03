"""Check every nominal matrix leg with the installed ROS planner and bench-floor model."""
import csv
import json
import math
from pathlib import Path
import subprocess
import tempfile
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from bench_floor import floor_model, PACKAGE
from profiles import NAMES, ROWS, profile

def main():
    planner=Path(get_package_prefix(PACKAGE))/'lib'/PACKAGE/'right_arm_plan'
    duration=0.
    count=0
    with tempfile.TemporaryDirectory() as tmp:
        base=Path(tmp)
        model=base/'model'
        floor_model(Path(get_package_share_directory(PACKAGE))/'model',model)
        for i,row in enumerate(ROWS):
            for leg,p in enumerate(row['points'][:-1]):
                target,v,a=profile(i,leg)
                start=dict(zip(NAMES,map(math.radians,p)))
                start.update(right_link_009_1_joint=0.,right_link_009_2_joint=0.)
                req=dict(arm='right',mode='joint',joints=start,target=target,
                         velocity_scale=v,acceleration_scale=a,seed=416,obstacles=[])
                (base/'goal.json').write_text(json.dumps(req))
                path=base/'result.csv'
                path.unlink(missing_ok=True)
                proc=subprocess.run([planner,model,base/'goal.json',path],capture_output=True,text=True,timeout=15)
                if proc.returncode or not path.exists():
                    raise ValueError(f'段 {i+1} 程 {leg+1} 规划失败 {(proc.stderr or proc.stdout)[-240:]}')
                with path.open() as stream:
                    rows=list(csv.reader(stream))
                last=list(map(float,rows[-1]))
                if last[0]<=0 or max(abs(x-y) for x,y in zip(last[1:8],target))>1e-4:
                    raise ValueError(f'段 {i+1} 程 {leg+1} 的轨迹终点或时间无效')
                duration+=last[0]
                count+=1
    print(f'{len(ROWS)} 段 / {count} 程通过台架碰撞规划 · 轨迹合计 {duration:.1f} s')

if __name__=='__main__':
    main()

