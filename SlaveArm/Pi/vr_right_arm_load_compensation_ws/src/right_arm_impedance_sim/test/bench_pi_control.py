"""Board benchmark. Runs the shipped controller and planner without opening a robot interface."""
import argparse
import json
import os
import platform
import subprocess
import tempfile
import threading
import time
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation
from acceptance_clock import AcceptanceClock
from predicted_impedance import PredictiveImpedance
from statics import Arm, NAMES


def summary(values):
    return dict(zip(('p50','p95','p99','max'), np.percentile(values, [50,95,99,100]).round(3)))


def plan_work(binary, model, cases, stopped, results):
    with tempfile.TemporaryDirectory() as directory:
        request = Path(directory)/'request.json'
        while not stopped.is_set():
            for case in cases:
                if stopped.is_set():
                    return
                request.write_text(json.dumps(case))
                at = time.perf_counter_ns()
                plan = subprocess.run([str(binary),str(model),str(request),str(request.with_suffix('.csv'))],
                                      text=True, capture_output=True, timeout=12)
                elapsed = (time.perf_counter_ns()-at)*1e-6
                results.append(dict(wall_ms=elapsed, success=plan.returncode==0,
                                    detail=(plan.stdout or plan.stderr).strip()[-500:]))


def benchmark(arm, steps, binary, model, native=False):
    factory=PredictiveImpedance
    if native:
        from pi_controller import PiController
        factory=PiController
    period = 10_000_000
    conf = arm.config
    poses = np.array(conf['poses_rad'])
    gains = conf['combined_impedance']
    k = np.r_[gains['linear_stiffness'],gains['angular_stiffness']]
    d = np.r_[gains['linear_damping'],gains['angular_damping']]
    cases = []
    for pose in poses:
        xyz,rot,_ = arm.fk(pose + [.035,.02,.015,.01,0.,0.,0.])
        joints = dict(zip(NAMES,pose))
        joints.update(right_link_009_1_joint=0.,right_link_009_2_joint=0.)
        cases.append(dict(arm='right',mode='pose',joints=joints,target=dict(xyz=xyz.tolist(),
                          xyzw=Rotation.from_matrix(rot).as_quat().tolist()),seed=13))
    stopped = threading.Event()
    plans = []
    worker = None
    if binary:
        worker = threading.Thread(target=plan_work,args=(binary,model,cases,stopped,plans))
        worker.start()
    costs, completion = [], []
    single_late=0
    worst = streak = skipped = 0
    try:
        for pose in poses:
            for mass in (0.,.4):
                law = factory(arm,arm.empty_joint_inertia(),conf['cartesian_simulation']['joint_damping_Nms_per_rad'],
                                          'blend',AcceptanceClock().estimate_ms*.001)
                trace=[]
                for i in range(steps):
                    t = i*.01
                    offsets = np.arange(7)*.2
                    q = pose+.01*np.sin(t*2+offsets)
                    v = .02*np.cos(t*2+offsets)
                    ref = pose+.015*np.sin(t*2+offsets+.1)
                    rv = .03*np.cos(t*2+offsets+.1)
                    effort = arm.gravity(q)+mass*9.80665*arm.fk(q)[2][2]
                    trace.append((t,q,v,ref,rv,effort))
                deadline = time.monotonic_ns()
                streak = 0
                for t,q,v,ref,rv,effort in trace:
                    remaining = (deadline-time.monotonic_ns())*1e-9
                    if remaining>0: time.sleep(remaining)
                    start = time.monotonic_ns()
                    out=law.step(t,q,v,ref,rv,t,k,d,mass,(t,effort,q,v),applied=effort)
                    end = time.monotonic_ns()
                    if not np.isfinite(out).all(): raise ValueError('nonfinite torque')
                    costs.append((end-start)*1e-6)
                    completion.append((end-deadline)*1e-6)
                    missed=max(0,(end-deadline)//period)
                    skipped += missed
                    single_late=max(single_late,missed)
                    streak = streak+1 if missed else 0
                    worst = max(streak,worst)
                    deadline += (1+missed)*period
    finally:
        stopped.set()
        if worker: worker.join()
    return dict(native=native, arch=platform.machine(),hostname=platform.node(),n=len(costs),period_ms=10,
                payloads_kg=[0,.4],poses=len(poses),compute_ms=summary(costs),completion_ms=summary(completion),
                skipped_periods=skipped,overdue_commands=int(np.sum(np.array(completion)>10)),
                longest_run_of_late_commands=int(worst),worst_slots_skipped_in_one_command=int(single_late),plans=plans)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('--steps',type=int,default=300)
    parser.add_argument('--planner',type=Path)
    parser.add_argument('--model',type=Path)
    parser.add_argument('--native',action='store_true')
    args=parser.parse_args()
    print(json.dumps(benchmark(Arm(),args.steps,args.planner,args.model,args.native),allow_nan=False))
