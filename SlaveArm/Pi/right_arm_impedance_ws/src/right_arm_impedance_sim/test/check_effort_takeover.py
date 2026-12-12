"""Replay stationary grants and exercise an unclamped joint near each travel boundary."""
import argparse
import json
from pathlib import Path

import numpy as np
from predicted_impedance import PredictiveImpedance
from statics import Arm


def controller(arm):
    cfg = arm.config
    gains = cfg["combined_impedance"]
    law = PredictiveImpedance(arm, arm.empty_joint_inertia(),
        cfg["cartesian_simulation"]["joint_damping_Nms_per_rad"], "blend", .040)
    return law, np.r_[gains["linear_stiffness"], gains["angular_stiffness"]], np.r_[
        gains["linear_damping"], gains["angular_damping"]]


def replay(arm, filename):
    def wrist(values):
        if values is None or len(values) != 8:
            return None
        motors = np.asarray(values,dtype=float)
        if not np.isfinite(motors).all():
            return None
        joint = motors[:7].copy()
        joint[6] += motors[7]
        return joint

    rows = [json.loads(line) for line in Path(filename).read_text().splitlines()]
    for session, epoch in (row["key"] for row in rows if row["event"] == "session_start"):
        ticks = [v for row in rows for v in row.get("effort_ticks", [])
                 if (v["session"], v["epoch"]) == (session, epoch)]
        drive = [v for row in rows for v in row.get("drive_samples", [])
                 if (v["session"], v["epoch"]) == (session, epoch) and v["valid_mask"] == 255]
        if not ticks or not drive:
            continue
        law, k, d = controller(arm)
        base = ticks[0]["stamp"]
        results, original = [], []
        for v in ticks:
            # Logs predating the fix begin at ACTIVE. Never backfill the initial
            # missing pressure reports from a future physical observation.
            usable = [x for x in drive if ((v["stamp"]-x["sample_ms"]) & 0xffffffff) <= 100
                      and x["host_received_s"] <= v["host_sent_s"] and wrist(x["feedback_torque_nm"]) is not None]
            if not usable:
                continue
            x = usable[-1]
            elapsed_ms = (v["stamp"]-base) & 0xffffffff
            age_ms = (v["stamp"]-x["sample_ms"]) & 0xffffffff
            observation = ((elapsed_ms-age_ms)*.001, wrist(x["feedback_torque_nm"]),
                           np.array(x["position"][:7]), np.array(x["velocity_rad_s"][:7]))
            law.horizon = v["prediction_ms"]*.001
            q, dq, rq, rv = (np.array(v[name]) for name in ("q","dq","reference_q","reference_dq"))
            tau = law.step(elapsed_ms*.001, q[:7], dq[:7], rq, rv,
                v["host_reference_s"], k, d, 0., observation, applied=wrist(x.get("output_nm")))
            results.append(tau[1]); original.append(v["sent"][1])
        if results:
            print(json.dumps(dict(epoch=epoch, paired=len(results),
                recorded_range_Nm=[min(original),max(original)], replay_range_Nm=[min(results),max(results)])))
            assert np.ptp(results) < np.ptp(original)


def boundary_case(args):
    """Pitch1 test plant. Integrate beyond limits to expose trips; never clip its position."""
    inertia, loss, delay_ms, side, move, mass, gravity_scale = args
    arm=Arm(); law,k,d=controller(arm)
    q=np.array([-.1454,.0102,-.0132,.0402,-.0262,.0746,6.2904])
    bound=arm.low[1] if side==1 else arm.high[1]
    q[1]=bound+side*.0102
    ref=q.copy(); v=np.zeros(7); v[1]=-side*.006
    _,_,j=arm.fk(q)
    nominal=arm.gravity(q)+mass*9.80665*j[2]
    # Lower-limit hold pressure in the field was below fitted gravity. Mirror
    # that error at the upper limit and add the payload contribution in both.
    actual=nominal.copy(); actual[1]-=side*1.6
    support=actual[1]; motor=target=actual[1]
    probe=q.copy(); probe[1]+=side*.05
    slope=(arm.gravity(probe)[1]+mass*9.80665*arm.fk(probe)[2][2,1]-nominal[1])/(side*.05)
    delivered=[]; report=None; origin=q[1]; margin=float("inf"); max_speed=0.
    for i in range(2601):
        t=i*.001
        if i%20==0:
            sensed=q.copy(); sensed[1]=round(q[1]/.00038)*.00038
            velocity=v.copy(); velocity[1]=round(v[1]/.0122)*.0122
            report=(t,actual.copy(),sensed,velocity)
        if i%10==0:
            x=np.clip((t-1.)/.8,0.,1.) if move else 0.
            ref[1]=origin+side*.05*x*x*(3.-2.*x)
            rv=np.zeros(7); rv[1]=side*.05*6*x*(1.-x)/.8
            measured=q.copy(); measured[1]=round(q[1]/.0002)*.0002
            speed=v.copy(); speed[1]=round(v[1]/.0122)*.0122
            # Only board acceptance is timestamped in the hardware; drive lag is separate.
            if i>=40:law.horizon=delay_ms*.001
            cmd=law.step(t,measured,speed,ref,rv,t,k,d,mass,report)
            delivered.append((i+delay_ms,cmd[1]))
        while delivered and delivered[0][0]<=i:
            target=delivered.pop(0)[1]
        unloading=abs(target)<abs(motor) or target*motor<=0
        step=.16 if not unloading else max(.16,min(abs(motor),.64))
        motor+=np.clip(target-motor,-step,step)
        actual[1]+=(motor-actual[1])*(-np.expm1(-.001/.012))
        v[1]+=.001*(actual[1]-support-gravity_scale*slope*(q[1]-origin)-loss*v[1])/inertia
        q[1]+=.001*v[1]
        margin=min(margin,side*(q[1]-bound)); max_speed=max(max_speed,abs(v[1]))
    return dict(case=args,min_margin_rad=margin,end_error_rad=abs(q[1]-ref[1]),peak_speed=max_speed)


if __name__ == "__main__":
    from itertools import product
    from concurrent.futures import ProcessPoolExecutor
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("logs",nargs="*")
    parser.add_argument("--closed-loop",action="store_true")
    args=parser.parse_args()
    for path in args.logs:replay(Arm(),path)
    if args.closed_loop:
        # Sensitivity bracket, not new identified physical motor parameters.
        cases=product((.04,.18,1.238),(.8,5.),(10,40),(-1,1),(False,True),(0.,.4),(0.,1.))
        with ProcessPoolExecutor(max_workers=6) as pool:rows=list(pool.map(boundary_case,cases))
        print(json.dumps(dict(cases=len(rows),worst_margin=min(rows,key=lambda r:r["min_margin_rad"]),
            worst_error=max(rows,key=lambda r:r["end_error_rad"]),peak_speed=max(r["peak_speed"] for r in rows))))
        assert all(r["min_margin_rad"]>0 and r["end_error_rad"]<.01 for r in rows)
