"""Measure the Pi controller using recorded H7 joint feedback, without a device writer."""
import argparse
import csv
import ctypes
import json
import multiprocessing as mp
from queue import Empty, Full
from pathlib import Path
import platform
import time

import numpy as np
from scipy.spatial.transform import Rotation
from reference_load_control import LoadControl, RedundantPosture
from statics import Arm, NAMES


class NativeArm(Arm):
    """Use the packaged H7-derived FK on the Linux host, retaining the calibrated model."""
    kinematics_tolerance = 7.e-7

    class Pose(ctypes.Structure):
        _fields_ = [('position', ctypes.c_float * 3), ('quat', ctypes.c_float * 4)]

    def __init__(self, share, library):
        super().__init__(share, library)
        vector = np.ctypeslib.ndpointer(np.float32, 1, (7,), flags='C_CONTIGUOUS')
        matrix = np.ctypeslib.ndpointer(np.float32, 2, (6, 7), flags='C_CONTIGUOUS')
        self.native = self._firmware.ArmTcp_Kinematics
        self.native.argtypes = (vector, ctypes.POINTER(self.Pose), matrix)
        self.native.restype = None

    def fk(self, q):
        pose = self.Pose()
        jac = np.empty((6, 7), dtype=np.float32)
        self.native(np.ascontiguousarray(q, np.float32), ctypes.byref(pose), jac)
        return np.array(pose.position), Rotation.from_quat(pose.quat).as_matrix(), jac.astype(float)


def summary(values):
    return {name: round(float(np.percentile(values, pct)), 4)
            for name, pct in [('p50_ms', 50), ('p95_ms', 95), ('p99_ms', 99), ('max_ms', 100)]}


def run_posture_worker(posture, contacts, incoming, outgoing):
    """Compute candidates away from the 5 ms loop, with at most one queued request."""
    fingers = np.full(2, np.pi/12)
    com_tool = np.zeros(3)
    previous = None
    while True:
        job = incoming.get()
        if job is None:
            return
        stamp, sent, reference, correction = job
        dt = .04 if previous is None else min(.12, stamp - previous)
        previous = stamp
        started = time.perf_counter_ns()
        q, _ = posture.update(stamp, dt, reference, correction, payload=0.,
                              com_tool=com_tool, fingers=fingers, contacts=contacts)
        try:
            outgoing.put_nowait(((time.perf_counter_ns()-started)/1.e6,
                                 (time.perf_counter_ns()-sent)/1.e6, q))
        except Full:
            pass


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('share', type=Path)
    parser.add_argument('library', type=Path)
    parser.add_argument('csv', type=Path)
    parser.add_argument('--iterations', default=3000, type=int)
    parser.add_argument('--native-fk', action='store_true')
    parser.add_argument('--fast-only', action='store_true')
    parser.add_argument('--paced-worker', action='store_true')
    parser.add_argument('--collision-model', type=Path)
    args = parser.parse_args()
    with args.csv.open() as stream:
        samples = [(np.array([float(row[f'q{i}']) for i in range(7)]),
                    np.array([float(row[f'v{i}']) for i in range(7)]),
                    np.array([float(row[f'tau{i}']) for i in range(7)]))
                   for row in csv.DictReader(stream)]
    model = Arm(args.share, args.library)
    arm = NativeArm(args.share, args.library) if args.native_fk else model
    if args.native_fk:
        for q, _, _ in samples:
            for native, expected in zip(arm.fk(q), model.fk(q), strict=True):
                np.testing.assert_allclose(native, expected, atol=3.e-6, rtol=0.)
    cfg = arm.config
    settings = cfg['load_compensation_preview']
    motor = cfg['motor_catalogue']
    ratios = np.abs(cfg['motor_signed_ratio'][:7])
    peak = ratios * motor['peak_Nm'][:7]
    sustained = ratios * motor['rated_Nm'][:7]
    peak[-1] -= motor['grip_coordinate_reserve_Nm']
    sustained[-1] -= motor['grip_coordinate_reserve_Nm']
    gains = settings['gains']
    k = np.r_[gains['linear_stiffness'], gains['angular_stiffness']]
    d = np.r_[gains['linear_damping'], gains['angular_damping']]
    ctrl = LoadControl(arm, settings, peak, sustained)
    posture = RedundantPosture(arm, sustained, settings)
    contacts = None
    if args.collision_model:
        from right_arm_sim_contacts import SimulationContacts
        contacts = SimulationContacts(str(args.collision_model), NAMES + [
            'right_link_009_1_joint', 'right_link_009_2_joint'])
    no_com = np.zeros(3)
    fingers = np.full(2, np.pi/12)
    ready = np.zeros(7)
    fast, secondary, total, search, worker_elapsed = [], [], [], [], []
    dropped = late = slots_skipped = 0
    worker = None
    if args.paced_worker:
        # This Linux board benchmark forks before entering either control loop.
        context = mp.get_context('fork')
        inbox, outbox = context.Queue(maxsize=1), context.Queue(maxsize=1)
        worker = context.Process(target=run_posture_worker, args=(posture, contacts, inbox, outbox), daemon=True)
        worker.start()
    due = None
    for i in range(args.iterations + 160):
        q, velocity, base = samples[i % len(samples)]
        # A bounded TCP tracking demand drives the measured-state samples
        # through both the unconstrained and the torque-constrained paths.
        reference = np.clip(q + np.array([.012, .021, .028, -.016, .011, -.017, .008]),
                            arm.low, arm.high)
        if worker is not None:
            now = time.perf_counter_ns()
            due = now if due is None else due + 5_000_000
            missed = (now - due) // 5_000_000
            if missed > 0:
                due += missed * 5_000_000
                if i >= 160:
                    slots_skipped += missed
            elif due > now:
                time.sleep((due-now)/1.e9)
        stamp = i * .005
        support = arm.gravity(q)
        begin = time.perf_counter_ns()
        effort = ctrl.step((stamp, q, velocity, ready, ready, None, support, base),
                           reference, np.zeros(7), k, d)
        mid = time.perf_counter_ns()
        goes_search = not args.fast_only and stamp >= posture.next_search
        projected = reference
        if worker is not None:
            if i % 8 == 0:
                try:
                    inbox.put_nowait((stamp, mid, reference, ctrl.bias.copy()))
                except Full:
                    if i >= 160:
                        dropped += 1
            try:
                elapsed, age, projected = outbox.get_nowait()
                if i >= 160:
                    search.append(elapsed)
                    worker_elapsed.append(age)
            except Empty:
                pass
        elif not args.fast_only:
            projected, _ = posture.update(stamp, .005, reference, ctrl.bias,
                                         payload=0., com_tool=no_com, fingers=fingers, contacts=contacts)
        end = time.perf_counter_ns()
        assert np.isfinite(effort).all() and np.isfinite(projected).all()
        if i >= 160:
            fast.append((mid-begin)/1.e6)
            secondary.append((end-mid)/1.e6)
            total.append((end-begin)/1.e6)
            if goes_search and worker is None:
                search.append((end-mid)/1.e6)
            if worker is not None:
                late += end > due + 5_000_000
    if worker is not None:
        if worker.exitcode is not None:
            raise RuntimeError(f'Posture worker exited {worker.exitcode}')
        worker.terminate()
        worker.join()
    print(json.dumps({'hostname':platform.node(), 'arch':platform.machine(), 'native_fk':args.native_fk,
                      'archived_frames':len(samples), 'iterations':len(fast), 'fast_control':summary(fast),
                      'posture_update':None if args.fast_only else summary(secondary),
                      'posture_search':summary(search) if search else None,
                      'serial_total':summary(total),
                      'fast_over_5_ms':sum(x>5 for x in fast), 'serial_over_5_ms':sum(x>5 for x in total),
                      'qp_solves_including_warmup':ctrl.allocator.qp_solves,
                      'paced_worker':args.paced_worker,
                      'worker_age':summary(worker_elapsed) if worker_elapsed else None,
                      'worker_results':len(worker_elapsed),
                      'worker_mailbox_full':dropped, 'missed_starts':slots_skipped, 'completed_late':late,
                      'collision_geometry_in_timing':contacts is not None}, indent=2))


if __name__ == '__main__':
    main()
