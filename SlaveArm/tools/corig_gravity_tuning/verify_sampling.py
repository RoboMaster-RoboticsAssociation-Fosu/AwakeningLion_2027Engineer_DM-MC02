"""Exercise the native single-arm CoRig workflow with an isolated localhost H7 test peer."""

import argparse
import json
from pathlib import Path
import select
import socket
import subprocess
import sys
import tempfile
import threading
import time

import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cli', required=True)
    parser.add_argument('--data-dir', required=True)
    args = parser.parse_args()
    root = Path(__file__).resolve().parent
    sys.path.insert(0, str(root.parent))
    from corig_gravity_tuning.gravity_identification import gravity_regressor
    from corig_gravity_tuning.gravity_sampling import ROLL2_AXIS, arm_model, make_plan

    measured = [.1, .35, 0., .48, 0., .1, -.12]
    make_rows = gravity_regressor(arm_model())
    expected_parameters = np.linspace(-.1, .15, 28)
    opening = .016
    setup_target = [0., .3945, 0., .5324, 0., 0., 0.]
    reached_setup = [0., .3945, 0., .5324, 0., .018, 0.]
    program, _ = make_plan(reached_setup, .5, .20, 8)
    route = program[1][1]
    negative = next(i for i, (_, direction) in enumerate(route) if direction == 'negative')
    before_negative, _ = route[negative - 1]
    negative_goal, _ = route[negative]
    negative_axis = next(i for i, (a, b) in enumerate(zip(before_negative, negative_goal)) if a != b)
    commands = []
    sampling_targets = []
    errors = []
    stopped = threading.Event()
    interrupt = threading.Event()
    mismatch = threading.Event()

    def device(listener):
        """Return stationary H7 samples and deterministic ROS action outcomes."""
        try:
            connection, _ = listener.accept()
            with connection:
                connection.settimeout(.2)
                pending = bytearray()
                request_id = 0
                ros_motion = None
                setup_arrival = None
                inject_gap = True
                inject_offset = True
                stamp = 0
                while not stopped.is_set():
                    if select.select([connection], [], [], .006)[0]:
                        raw = connection.recv(8192)
                        if not raw:
                            break
                        pending.extend(raw)
                    while b'\n' in pending:
                        line, _, rest = pending.partition(b'\n')
                        pending[:] = rest
                        command = json.loads(line)
                        operation = command['action']
                        if operation == 'heartbeat':
                            continue
                        request_id = command['id']
                        assert operation in ('ros_move', 'stop'), command
                        if operation == 'ros_move':
                            completion_stamp = stamp + 10
                            start_joint_rad = measured[:]
                            failed = False
                            if command.get('named_state') == 'initial':
                                # The ROS action accepts a stopped arm with residual error.
                                measured[:] = [.020] + [0.] * 6
                            elif command.get('joint_rad') == setup_target and setup_arrival is None:
                                # Publish completion before the matching measured frame is
                                # consumed, then simulate a settled Pitch3 residual error.
                                setup_arrival = stamp + 800
                                completion_stamp = setup_arrival
                            elif 'joint' in command:
                                assert 'joint_rad' not in command
                                measured[command['joint']] = command['value']
                                if inject_offset:
                                    # A stationary shift on an idle axis becomes the next
                                    # waypoint's actual start and is included in the fit.
                                    measured[0] += .021
                                    inject_offset = False
                                if inject_gap and command['id'] > 10:
                                    # A dropped batch of feedback restarts the current window.
                                    stamp += 130
                                    inject_gap = False
                                if (mismatch.is_set() and command['joint'] == negative_axis
                                        and command['value'] == negative_goal[negative_axis]
                                        and start_joint_rad[negative_axis] == before_negative[negative_axis]):
                                    # Both arrivals pass ROS, but their measured Roll2 angles differ.
                                    measured[ROLL2_AXIS] += .040
                                    mismatch.clear()
                                sampling_targets.append(measured[:])
                                if interrupt.is_set():
                                    interrupt.clear()
                                    failed = True
                            else:
                                assert command['joint_rad'] == reached_setup, command
                                measured[:] = command['joint_rad']
                            ros_motion = (dict(id=request_id, phase='failed', message='验证：轨迹流中断')
                                          if failed else dict(id=request_id, phase='completed',
                                              start_joint_rad=start_joint_rad,
                                              completed_sample_time_s=completion_stamp * .001))
                        commands.append(command)
                    stamp += 10
                    if stamp == setup_arrival:
                        measured[:] = reached_setup
                    tau = (make_rows(measured) @ expected_parameters).tolist() + [0.]
                    feedback = {
                        'time_ms': stamp, 'sample_time_s': stamp * .001, 'session': 7,
                        'request_id': request_id, 'h7_request_id': request_id,
                        'diagnostics_version': 3, 'motion_feedback_mask': 255,
                        'valid_mask': 255, 'flags': 231, 'phase': 5,
                        'motor_link': [4]*8, 'motor_fault_mask': 0, 'sample_fresh': True,
                        'position': measured[:] + [opening], 'applied_target': measured[:] + [opening],
                        # The angle is stationary even when a Roll3 speed code exceeds 0.03 rad/s.
                        'velocity_rad_s': [0.]*6+[.042734,0.], 'feedback_torque_nm': tau,
                        'joints_still': setup_arrival is None or stamp >= setup_arrival,
                        'timed_reference': True,
                        'grip_drive_rad': -4.192, 'grip_drive_target_rad': -4.192,
                    }
                    packet = {'v': 1, 'kind': 'sample', 'feedback': feedback}
                    outgoing = json.dumps(packet).encode() + b'\n'
                    if stamp % 50 == 0:
                        status = dict(v=1, kind='status', usb_feedback_live=True, ros_planning=True,
                                      feedback_in_samples=True, ros_ready=True, ros_motion=ros_motion)
                        outgoing += json.dumps(status).encode() + b'\n'
                    connection.sendall(outgoing)
                    time.sleep(.003)
        except (TimeoutError, OSError, ValueError, KeyError, AssertionError) as error:
            if not stopped.is_set():
                errors.append(repr(error))

    with tempfile.TemporaryDirectory(prefix='corig_test_sampling_') as directory, socket.socket() as listener:
        temp = Path(directory)
        request = temp / 'api.json'

        def api(operation, values=None):
            request.write_text(json.dumps(values or {}, ensure_ascii=False), encoding='utf-8')
            process = subprocess.run([args.cli, 'api', operation, '--json-file', str(request),
                                      '--data-dir', args.data_dir, '--wait'],
                                     capture_output=True, text=True, encoding='utf-8')
            response = json.loads(process.stdout)
            assert response['ok'], (operation, response)
            return response['result']

        def action(name, values=None):
            return api('node.action', {'node': 'arm', 'action': name, 'args': values or {}})

        def wait_for(condition, seconds=10, *, allow_cancelled=False):
            end = time.monotonic() + seconds
            last = {}
            while time.monotonic() < end:
                assert not errors, errors
                # Read the normal published status without interrupting the Python worker
                # with a separate action while it prepares the collision-checked routes.
                node = api('node.state', {'node': 'arm', 'detailed': True})
                last = node.get('outputs', {}).get('status') or {}
                if condition(last):
                    return last
                if not allow_cancelled and (last.get('sampling') or {}).get('phase') == 'cancelled':
                    break
                time.sleep(.07)
            raise AssertionError((last.get('sampling') or last.get('message'), errors, commands[-3:]))

        project = api('app.state')
        assert project['project'] == '单臂重补调试 V2' and not project['dirty']
        assert Path(project['path']).resolve().parent == root
        assert not project['runtime']['active']
        listener.bind(('127.0.0.1', 0))
        listener.listen(1)
        listener.settimeout(8)
        worker = threading.Thread(target=device, args=(listener,), daemon=True)
        worker.start()
        try:
            api('workspace.open', {'page': 'runtime', 'activate': True})
            api('runtime.start')
            action('connect', {'host': '127.0.0.1', 'port': listener.getsockname()[1]})
            wait_for(lambda s: (s.get('transport') or {}).get('ros_planning') is True)
            api('controls.set', {'id':'gravity.confirmWorkspace','page':'runtime','property':'checked','value':True})
            api('controls.click', {'id':'gravity.armHome','page':'runtime'})
            home = wait_for(lambda s: s.get('sampling', {}).get('phase') == 'completed', 30)
            assert '1.1°' in home['sampling']['message'] and measured == [.020] + [0.] * 6, home
            blocked = action('prepare_sampling', {'confirmed': True})
            assert not blocked['ok'] and '中间开度' in blocked['error'], blocked
            opening = .5
            wait_for(lambda s: (s.get('feedback') or {}).get('position', [None]*8)[7] == .5, allow_cancelled=True)
            before_prepare = len(commands)
            api('controls.click', {'id':'gravity.prepareSampling','page':'runtime'})
            wait_for(lambda s: s.get('sampling', {}).get('phase') == 'positioning')
            premature = action('start_sampling', {'confirmed': True})
            assert not premature['ok'], premature
            plan = wait_for(lambda s: s.get('sampling', {}).get('phase') == 'ready', 55)
            assert plan['sampling']['poses'] == 8 and plan['sampling']['rank'] == 12
            roll2_text = plan['sampling']['message'].split('Roll2 双向接近各 ', 1)[1]
            roll2_travel = float(roll2_text.split(' rad', 1)[0])
            moves = [command for command in commands[before_prepare:] if command['action'] == 'ros_move']
            assert len(moves) == 1 and moves[0]['joint_rad'] == setup_target, moves
            assert measured == reached_setup, measured
            before = len(commands)
            api('controls.click', {'id':'gravity.startSampling','page':'runtime'})
            wait_for(lambda s: (s.get('sampling', {}).get('done') or 0) >= 1)
            interrupt.set()
            paused = wait_for(lambda s: s.get('sampling', {}).get('phase') == 'suspended')
            assert paused['sampling']['done'] == 1 and '轨迹流中断' in paused['sampling']['message'], paused
            after_stop = len(commands)
            time.sleep(.20)
            assert not any(c['action'] == 'ros_move' for c in commands[after_stop:])
            for previous_limit, next_limit in (('0.025', '0.035'), ('0.035', '0.045')):
                mismatch.set()
                api('controls.click', {'id':'gravity.startSampling','page':'runtime'})
                wait_for(lambda s: s.get('sampling', {}).get('phase') == 'running')
                bad_pair = wait_for(lambda s: s.get('sampling', {}).get('phase') == 'suspended')
                assert bad_pair['sampling']['done'] == 1
                diagnostic = bad_pair['sampling']['message']
                assert '姿态 2 正反向停稳姿态不一致' in diagnostic
                assert 'Roll2' in diagnostic and '0.040000 rad' in diagnostic
                assert f'上限 {previous_limit} rad' in diagnostic
                assert f'下次补采容差 {next_limit} rad' in diagnostic
                assert not mismatch.is_set()
            after_mismatch = len(commands)
            time.sleep(.20)
            assert not any(c['action'] == 'ros_move' for c in commands[after_mismatch:])
            mismatch.set()
            api('controls.click', {'id':'gravity.startSampling','page':'runtime'})
            final = wait_for(lambda s: s.get('sampling', {}).get('phase') == 'completed'
                             and s.get('fit_report'), 85)
            result = final['fit_report']
            assert result['fit_poses'] == 8 and result['validation_poses'] == 0
            assert result['pair_tolerances_rad'] == {'pose-2': .045}
            assert not mismatch.is_set() and max(result['fit_rmse_nm']) < .001
            restart = [c for c in commands[after_stop:] if c['action'] == 'ros_move']
            assert restart and restart[0]['joint_rad'] == reached_setup
            retry = [c for c in commands[after_mismatch:] if c['action'] == 'ros_move']
            assert retry and retry[0]['joint_rad'] == reached_setup and 'joint' in retry[1]
            assert any(c.get('joint') == ROLL2_AXIS for c in commands[before:after_stop])
            assert any(abs(max(abs(a-b) for a,b in zip(start,end)) - .5) < 1e-9
                       for start,end in zip(sampling_targets,sampling_targets[1:]))
            # 确认实际发出的 Roll2 目标包含界面显示的正反向行程。
            roll2_steps = [end[ROLL2_AXIS] - start[ROLL2_AXIS]
                           for start, end in zip(sampling_targets, sampling_targets[1:])]
            assert any(abs(step - roll2_travel) < 1e-9 for step in roll2_steps)
            assert any(abs(step + roll2_travel) < 1e-9 for step in roll2_steps)
            assert measured == reached_setup, measured
            export = temp / 'parameters.json'
            action('export_fit', {'path': str(export)})
            document = json.loads(export.read_text(encoding='utf-8'))
            assert document['format'] == 'corig-gravity-fit' and len(document['parameters']) == 28
            assert not errors, errors
            print(json.dumps({'home': True, 'poses': 8, 'observable_rank': result['rank'],
                              'samples': result['samples'], 'waypoints': len(commands)}, ensure_ascii=False))
        finally:
            stopped.set()
            api('runtime.stop')
            api('runtime.reset')
            worker.join(timeout=5)


if __name__ == '__main__':
    main()

