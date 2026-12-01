"""Offline CoRig runtime test against a localhost software peer, never a robot.

Run only on the dedicated generated project. Synthetic observations are reset
after checking control-side radian units, source -> recorder -> native plot propagation.
"""
import argparse
import json
from pathlib import Path
import socket
import subprocess
import tempfile
import threading
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--cli', required=True)
    parser.add_argument('--data-dir', required=True)
    arguments = parser.parse_args()

    def api(operation, values=None):
        with tempfile.TemporaryDirectory(prefix='corig_left_verify_') as directory:
            path = Path(directory) / 'request.json'
            path.write_text(json.dumps(values or {}), encoding='utf-8')
            process = subprocess.run([arguments.cli, 'api', operation, '--json-file', str(path),
                '--data-dir', arguments.data_dir, '--wait'], capture_output=True, text=True, encoding='utf-8')
            answer = json.loads(process.stdout)
            if process.returncode or not answer.get('ok'):
                raise RuntimeError((operation, answer))
            return answer['result']

    if api('app.state')['project'] != '左从臂控制与标定 V1':
        raise RuntimeError('Wrong project; refusing to operate another design')
    listener = socket.socket()
    listener.bind(('127.0.0.1', 0))
    listener.listen(1)
    listener.settimeout(4)
    ended = threading.Event()
    commands = []
    errors = []

    def peer():
        try:
            connection, _ = listener.accept()
            with connection:
                connection.settimeout(0.02)
                pending = bytearray()
                sequence = 0
                burst_sent = False
                while not ended.is_set():
                    try:
                        data = connection.recv(4096)
                        if not data:
                            break
                        pending.extend(data)
                    except socket.timeout:
                        pass
                    while b'\n' in pending:
                        line, _, rest = pending.partition(b'\n')
                        pending[:] = rest
                        commands.append(json.loads(line))
                    burst = not burst_sent and any(command['action']=='axis_target' for command in commands)
                    if burst:
                        sequence = 10000
                        burst_sent = True
                    packets = []
                    for _ in range(64 if burst else 1):
                        feedback = {'time_ms': sequence*10, 'sample_time_s': sequence*.01,
                            'session': 123, 'h7_request_id': sequence+1, 'phase': 0,
                            'flags': 7, 'valid_mask': 255,
                            'position': [0.0]*7+[0.6],
                            'sample_fresh': not burst,
                            'home_closing_torque_nm': 0.05, 'home_relative_speed_rad_s': 0.0,
                            'home_contact_elapsed_ms': 20, 'home_contact_flags': 15,
                            'applied_target': [0.0]*7+[0.4], 'grip_drive_rad': -5.16,
                            'grip_drive_target_rad': -3.44, 'closed_coordinate_rad': 0.0,
                            'motor_link': [4]*8, 'motor_fault_mask': 0}
                        packets.append({'v':1,'kind':'sample','feedback':feedback})
                        sequence += 1
                    packets.append({'v':1,'kind':'status','usb_feedback_live':True,'usb_connected':True,
                        'tcp_connected':True,'owner':'OFFLINE TEST PEER','feedback':feedback})
                    connection.sendall(b''.join(json.dumps(packet).encode()+b'\n' for packet in packets))
                    time.sleep(0.02)
        except OSError as error:
            if not ended.is_set():
                errors.append(str(error))

    thread = threading.Thread(target=peer, daemon=True)
    thread.start()
    try:
        api('runtime.start')
        api('node.action', {'node': 'record', 'action': 'start', 'args': {}})
        api('node.action', {'node': 'left_arm', 'action': 'connect',
                           'args': {'host': '127.0.0.1', 'port': listener.getsockname()[1]}})
        deadline = time.monotonic() + 4
        while time.monotonic() < deadline:
            status = api('node.action', {'node': 'left_arm', 'action': 'read_status', 'args': {}})
            if status.get('feedback'):
                break
            time.sleep(0.05)
        assert status.get('feedback'), status
        # Exercise the real per-row QML click with every other input still blank.
        api('controls.set', {'id':'leftArm.target.7','page':'runtime','property':'text','value':'-1.25'})
        api('controls.click', {'id':'leftArm.sendAxis.7','page':'runtime'})
        deadline=time.monotonic()+3
        while not any(command['action']=='axis_target' for command in commands) and time.monotonic()<deadline:
            time.sleep(0.02)
        target=next(command for command in commands if command['action']=='axis_target')
        assert target['joint']==7 and target['value']==-1.25 and 'joint_rad' not in target
        assert not any(key in target for key in ('speed_rad_s','acceleration_rad_s2','torque_limit_nm'))
        api('controls.set', {'id':'leftArm.target.3','page':'runtime','property':'text','value':'0.375'})
        api('controls.click', {'id':'leftArm.sendAxis.3','page':'runtime'})
        deadline=time.monotonic()+3
        while not any(command.get('joint')==3 for command in commands) and time.monotonic()<deadline:
            time.sleep(.02)
        assert any(command['action']=='axis_target' and command.get('joint')==3 and command['value']==.375
                   for command in commands)
        controls={item['id']:item for item in api('controls.list',{'page':'runtime'})}
        for control,value in (('leftArm.feedback.7','-5.160'),('leftArm.appliedTarget.7','-3.440'),
                              ('leftArm.openingFeedback','0.600'),('leftArm.openingApplied','0.400')):
            assert controls[control]['text']==value,(control,controls.get(control))
        assert not controls['leftArm.target.0']['enabled']
        for index in range(1,8):
            assert controls['leftArm.sendAxis.'+str(index)]['enabled']
        assert 'leftArm.target.8' not in controls
        assert all(name not in controls for name in ('leftArm.speed','leftArm.acceleration','leftArm.torqueLimit'))
        assert controls['leftArm.openingTarget']['visible'] and controls['leftArm.sendCoupledRoll']['visible']
        api('node.action',{'node':'left_arm','action':'command','args':{'action':'opening','opening':0.25,
            }})
        api('node.action',{'node':'left_arm','action':'command','args':{'action':'coupled_roll','value':2.0,
            }})
        deadline=time.monotonic()+3
        while not any(command['action']=='coupled_roll' for command in commands) and time.monotonic()<deadline:
            time.sleep(0.02)
        assert any(command['action']=='opening' and command['opening']==0.25 and 'joint_rad' not in command for command in commands)
        assert any(command['action']=='coupled_roll' and command['value']==2.0 for command in commands)
        # Real QML input and button: all nine values belong to one HOME request.
        home={'home_speed_rad_s':0.3,'home_acceleration_rad_s2':0.6,'grip_torque_limit_nm':1.0,
              'contact_torque_nm':0.4,'contact_speed_rad_s':0.02,'home_max_travel_rad':2.0,
              'level_speed_rad_s':0.2,'contact_duration_ms':100,'home_timeout_ms':5000}
        for key,value in home.items():
            api('controls.set', {'id':'leftArm.home.'+key,'page':'runtime','property':'text','value':str(value)})
        api('controls.click', {'id':'leftArm.home','page':'runtime'})
        deadline=time.monotonic()+3
        while not any(command['action']=='home' for command in commands) and time.monotonic()<deadline:
            time.sleep(.02)
        actual=next(command for command in commands if command['action']=='home')
        assert actual['home_parameters']==home,actual
        captured=api('capture',{'target':'runtime'})
        print('Offline motor/pair UI capture:',captured['path'])
        curve = api('node.action', {'node': 'curves', 'action': 'read_data', 'args': {}})
        assert 'home_closing_torque_nm' in json.dumps(curve), curve
        assert api('app.state')['runtime']['failed'] == 0
        time.sleep(0.2)
        retained = api('node.action', {'node':'curves','action':'read_data','args':{'channel':'time_ms','limit':2000}})
        points = retained['channels']['time_ms']['points']
        burst = [point for point in points if 100000 <= point[1] < 100640]
        assert [point[1] for point in burst] == list(range(100000, 100640, 10)), burst
        assert all(abs(burst[index][0] - burst[index-1][0] - 0.01) < 1e-8
                   for index in range(1, len(burst))), burst
        recorder = api('app.state')['runtime']['nodes']['record']['state']
        assert recorder['records'] >= 64, recorder
        print('PASS all 64 burst samples retained in order, with 10ms sampling intervals; recorder records:', recorder['records'])
        print('PASS native eight-motor sends, Yaw disabled, Opening in center, independent vs coupled actions, recorder/plot; offline peer only')
    finally:
        ended.set()
        api('node.action', {'node': 'left_arm', 'action': 'disconnect', 'args': {}})
        api('runtime.stop')
        api('runtime.reset')
        thread.join(timeout=2)
        listener.close()
    assert not errors, errors


if __name__ == '__main__':
    main()
