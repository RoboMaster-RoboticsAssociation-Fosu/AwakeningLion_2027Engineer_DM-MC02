#!/usr/bin/env python3
"""Exercise the copied VR transport and the live load-control ROS graph."""
import json

import numpy as np
import rclpy
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from std_msgs.msg import String

from verify_right_arm_standalone import Probe


def main():
    rclpy.init()
    probe = None
    try:
        probe = Probe()
        observations = []

        def receive(message):
            observations.append(json.loads(message.data))

        probe.create_subscription(String, '/impedance_sim/dynamic_result', receive, 5)
        probe.wait(lambda: observations and len(probe.joints) == 9 and probe.status.get('ready'),
                   15, 'VR planner and simulated position controller connected')
        assert observations[-1]['position_drive'] == 'load_compensation'
        owners = probe.get_publishers_info_by_topic('/joint_states')
        assert len(owners) == 1 and owners[0].node_name == 'cartesian', owners

        force = probe.create_client(SetParameters, '/impedance_sim/cartesian/set_parameters')
        for values in ([0., -7.28, -3.28], [0., 0., 0.]):
            start = len(observations)
            request = SetParameters.Request()
            request.parameters = [Parameter('force_N', value=values).to_parameter_msg()]
            future = force.call_async(request)
            probe.wait(future.done, 4, 'fixture input accepted')
            assert all(result.successful for result in future.result().results)
            probe.wait(lambda: len(observations) > start and observations[-1]['applied_wrench'][:3] == values,
                       4, 'fixture input in the simulated plant')
            first = observations[-1]['sim_time_s']
            probe.wait(lambda: observations[-1]['sim_time_s'] - first >= (2.8 if any(values) else 1.4),
                       25, 'loaded position converges and unloads')
            data = observations[-1]
            assert not data['mpc_drive_hold'], data
            if any(values):
                loaded_error = float(np.linalg.norm(data['target_minus_tcp_mm']))
                extra = float(np.linalg.norm(data['compensation_joint_nm']))
                assert loaded_error < 3. and extra > .25, data
            else:
                release_error = float(np.linalg.norm(data['target_minus_tcp_mm']))
                assert release_error < 3., data

        probe.calibrate('right', settle_timeout=26)
        target = probe.set_target('right', [-.34, .35, 0., .48, 0., 0., 0.])
        probe.menu('right')
        probe.wait(lambda: not probe.status['right']['executing']
                   and probe.pose_error('right', target)[0] < .005, 25, 'Menu trajectory completes')
        menu_error = probe.pose_error('right', target)
        initial_jaw = probe.joints['right_link_009_1_joint']
        probe.hands['right']['grip_pressed'] = True
        probe.wait(lambda: probe.status['right']['state'] == 'following', 4, 'Grip enables tracking')
        probe.reference('right')
        follow = probe.arm('right').copy()
        follow[0] += .035
        follow_target = probe.set_target('right', follow)
        probe.hands['right']['trigger'] = .6
        probe.wait(lambda: probe.pose_error('right', follow_target)[0] < .005
                   and abs(probe.joints['right_link_009_1_joint'] - initial_jaw) > .12,
                   9, 'Grip tracking with jaw movement')
        follow_error = probe.pose_error('right', follow_target)
        probe.hands['right']['grip_pressed'] = False
        probe.wait(lambda: probe.status['right']['state'] == 'detached', 4, 'Grip release detaches')

        probe.reference('right')
        move = probe.arm('right').copy()
        move[0] += .22
        probe.set_target('right', move)
        probe.menu('right')
        world = [{'name': 'fixture', 'shape': 'box', 'size': [3, 3, 3],
                  'pose': {'xyz': [0, 0, 0], 'xyzw': [0, 0, 0, 1]}}]
        probe.obstacles.publish(String(data=json.dumps(world)))
        probe.wait(lambda: probe.status['right']['collision'] and not probe.status['right']['executing'],
                   6, 'FCL blocks the executing route')
        probe.obstacles.publish(String(data='[]'))
        probe.pump(.25)
        assert not probe.status['right']['executing']
        print(json.dumps({'feedback_owner': 'cartesian', 'loaded_tcp_error_mm': loaded_error,
                          'applied_compensation_norm_nm': extra, 'release_tcp_error_mm': release_error,
                          'menu_pose_error': menu_error, 'grip_pose_error': follow_error,
                          'jaw_response': True, 'collision_cancel_no_resume': True}, indent=2))
    finally:
        if probe is not None:
            probe.connection.close()
            probe.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
