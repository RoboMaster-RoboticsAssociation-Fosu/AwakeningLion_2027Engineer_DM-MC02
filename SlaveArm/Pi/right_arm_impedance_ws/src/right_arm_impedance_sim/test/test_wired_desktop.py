"""Exercise the installed wired desktop node and its real collision model."""

from pathlib import Path
import runpy
import sys
import unittest

from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import Point, Vector3
import numpy as np
import rclpy
from right_arm_impedance_sim.msg import MouseRay


class WiredDesktop(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        package = 'right_arm_impedance_sim'
        scripts = Path(get_package_prefix(package)) / 'lib' / package
        sys.path.insert(0, str(scripts))
        cls.node_type = runpy.run_path(str(scripts / 'cartesian'))['CartesianNode']
        rclpy.init(args=['--ros-args', '-p', 'combined:=true', '-p', 'wired_preview:=true'])
        cls.addClassCleanup(rclpy.shutdown)

    def setUp(self):
        self.node = self.node_type()
        self.addCleanup(self.node.destroy_node)
        self.plant = self.node.plant

    def seed(self, angles, velocity, reference):
        plant = self.plant
        plant.q = angles.copy()
        plant.dq = velocity.copy()
        plant.position, plant.rotation, plant.jac = plant.arm.fk(plant.q, plant.frames, plant.fingers)
        plant.previous_linear_jac = plant.jac[:3].copy()
        plant.set_reference(reference, np.zeros(7))
        plant.local_controller.reset(plant)

    def test_contact_blocks_inward_substep_and_accepts_retreat(self):
        plant = self.plant
        scene = plant.self_contacts
        self.assertIsNotNone(scene)
        # The reported forearm/gripper collision, with the two fingers fully open.
        blocked = np.array([1.827485, 0.349829, 0.239172, 1.007879, -1.461464, -2.241406, 1.385038])
        retreat = blocked.copy()
        retreat[5] += .025
        self.assertEqual(scene.clear_fraction(np.r_[blocked, plant.fingers], np.r_[blocked, plant.fingers]), 0.)
        self.assertEqual(scene.clear_fraction(np.r_[retreat, plant.fingers], np.r_[retreat, plant.fingers]), 1.)

        # Find the first clear point on that axis, then aim one 1 ms step across it.
        for _ in range(24):
            mid = (blocked + retreat) / 2
            state = np.r_[mid, plant.fingers]
            if scene.clear_fraction(state, state) == 1.:
                retreat = mid
            else:
                blocked = mid
        start = retreat.copy()
        start[5] += .00025
        reference = start.copy()
        reference[5] += .025
        dq = np.zeros(7)
        dq[5] = -.8
        self.seed(start, dq, reference)
        plant.step()
        np.testing.assert_array_equal(plant.q, start)
        np.testing.assert_array_equal(plant.dq, np.zeros(7))

        for _ in range(500):
            plant.step()
        self.assertGreater(plant.q[5] - start[5], .005)
        end = np.r_[plant.q, plant.fingers]
        self.assertEqual(scene.clear_fraction(end, end), 1.)
        self.assertIsNone(plant.local_controller.hold)

    def test_stationary_reference_settles_recorded_oscillation(self):
        # A desktop sample taken under zero user force and zero reference speed.
        reference = np.array([.443193, .257831, -.660752, .852287, -.217175, -.448881, -.453230])
        offset = np.array([.005784, .023869, -.095487, .012588, .060392, .013928, -.157477])
        velocity = np.array([-.018746, .025732, .129457, -.178244, -1.030112, .003838, -1.485404])
        self.seed(reference + offset, velocity, reference)
        self.assert_settled_tail(7000)

    def test_stationary_reference_recovers_after_large_wrist_deviation(self):
        # A second stationary reference captured after aggressive desktop motion.
        reference = np.array([-.296991, 1.117752, .113531, 1.159058, .054531, -1.157550, .048062])
        angles = np.array([-.209551, 1.113100, .080423, 1.138275, 2.891437, .862748, -2.688604])
        velocity = np.array([.007823, -.008737, .666498, -.376735, .826600, .017213, -1.063541])
        self.seed(angles, velocity, reference)
        self.assert_settled_tail(10500)

    def test_oblique_wrist_push_returns_to_the_reference(self):
        plant = self.plant
        plant.set_reference(plant.q, np.zeros(7))
        # Camera ray on the wrist at the default pose, with the drag along -Y/-Z.
        eye = np.array([.0262411794, -.6268650131, 1.2751019790])
        view = Vector3(y=.3828885311, z=-.9237945512)
        direction = np.array([-.1599817631, -.9118960498, -.3779569154])
        origin = Point(x=eye[0], y=eye[1], z=eye[2])
        self.node.mouse_event(MouseRay(phase=MouseRay.DOWN, origin=origin, direction=view))
        self.assertEqual(plant.mouse.link, 'right_link_008')
        hit = plant.mouse.start.copy()
        peak_force = 0.
        for step in range(1850):
            drag = np.clip((step - 400) / 240, 0., 1.) * (12. / 80.)
            ray = hit + drag * direction - eye
            ray /= np.linalg.norm(ray)
            self.node.mouse_event(MouseRay(phase=MouseRay.DRAG, origin=origin,
                                           direction=Vector3(x=ray[0], y=ray[1], z=ray[2])))
            plant.step()
            peak_force = max(peak_force, np.linalg.norm(plant.mouse.force))
        self.assertGreater(peak_force, 10.)
        self.node.mouse_event(MouseRay(phase=MouseRay.UP))
        self.assertFalse(plant.mouse.link)
        self.assert_settled_tail(3000)

    def test_all_joints_use_two_radians_per_second(self):
        plant = self.plant
        drive = plant.local_controller
        np.testing.assert_array_equal(drive.speed_limits, np.full(7, 2.0))
        effort = np.ones(7)
        extra = np.zeros(7)
        plant.dq.fill(2.0)
        braking, _ = drive.guard_effort(plant, effort, extra)
        self.assertTrue(np.all(braking < 0.))
        np.testing.assert_array_equal(drive.over_speed_s, np.zeros(7))

        # A brief excursion clears when the drive returns to the speed envelope.
        plant.dq[5] = -2.05
        for _ in range(20):
            drive.guard_effort(plant, effort, extra)
        self.assertIsNone(drive.hold)
        plant.dq[5] = -2.0
        drive.guard_effort(plant, effort, extra)
        self.assertEqual(drive.over_speed_s[5], 0.)

        # The first over-limit sample starts the window. Hold follows 100 ms later.
        plant.dq[5] = -2.05
        for _ in range(100):
            drive.guard_effort(plant, effort, extra)
        self.assertIsNone(drive.hold)
        drive.guard_effort(plant, effort, extra)
        np.testing.assert_array_equal(drive.hold, plant.q)

    def assert_settled_tail(self, steps):
        plant = self.plant
        peak_speed = 0.
        peak_error = 0.
        for step in range(steps):
            plant.step()
            if step >= steps - 2000:
                peak_speed = max(peak_speed, np.max(np.abs(plant.dq)))
                peak_error = max(peak_error, np.linalg.norm(plant.position - plant.target_p))
        self.assertLess(peak_speed, .04)
        self.assertLess(peak_error, .001)
        self.assertIsNone(plant.local_controller.hold)


if __name__ == '__main__':
    unittest.main()
