"""Expose the bounded identification matrix through the existing ROS/H7 motion owner."""
from collections import OrderedDict
import rclpy
from h7_control import H7Control
from profiles import profile

class MatrixControl(H7Control):
    def __init__(self):
        self.sent_references = OrderedDict()
        super().__init__()

    def handle_operator(self, message, now):
        """The only actuating UI request is a predefined ROS matrix leg."""
        if message.get('action') in ('ros_move', 'stop', 'heartbeat'):
            super().handle_operator(message, now)

    def move(self, request_id, message, now):
        """Apply both timing scales to the ROS goal before the measured-start handoff."""
        try:
            target, v, a = profile(message.get('stage'), message.get('leg'))
        except ValueError as error:
            self.ros_motion = dict(id=request_id, phase='failed', message=str(error))
            return
        super().move(request_id, {'joint_rad': target}, now)
        if self.task and self.task['id'] == request_id:
            self.task['goal'].velocity_scale = v
            self.task['goal'].acceleration_scale = a

    def reference(self, msg):
        """Accept motion references only while this adapter owns an active matrix goal."""
        if not msg.positions or (self.task and not self.task['cancelled']):
            super().reference(msg)

    def send(self, action, *, manual_id=None, **fields):
        """Match Pi sequence acknowledgements to the exact timed ROS setpoint."""
        if 'feedback_stream' in fields:
            self.sent_references.clear()
            fields['feedback_stream'] = 'full'
        seq = super().send(action, manual_id=manual_id, **fields)
        if action == 'timed_reference' and self.task and self.feedback:
            self.sent_references[seq] = dict(goal=self.task['id'], session=self.feedback['session'], **fields)
            if len(self.sent_references) > 256:
                self.sent_references.popitem(last=False)
        return seq

    def on_feedback(self, packet, now):
        feedback = packet.get('feedback')
        if packet.get('kind') == 'sample' and isinstance(feedback, dict):
            ref = self.sent_references.get(feedback.get('request_id'))
            if ref and feedback.get('session') == ref['session']:
                packet = dict(packet, feedback=dict(feedback, matrix_reference=ref))
        super().on_feedback(packet, now)

def main():
    rclpy.init()
    node = MatrixControl()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()

