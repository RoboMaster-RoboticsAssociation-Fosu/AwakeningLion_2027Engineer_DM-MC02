# Complete named direct target. Only the selected source may drive the controller.
# A joint target takes manual ownership; tool/grasp/plan must first select their source.
string source
# Grasp/plan only: terminal tool tip allowed to touch energy_unit at this target, never other objects.
string contact_link
sensor_msgs/JointState joints
