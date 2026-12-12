# Camera ray in right_base_link. A press begins one drag. Updates keep it alive.
uint8 DOWN=1
uint8 DRAG=2
uint8 UP=3
uint8 phase
geometry_msgs/Point origin
geometry_msgs/Vector3 direction
# Upward displacement in world units at unit camera depth, for a view-parallel axis.
float64 screen_up
