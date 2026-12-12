# Latest operator target for the independent tool-follow loop; disabled clears in-flight work.
geometry_msgs/PoseStamped target
bool position_only
bool enabled
# Zero keeps configured precision; positive values may tighten but never relax acceptance.
float64 position_tolerance_m
float64 orientation_tolerance_rad
