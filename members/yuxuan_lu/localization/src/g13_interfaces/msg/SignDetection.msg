# Acquisition stamp, optical frame; pose is SIGN CENTRE relative to camera.
# target_id is semantic instance ID (e.g. sign_valve), NOT a ground-truth pose.
std_msgs/Header header
string target_id
string class_label
geometry_msgs/Pose camera_pose
float64 reprojection_error_px
bool valid
string image_ref
