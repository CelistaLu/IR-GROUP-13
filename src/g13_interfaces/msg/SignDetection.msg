# A -> B. header.stamp is acquisition time, not processing time.
std_msgs/Header header
uint32 marker_id
# Pixels in detector corner order; z is unused and zero.
geometry_msgs/Point32[4] corners_px
geometry_msgs/Pose camera_pose
float64 reprojection_error_px
bool valid
string image_ref
