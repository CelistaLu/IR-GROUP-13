# C -> logger. One accepted record per unique required ID.
# header stamp is confirmation time, map_pose is estimated (not ground truth).
std_msgs/Header header
std_msgs/Header observation_header
string run_id
uint32 marker_id
geometry_msgs/Pose map_pose
string image_ref
