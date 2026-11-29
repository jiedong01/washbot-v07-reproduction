# All geometry is derived from one original scan stamp and synchronized odometry.
std_msgs/Header header
uint64 generation
float64 lateral
bool lateral_valid
float64 surface_heading
bool heading_valid
bool edge_candidate
bool edge_confirmed
geometry_msgs/Point endpoint
bool endpoint_valid
float64 segment_span
bool new_face_valid
bool collision
bool synchronized
bool scan_valid
geometry_msgs/Pose2D scan_pose
