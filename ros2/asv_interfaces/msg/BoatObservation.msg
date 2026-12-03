uint64 sequence
string task
float64 elapsed
sensor_msgs/NavSatFix fix
float64 yaw
float64 yaw_rate
# Each point contains latitude in degrees, longitude in degrees and yaw in radians.
geometry_msgs/Point[] goals
sensor_msgs/Image camera
geometry_msgs/Point32[] lidar
# NaN when the mission has no sounding.
float64 sounder_depth_m
bool cargo
sensor_msgs/NavSatFix traffic
