std_msgs/Header header
RunContext context
uint64 sequence
uint64 steady_ns
bool valid
string[] guards
nav_msgs/Odometry odometry
sensor_msgs/Imu imu
sensor_msgs/JointState joints
# Proper optical-to-odom row-major transform. Not a person/world truth pose.
float64[16] odom_from_optical
# Legacy core RUF position/angles, deliberately separate from proper ROS TF.
geometry_msgs/Point core_camera_position
float64 core_camera_yaw
float64 core_camera_pitch
