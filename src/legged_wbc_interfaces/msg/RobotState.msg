# Joint vectors must use the canonical FR, FL, RR, RL, joint1..6 order.
# Header stamp is informational; watchdog uses local steady reception time.
std_msgs/Header header
string[18] joint_names
float32[18] position
float32[18] velocity
float32[18] effort
# Quaternion is w,x,y,z; angular velocity is in the body frame, rad/s.
float32[4] base_quat_wxyz
float32[3] base_angular_velocity
bool leg_valid
bool arm_valid
bool imu_valid
