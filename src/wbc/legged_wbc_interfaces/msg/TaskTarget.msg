std_msgs/Header header
# Base body-frame x/y velocity (m/s), yaw rate (rad/s).
float32[3] base_velocity
# Legacy policy contract: x/y relative to link0, z in world coordinates, meters.
# Quaternion w,x,y,z.
float32[7] ee_pose
