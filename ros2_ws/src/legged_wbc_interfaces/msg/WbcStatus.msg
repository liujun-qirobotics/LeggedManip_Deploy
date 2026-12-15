uint8 HOLD=0
uint8 TO_WBC=1
uint8 WBC=2
uint8 BRAKING=3
uint8 TO_HOLD=4
uint8 TO_LIE=5
uint8 LIE=6
uint8 FAULT=7
uint8 WAITING_FEEDBACK=255
std_msgs/Header header
uint8 mode
bool feedback_fresh
bool command_valid
# Last request processed by the controller. Zero means no request processed yet.
uint64 last_request_id
bool last_request_accepted
float32[3] applied_base_velocity
float32[7] applied_ee_pose
