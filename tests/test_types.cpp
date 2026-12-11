#include "go2_piper/types.hpp"
int main() {
  go2_piper::RobotState state;
  go2_piper::UserCommand command;
  return state.leg_valid || state.arm_valid || state.imu_valid || command.velocity_valid || command.ee_pose_valid || state.q.size() != 18;
}
