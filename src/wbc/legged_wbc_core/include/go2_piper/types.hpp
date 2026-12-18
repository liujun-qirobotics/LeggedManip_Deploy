#pragma once
#include <array>
#include <cstddef>
#include <cstdint>

namespace go2_piper {
// Canonical order must be supplied by a validated joint map before control.
inline constexpr std::size_t kLegDof = 12, kArmDof = 6, kDof = kLegDof + kArmDof;
using JointVector = std::array<float, kDof>;
struct RobotState {
  JointVector q{}, dq{}, tau{};
  std::array<float, 4> quat_wxyz{1, 0, 0, 0};
  std::array<float, 3> gyro_body{};
  std::uint64_t leg_rx_time_ns{}, arm_rx_time_ns{};
  bool leg_valid{false}, arm_valid{false}, imu_valid{false};
};
struct RobotCommand { JointVector q_des{}, dq_des{}, kp{}, kd{}, tau_ff{}; };
struct UserCommand {
  std::array<float, 3> velocity{};
  std::array<float, 7> ee_pose{};
  bool velocity_valid{false}, ee_pose_valid{false};
};
}
