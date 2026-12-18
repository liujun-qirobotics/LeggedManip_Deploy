#pragma once
#include "go2_piper/policy_core.hpp"
#include "go2_piper/sim_postures.hpp"
#include "go2_piper/sim_readiness.hpp"
#include <chrono>

namespace go2_piper {
// Transport-neutral simulation control. Feedback freshness is the adapter's responsibility.
enum class WbcMode { Hold, ToWbc, Wbc, Braking, ToHold, ToLie, Lie, Fault };
enum class WbcRequest { None, Wbc, Hold, Lie, Stand };
struct WbcSettings {
 JointVector stand_pose{kExampleStand}, lie_pose{kExampleLie};
 double transition_seconds{2.0}, timeout_seconds{10.0}, brake_settle_seconds{0.5};
 float stand_leg_kp{60}, stand_calf_kp{75}, stand_leg_kd{5}, stand_arm_kp_min{30}, linear_accel{0.4f}, yaw_accel{0.4f};
 std::array<float,7> initial_ee_pose{0.450f,0,0.578f,1,0,0,0};
 SimReadinessSettings readiness{};
};
struct WbcOutput {
 WbcMode mode{WbcMode::Hold};
 RobotCommand command{};
 UserCommand task{};
 bool command_valid{false}, request_accepted{false};
};
class WbcController {
 public:
 using Clock = std::chrono::steady_clock;
 WbcController(const PolicyConfig& policy, WbcSettings settings = {});
 WbcOutput Step(const RobotState& state, const UserCommand& task, WbcRequest request, Clock::time_point now);
 private:
 void Enter(WbcMode mode, Clock::time_point now);
 PolicyConfig policy_config_; WbcSettings settings_; ObservationBuilder builder_; PolicyRunner policy_;
 SimReadinessTracker readiness_, stand_readiness_, wbc_readiness_;
 WbcMode mode_{WbcMode::Hold}; RobotCommand last_{}, entry_{}; UserCommand task_{};
 JointVector previous_{}; Clock::time_point entered_{}, last_time_{}, braking_started_{};
 bool initialized_{false}, pending_lie_{false}; double braking_duration_{};
};
}
