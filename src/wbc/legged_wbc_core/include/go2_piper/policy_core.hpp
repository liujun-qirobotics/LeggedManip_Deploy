#pragma once
#include "go2_piper/types.hpp"
#include <array>
#include <memory>
#include <string>
#include <vector>
namespace go2_piper {
using Observation = std::array<float,210>;
struct PolicyConfig {
 std::string model;
 float dt{}, obs_clip{}, action_clip{}, ang_scale{}, vel_scale{};
 JointVector defaults{}, scale{}, kp{}, kd{};
 static PolicyConfig Load(const std::string& path);
};
class ObservationBuilder {
 public:
  explicit ObservationBuilder(const PolicyConfig& config): config_(config) { Reset(); }
  void Reset();
  Observation Build(const RobotState& state, const UserCommand& command, const JointVector& previous_action);
 private:
  PolicyConfig config_;
  std::array<float,9> omega_{}, gravity_{}, velocity_{};
  std::array<float,54> q_{}, dq_{}, action_{};
  std::array<float,21> pose_{};
};
class PolicyRunner {
 public:
  explicit PolicyRunner(const PolicyConfig& config);
  ~PolicyRunner();
  JointVector Infer(const Observation& input);
 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
struct ActionResult { JointVector clipped{}, target{}; };
ActionResult ProcessAction(const PolicyConfig& config, const JointVector& raw);
}
