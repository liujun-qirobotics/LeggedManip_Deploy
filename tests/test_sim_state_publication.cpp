#include "ArmState.h"
#include <dds/dds.hpp>
#include <dds/dds.h>
#include <unitree/idl/go2/LowState_.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <sys/wait.h>
#include <unistd.h>

int main(int argc, char** argv) {
  if (argc != 3) return 1;
  pid_t child = fork();
  if (child < 0) return 2;
  if (child == 0) { execl(argv[1], argv[1], argv[2], "1000", static_cast<char*>(nullptr)); _exit(127); }
  bool leg_ok = false, arm_ok = false;
  try {
    dds::domain::DomainParticipant p(1);
    dds::topic::Topic<unitree_go::msg::dds_::LowState_> t(p, "rt/lowstate");
    dds::sub::Subscriber sub(p);
    dds::sub::DataReader<unitree_go::msg::dds_::LowState_> reader(sub, t);
    dds_entity_t cp = dds_create_participant(1, nullptr, nullptr);
    if (cp < 0) throw std::runtime_error("arm participant");
    auto ct = dds_create_topic(cp, &go2_piper_dds_ArmState_desc, "go2_piper/raw/arm_state", nullptr, nullptr);
    auto cr = ct < 0 ? ct : dds_create_reader(cp, ct, nullptr, nullptr);
    if (cr < 0) { dds_delete(cp); throw std::runtime_error("arm reader"); }
    auto end = std::chrono::steady_clock::now() + std::chrono::seconds(4);
    while (std::chrono::steady_clock::now() < end && !(leg_ok && arm_ok)) {
      for (const auto& s : reader.take()) {
        if (s.info().valid()) {
          const auto& state = s.data();
          leg_ok = state.tick() > 0 && std::isfinite(state.motor_state()[0].q()) && std::isfinite(state.imu_state().quaternion()[0]);
        }
      }
      go2_piper_dds_ArmState arm{}; void* samples[] = {&arm}; dds_sample_info_t info{};
      int n = dds_take(cr, samples, &info, 1, 1);
      if (n < 0) throw std::runtime_error("arm take");
      if (n && info.valid_data) {
        arm_ok = arm.protocol_version == 1 && arm.connected && arm.clock_type == 1 && arm.sequence_number > 0 && arm.sample_time_ns > 0;
        for (int i=0; i<6; ++i) arm_ok = arm_ok && arm.q_valid[i] && arm.dq_valid[i] && arm.tau_valid[i] && std::isfinite(arm.tau[i]) && std::isfinite(arm.q[i]) && std::isfinite(arm.dq[i]);
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    dds_delete(cp);
  } catch (const std::exception& e) { std::fprintf(stderr, "%s\n", e.what()); }
  int status = 0;
  if (waitpid(child, &status, 0) < 0 || !WIFEXITED(status) || WEXITSTATUS(status) != 0) return 3;
  if (!leg_ok || !arm_ok) { std::fprintf(stderr, "Missing leg or arm state: %d %d\n", leg_ok, arm_ok); return 4; }
  return 0;
}
