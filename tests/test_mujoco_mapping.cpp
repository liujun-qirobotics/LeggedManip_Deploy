#include "go2_piper/mujoco_state_source.hpp"
#include <array>
#include <memory>
int main(int argc, char** argv) {
  if (argc != 2) return 1;
  char error[1024]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
  if (!m) return 2;
  auto a = go2_piper::ResolveSimAddresses(m.get());
  // The fixture traverses FL, FR, RL, RR, then arm; canonical is FR, FL, RR, RL, arm.
  const std::array<int,18> expected_qpos{10,11,12,7,8,9,16,17,18,13,14,15,19,20,21,22,23,24};
  const std::array<int,18> expected_qvel{9,10,11,6,7,8,15,16,17,12,13,14,18,19,20,21,22,23};
  if (a.qpos != expected_qpos || a.qvel != expected_qvel || a.imu_quat == a.imu_gyro) return 3;
  return 0;
}
