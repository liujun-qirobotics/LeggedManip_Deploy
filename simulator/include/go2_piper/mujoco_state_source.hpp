#pragma once
#include <mujoco/mujoco.h>
#include "go2_piper/joint_order.hpp"
#include <array>
#include <stdexcept>
#include <string>
namespace go2_piper {
struct SimJointAddresses { std::array<int,18> qpos{}, qvel{}; int imu_quat{}, imu_gyro{}; };
inline SimJointAddresses ResolveSimAddresses(const mjModel* m) {
  if (!m) throw std::runtime_error("Null MuJoCo model");
  SimJointAddresses result;
  for (std::size_t i = 0; i < kCanonicalJointNames.size(); ++i) {
    const int joint = mj_name2id(m, mjOBJ_JOINT, kCanonicalJointNames[i]);
    if (joint < 0 || m->jnt_type[joint] != mjJNT_HINGE) throw std::runtime_error(std::string("Missing hinge joint: ") + kCanonicalJointNames[i]);
    result.qpos[i] = m->jnt_qposadr[joint]; result.qvel[i] = m->jnt_dofadr[joint];
  }
  auto sensor_address = [m](const char* name, int type, int dim) {
    int id = mj_name2id(m, mjOBJ_SENSOR, name);
    if (id < 0 || m->sensor_type[id] != type || m->sensor_dim[id] != dim) throw std::runtime_error(std::string("Missing or invalid sensor: ") + name);
    return m->sensor_adr[id];
  };
  result.imu_quat = sensor_address("imu_quat", mjSENS_FRAMEQUAT, 4);
  result.imu_gyro = sensor_address("imu_gyro", mjSENS_GYRO, 3);
  return result;
}
}
