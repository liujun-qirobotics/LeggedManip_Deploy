#pragma once
#include <array>
#include <cstddef>
#include <stdexcept>
namespace go2_piper {
// Canonical: FR, FL, RR, RL (hip/thigh/calf), followed by PiPER joint1..6.
// This matches the selected training action config and Go2 motor indexing.
inline constexpr std::array<const char*,18> kCanonicalJointNames{
  "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
  "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
  "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint",
  "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
  "joint1", "joint2", "joint3", "joint4", "joint5", "joint6"};
// Legacy Python applies this permutation to its raw MJCF qpos/qvel slices.
// Each entry maps a canonical index to the corresponding raw array index.
inline constexpr std::array<std::size_t,18> kCanonicalFromLegacyRaw{
  3,4,5,0,1,2,9,10,11,6,7,8,12,13,14,15,16,17};
template <typename T>
std::array<T,18> LegacyRawToCanonical(const std::array<T,18>& raw) {
  std::array<T,18> result{};
  for (std::size_t i=0; i<result.size(); ++i) result[i] = raw[kCanonicalFromLegacyRaw[i]];
  return result;
}
template <typename T>
std::array<T,18> CanonicalToLegacyRaw(const std::array<T,18>& canonical) {
  std::array<T,18> result{};
  for (std::size_t i=0; i<result.size(); ++i) result[kCanonicalFromLegacyRaw[i]] = canonical[i];
  return result;
}
}
