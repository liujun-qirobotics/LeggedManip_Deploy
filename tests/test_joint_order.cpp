#include "go2_piper/joint_order.hpp"
#include <array>
#include <cmath>
int main() {
  std::array<float,18> q{}, defaults{}, scales{}, action{};
  for (int i=0; i<18; ++i) { q[i] = i*0.25f; defaults[i]=i*0.125f; scales[i] = (i+1)*0.0625f; action[i]=i*0.5f; }
  const auto canonical_q = go2_piper::LegacyRawToCanonical(q);
  const auto canonical_defaults = go2_piper::LegacyRawToCanonical(defaults);
  const auto canonical_scales = go2_piper::LegacyRawToCanonical(scales);
  if (canonical_q[0] != q[3] || canonical_q[3] != q[0] || canonical_q[6] != q[9] || canonical_q[9] != q[6] || canonical_q[12] != q[12]) return 1;
  if (go2_piper::CanonicalToLegacyRaw(canonical_q) != q) return 2;
  // Original Python: obs=(q_raw-default_raw)[p]; target_raw=action[p]*scale_raw+default_raw.
  auto p = go2_piper::kCanonicalFromLegacyRaw;
  std::array<float,18> original_target{};
  for (int raw=0; raw<18; ++raw) original_target[raw] = action[p[raw]]*scales[raw]+defaults[raw];
  auto expected_target = go2_piper::LegacyRawToCanonical(original_target);
  for (int i=0; i<18; ++i) {
    if (canonical_q[i]-canonical_defaults[i] != q[p[i]]-defaults[p[i]]) return 3;
    if (canonical_defaults[i]+canonical_scales[i]*action[i] != expected_target[i]) return 4;
  }
}
