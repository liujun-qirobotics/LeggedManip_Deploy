#pragma once
#include <chrono>
#include <cstdint>

namespace go2_piper {
// The owner explicitly selects a new session after disconnection/reauthorization.
// Not thread-safe: serialize access with the same lock as the associated snapshot.
class SampleGuard {
 public:
  using Clock = std::chrono::steady_clock;
  void Reset(std::uint64_t session) noexcept {
    session_ = session; initialized_ = false; configured_ = true;
  }
  bool Accept(std::uint64_t session, std::uint64_t sequence, Clock::time_point now) noexcept {
    if (!configured_ || session != session_ ||
        (initialized_ && (sequence <= sequence_ || now < received_at_))) return false;
    sequence_ = sequence; received_at_ = now; initialized_ = true;
    return true;
  }
  bool IsFresh(Clock::time_point now, Clock::duration max_age) const noexcept {
    return initialized_ && max_age > Clock::duration::zero() && now >= received_at_ && now - received_at_ < max_age;
  }
 private:
  std::uint64_t session_{}, sequence_{};
  Clock::time_point received_at_{};
  bool configured_{false}, initialized_{false};
};
}
