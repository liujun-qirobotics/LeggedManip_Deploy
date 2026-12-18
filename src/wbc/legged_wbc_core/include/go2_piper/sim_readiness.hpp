#pragma once
#include "go2_piper/types.hpp"
#include <chrono>
#include <cmath>
#include <optional>
namespace go2_piper {
// These thresholds are simulation experiment values, not physical safety limits.
struct SimReadinessSettings {
 float joint_tolerance{0.15f};
 float abduction_tolerance{0.15f};
 float calf_tolerance{0.15f};
 float minimum_up_z{0.90f};
 float max_angular_speed{0.5f};
 std::chrono::steady_clock::duration stable_for{std::chrono::milliseconds(500)};
};
class SimReadinessTracker {
 public:
  using Clock=std::chrono::steady_clock;
  explicit SimReadinessTracker(SimReadinessSettings settings={}):settings_(settings){}
  void Reset() noexcept {stable_since_.reset();}
  bool Update(const RobotState& state,const JointVector& target,int begin,int end,Clock::time_point now) noexcept {
   bool valid=state.leg_valid&&state.arm_valid&&state.imu_valid&&begin>=0&&end<=18&&begin<end;
   float norm=0,omega2=0; for(float x:state.quat_wxyz){valid=valid&&std::isfinite(x);norm+=x*x;}
   for(float x:state.gyro_body){valid=valid&&std::isfinite(x);omega2+=x*x;}
   float up_z=1-2*(state.quat_wxyz[1]*state.quat_wxyz[1]+state.quat_wxyz[2]*state.quat_wxyz[2]);
   valid=valid&&std::isfinite(norm)&&std::abs(norm-1)<0.01f&&std::isfinite(omega2)&&up_z>=settings_.minimum_up_z&&omega2<=settings_.max_angular_speed*settings_.max_angular_speed;
   if(begin>=0&&end<=18&&begin<end) for(int i=begin;i<end;++i) {float tolerance=settings_.joint_tolerance;if(i<12&&i%3==0)tolerance=settings_.abduction_tolerance;else if(i<12&&i%3==2)tolerance=settings_.calf_tolerance;valid=valid&&std::isfinite(state.q[i])&&std::isfinite(target[i])&&std::abs(state.q[i]-target[i])<tolerance;}
   if(!valid) {Reset(); return false;}
   if(!stable_since_ || now<*stable_since_) {stable_since_=now;return false;}
   return now-*stable_since_>=settings_.stable_for;
  }
 private:
  SimReadinessSettings settings_; std::optional<Clock::time_point> stable_since_;
};
}
