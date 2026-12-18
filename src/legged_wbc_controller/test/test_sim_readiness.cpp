#include "go2_piper/sim_readiness.hpp"
#include <chrono>
using namespace std::chrono_literals;
int main(){
 go2_piper::SimReadinessTracker tracker; go2_piper::RobotState s; go2_piper::JointVector target{};
 s.leg_valid=s.arm_valid=s.imu_valid=true; auto t=go2_piper::SimReadinessTracker::Clock::time_point{}+1s;
 if(tracker.Update(s,target,0,12,t))return 1;
 if(tracker.Update(s,target,0,12,t+499ms))return 2;
 if(!tracker.Update(s,target,0,12,t+500ms))return 3;
 s.quat_wxyz={0.70710678f,0.70710678f,0,0}; if(tracker.Update(s,target,0,12,t+600ms))return 4;
 s.quat_wxyz={1,0,0,0}; if(tracker.Update(s,target,0,12,t+700ms))return 5;
 s.gyro_body[0]=0.6f; if(tracker.Update(s,target,0,12,t+1300ms))return 6;
 s.gyro_body[0]=0; s.q[7]=0.16f; if(tracker.Update(s,target,0,12,t+1400ms))return 7;
 s.q[7]=0; if(tracker.Update(s,target,0,12,t+1500ms))return 8;
 if(!tracker.Update(s,target,0,12,t+2000ms))return 9;
 go2_piper::SimReadinessSettings settings;settings.abduction_tolerance=.22f;settings.calf_tolerance=.18f;go2_piper::SimReadinessTracker adjusted(settings);
 s.q[6]=.20f;s.q[8]=.17f;if(adjusted.Update(s,target,0,12,t+2100ms))return 10;if(!adjusted.Update(s,target,0,12,t+2600ms))return 11;
 s.q[7]=.16f;if(adjusted.Update(s,target,0,12,t+2700ms))return 12;
 s.q[7]=0;s.q[8]=.19f;if(adjusted.Update(s,target,0,12,t+2800ms))return 13;
}
