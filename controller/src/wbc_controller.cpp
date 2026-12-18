#include "go2_piper/wbc_controller.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace go2_piper {
namespace {
bool finite_state(const RobotState& s) {
 if (!s.leg_valid || !s.arm_valid || !s.imu_valid) return false;
 for (float x:s.q) if (!std::isfinite(x)) return false;
 for (float x:s.dq) if (!std::isfinite(x)) return false;
 float norm=0; for (float x:s.quat_wxyz) {if (!std::isfinite(x)) return false; norm+=x*x;}
 for (float x:s.gyro_body) if (!std::isfinite(x)) return false;
 return std::abs(norm-1)<0.01f;
}
bool finite_task(const UserCommand& t) {
 if (!t.velocity_valid || !t.ee_pose_valid) return false;
 for(float x:t.velocity) if(!std::isfinite(x)) return false;
 for(float x:t.ee_pose) if(!std::isfinite(x)) return false;
 float norm=0; for(int i=3;i<7;++i) norm+=t.ee_pose[i]*t.ee_pose[i];
 return std::abs(norm-1)<0.01f;
}
}
WbcController::WbcController(const PolicyConfig& p,WbcSettings s):policy_config_(p),settings_(s),builder_(p),policy_(p),readiness_(s.readiness),stand_readiness_([&]{auto r=s.readiness;r.abduction_tolerance=0.22f;return r;}()),wbc_readiness_([&]{auto r=s.readiness;r.calf_tolerance=0.18f;return r;}()) {
 if(!std::isfinite(s.stand_calf_kp)||s.stand_calf_kp<0||!std::isfinite(s.stand_arm_kp_min)||s.stand_arm_kp_min<0||!std::isfinite(p.dt)||p.dt<=0||!std::isfinite(s.transition_seconds)||s.transition_seconds<=0||!std::isfinite(s.timeout_seconds)||s.timeout_seconds<s.transition_seconds||!std::isfinite(s.brake_settle_seconds)||s.brake_settle_seconds<0||!std::isfinite(s.linear_accel)||s.linear_accel<=0||!std::isfinite(s.yaw_accel)||s.yaw_accel<=0) throw std::invalid_argument("invalid WBC timing or acceleration settings");
 last_.q_des=s.stand_pose; last_.kp=p.kp; last_.kd=p.kd;
 for(int i=0;i<12;++i){last_.kp[i]=(i%3==2)?s.stand_calf_kp:s.stand_leg_kp;last_.kd[i]=s.stand_leg_kd;}
 for(int i=12;i<18;++i)last_.kp[i]=std::max(last_.kp[i],s.stand_arm_kp_min);
 task_.velocity_valid=task_.ee_pose_valid=true;task_.ee_pose=s.initial_ee_pose;
}
void WbcController::Enter(WbcMode mode,Clock::time_point now) {
 mode_=mode; entry_=last_; entered_=now; readiness_.Reset();stand_readiness_.Reset();wbc_readiness_.Reset();
 if(mode==WbcMode::Wbc){builder_.Reset();previous_.fill(0);task_.velocity.fill(0);task_.ee_pose=settings_.initial_ee_pose;}
}
WbcOutput WbcController::Step(const RobotState& state,const UserCommand& input,WbcRequest request,Clock::time_point now) {
 WbcOutput out; bool started_braking=false;
 if(!finite_state(state) || (initialized_ && now<last_time_)){mode_=WbcMode::Fault;out.mode=mode_;return out;}
 if(!initialized_){initialized_=true;entered_=now;last_time_=now;}
 double delta=std::chrono::duration<double>(now-last_time_).count();last_time_=now;
 if(mode_==WbcMode::Fault){out.mode=mode_;return out;}
 bool standing=mode_==WbcMode::Hold && stand_readiness_.Update(state,settings_.stand_pose,0,18,now);
 if(request==WbcRequest::Wbc && standing){Enter(WbcMode::ToWbc,now);out.request_accepted=true;}
 else if((request==WbcRequest::Hold||request==WbcRequest::Lie) && (mode_==WbcMode::Wbc||mode_==WbcMode::Braking||mode_==WbcMode::ToWbc||mode_==WbcMode::ToHold||mode_==WbcMode::Hold)) {
  pending_lie_=request==WbcRequest::Lie;out.request_accepted=true;
  if(mode_==WbcMode::Wbc){braking_duration_=settings_.brake_settle_seconds;for(int i=0;i<3;++i)braking_duration_=std::max(braking_duration_,double(std::abs(task_.velocity[i]))/(i==2?settings_.yaw_accel:settings_.linear_accel)+settings_.brake_settle_seconds);mode_=WbcMode::Braking;braking_started_=now;started_braking=true;}
  else if(mode_==WbcMode::ToWbc)Enter(WbcMode::ToHold,now);
  else if(mode_==WbcMode::Hold && pending_lie_ && standing){pending_lie_=false;Enter(WbcMode::ToLie,now);}
  else if(mode_==WbcMode::Hold && pending_lie_)out.request_accepted=false;
 } else if(request==WbcRequest::Stand && mode_==WbcMode::Lie){pending_lie_=false;Enter(WbcMode::ToHold,now);out.request_accepted=true;}
 if(mode_==WbcMode::Wbc){
  bool valid=finite_task(input);
  for(int i=0;i<3;++i){float desired=valid?input.velocity[i]:0;float step=(i==2?settings_.yaw_accel:settings_.linear_accel)*static_cast<float>(delta);task_.velocity[i]+=std::clamp(desired-task_.velocity[i],-step,step);}if(valid)task_.ee_pose=input.ee_pose;
 } else if(mode_==WbcMode::Braking){
  for(int i=0;i<3;++i){float step=(i==2?settings_.yaw_accel:settings_.linear_accel)*static_cast<float>(delta);task_.velocity[i]+=std::clamp(-task_.velocity[i],-step,step);}
  if(std::chrono::duration<double>(now-braking_started_).count()>=braking_duration_)Enter(WbcMode::ToHold,now);
 }
 double elapsed=std::chrono::duration<double>(now-entered_).count();
 RobotCommand cmd=last_; JointVector stand_kp=policy_config_.kp,stand_kd=policy_config_.kd;
 for(int i=0;i<12;++i){stand_kp[i]=(i%3==2)?settings_.stand_calf_kp:settings_.stand_leg_kp;stand_kd[i]=settings_.stand_leg_kd;}
 for(int i=12;i<18;++i)stand_kp[i]=std::max(stand_kp[i],settings_.stand_arm_kp_min);
 if(mode_==WbcMode::Hold||mode_==WbcMode::Lie){cmd.q_des=mode_==WbcMode::Hold?settings_.stand_pose:settings_.lie_pose;cmd.kp=stand_kp;cmd.kd=stand_kd;}
 else if(mode_==WbcMode::ToWbc||mode_==WbcMode::ToHold||mode_==WbcMode::ToLie){
  auto goal=mode_==WbcMode::ToWbc?policy_config_.defaults:mode_==WbcMode::ToLie?settings_.lie_pose:settings_.stand_pose;
  cmd.q_des=SmoothPosture(entry_.q_des,goal,elapsed,settings_.transition_seconds);
  cmd.kp=SmoothPosture(entry_.kp,stand_kp,elapsed,settings_.transition_seconds);cmd.kd=SmoothPosture(entry_.kd,stand_kd,elapsed,settings_.transition_seconds);
  if(elapsed>settings_.timeout_seconds){mode_=WbcMode::Fault;out.mode=mode_;return out;}
  auto& tracker=mode_==WbcMode::ToWbc?wbc_readiness_:mode_==WbcMode::ToHold?stand_readiness_:readiness_;
  if(elapsed>=settings_.transition_seconds && tracker.Update(state,goal,0,18,now)){
   auto next=mode_==WbcMode::ToWbc?WbcMode::Wbc:mode_==WbcMode::ToLie?WbcMode::Lie:pending_lie_?WbcMode::ToLie:WbcMode::Hold;
   pending_lie_=false;last_=cmd;Enter(next,now);
  }
 } else if((mode_==WbcMode::Wbc||mode_==WbcMode::Braking) && !started_braking){
  auto result=ProcessAction(policy_config_,policy_.Infer(builder_.Build(state,task_,previous_)));previous_=result.clipped;
  cmd.q_des=SmoothPosture(entry_.q_des,result.target,elapsed,settings_.transition_seconds);
  cmd.kp=SmoothPosture(entry_.kp,policy_config_.kp,elapsed,settings_.transition_seconds);cmd.kd=SmoothPosture(entry_.kd,policy_config_.kd,elapsed,settings_.transition_seconds);
 }
 last_=cmd;out.mode=mode_;out.command=cmd;out.task=task_;out.command_valid=true;return out;
}
}
