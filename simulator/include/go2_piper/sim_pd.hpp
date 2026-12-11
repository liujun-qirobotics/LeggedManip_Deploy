#pragma once
#include "go2_piper/mujoco_state_source.hpp"
#include "go2_piper/types.hpp"
#include <array>
#include <cmath>
#include <stdexcept>
namespace go2_piper {
inline std::array<int,18> ResolveSimActuators(const mjModel* model) {
 std::array<int,18> ids{};
 for(std::size_t i=0;i<18;++i) {
  int joint=mj_name2id(model,mjOBJ_JOINT,kCanonicalJointNames[i]); int found=-1;
  for(int a=0;a<model->nu;++a) if(model->actuator_trntype[a]==mjTRN_JOINT && model->actuator_trnid[2*a]==joint) {
   if(found!=-1) throw std::runtime_error("duplicate actuator for joint"); found=a;
  }
  if(joint<0||found<0||model->actuator_gear[6*found]!=1.0) throw std::runtime_error("missing actuator or unsupported gear");
  ids[i]=found;
 }
 return ids;
}
inline bool ValidSimCommand(float q,float dq,float kp,float kd,float tau) {
 return std::isfinite(q)&&std::isfinite(dq)&&std::isfinite(kp)&&std::isfinite(kd)&&std::isfinite(tau)&&kp>=0&&kd>=0;
}
inline void ApplySimPd(mjData* data,const SimJointAddresses& a,const std::array<int,18>& motors,const RobotCommand& cmd,const std::array<bool,18>& enabled) {
 for(int i=0;i<18;++i) {
  float tau=0;
  if(enabled[i]) {
   if(!ValidSimCommand(cmd.q_des[i],cmd.dq_des[i],cmd.kp[i],cmd.kd[i],cmd.tau_ff[i])) throw std::runtime_error("invalid simulation command");
   tau=cmd.kp[i]*(cmd.q_des[i]-data->qpos[a.qpos[i]])+cmd.kd[i]*(cmd.dq_des[i]-data->qvel[a.qvel[i]])+cmd.tau_ff[i];
   if(!std::isfinite(tau)) throw std::runtime_error("invalid simulation torque");
  }
  data->ctrl[motors[i]]=tau;
 }
}
}
