#include "go2_piper/wbc_controller.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace go2_piper;
void check(bool v,const char* message){if(!v)throw std::runtime_error(message);}
int main(int argc,char** argv){
 if(argc!=2)return 2;
 auto p=PolicyConfig::Load(argv[1]); WbcSettings cfg;WbcController c(p,cfg);
 RobotState state;state.leg_valid=state.arm_valid=state.imu_valid=true;state.q=cfg.stand_pose;
 UserCommand task;task.velocity_valid=task.ee_pose_valid=true;task.ee_pose=cfg.initial_ee_pose;task.velocity[0]=1;
 auto t=WbcController::Clock::now();auto step=[&](double secs,WbcRequest r=WbcRequest::None){return c.Step(state,task,r,t+std::chrono::duration_cast<WbcController::Clock::duration>(std::chrono::duration<double>(secs)));};
 auto o=step(0);check(o.command_valid&&o.mode==WbcMode::Hold,"initial hold");
 check(!step(0.1,WbcRequest::Wbc).request_accepted,"readiness gate");
 o=step(0.7,WbcRequest::Wbc);check(o.request_accepted&&o.mode==WbcMode::ToWbc,"request WBC");
 o=step(1.7);check(std::abs(o.command.q_des[0]-(cfg.stand_pose[0]+p.defaults[0])*0.5f)<1e-5,"smooth WBC transition");
 state.q=p.defaults;step(2.8);o=step(3.4);check(o.mode==WbcMode::Wbc,"enter WBC");
 o=step(5.5);check(o.command_valid&&o.mode==WbcMode::Wbc,"policy inference");auto before=o.command;
 o=step(5.5,WbcRequest::Hold);check(o.mode==WbcMode::Braking&&o.request_accepted,"braking");
 for(int i=0;i<18;++i)check(std::abs(o.command.q_des[i]-before.q_des[i])<1e-5,"braking continuity");
 o=step(8.6);check(o.mode==WbcMode::ToHold,"return hold");auto start=o.command.q_des;
 o=step(9.6);check(std::abs(o.command.q_des[0]-(start[0]+cfg.stand_pose[0])*0.5f)<1e-4,"smooth hold transition");
 state.q=cfg.stand_pose;step(10.7);o=step(11.3);check(o.mode==WbcMode::Hold,"hold completion");
 step(11.9);o=step(12.5,WbcRequest::Lie);check(o.mode==WbcMode::ToLie&&o.request_accepted,"lie request");
 state.q=cfg.lie_pose;step(14.6);o=step(15.2);check(o.mode==WbcMode::Lie,"lie completion");
 o=step(15.3,WbcRequest::Stand);check(o.mode==WbcMode::ToHold,"stand request");
 state.imu_valid=false;o=step(15.4);check(o.mode==WbcMode::Fault&&!o.command_valid,"invalid feedback");
 std::cout<<"WBC mode and continuity checks passed\n";
}
