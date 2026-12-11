#include "go2_piper/policy_core.hpp"
#include "go2_piper/sim_fsm.hpp"
#include "go2_piper/sim_readiness.hpp"
#include "ArmState.h"
#include "ArmCommand.h"
#include <dds/dds.hpp>
#include <dds/dds.h>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <thread>
#include <algorithm>
#include <unistd.h>
int main(int argc,char** argv) {
 bool fsm_mode=argc==5 && std::string(argv[1])=="--fsm-sim" && std::string(argv[4])=="--request-rl";
 bool direct_mode=argc==4 && std::string(argv[1])=="--simulation-test";
 if(!fsm_mode && !direct_mode) { std::fprintf(stderr,"Usage: %s --simulation-test DEPLOY.yaml TICKS | --fsm-sim DEPLOY.yaml TICKS --request-rl\n",argv[0]); return 2; }
 char* end=nullptr; long limit=std::strtol(argv[3],&end,10); if(*argv[3]=='\0'||*end!='\0'||limit<1||limit>100000) return 2;
 try {
  auto config=go2_piper::PolicyConfig::Load(argv[2]); go2_piper::ObservationBuilder builder(config); go2_piper::PolicyRunner policy(config);
  const char* xml="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name='lo'/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address='127.0.0.1'/></Peers></Discovery></Domain></CycloneDDS>";
  if(setenv("CYCLONEDDS_URI",xml,1)!=0) throw std::runtime_error("DDS isolation setup failed");
  dds::domain::DomainParticipant p(1); dds::sub::Subscriber sub(p); dds::pub::Publisher pub(p);
  dds::topic::Topic<unitree_go::msg::dds_::LowState_> st(p,"rt/lowstate"); dds::sub::DataReader<unitree_go::msg::dds_::LowState_> sr(sub,st);
  dds::topic::Topic<unitree_go::msg::dds_::LowCmd_> ct(p,"rt/lowcmd"); dds::pub::DataWriter<unitree_go::msg::dds_::LowCmd_> cw(pub,ct);
  dds_entity_t cp=dds_create_participant(1,nullptr,nullptr); if(cp<0) throw std::runtime_error("DDS participant creation failed");
  auto ast=dds_create_topic(cp,&go2_piper_dds_ArmState_desc,"go2_piper/raw/arm_state",nullptr,nullptr); auto ar=ast<0?ast:dds_create_reader(cp,ast,nullptr,nullptr);
  auto act=dds_create_topic(cp,&go2_piper_dds_ArmCommand_desc,"go2_piper/raw/arm_command",nullptr,nullptr); auto aw=act<0?act:dds_create_writer(cp,act,nullptr,nullptr);
  if(ar<0||aw<0) throw std::runtime_error("DDS arm endpoint creation failed");
  go2_piper::RobotState state; go2_piper::UserCommand user; user.velocity_valid=user.ee_pose_valid=true; user.ee_pose={0.5f,0,0.45f,1,0,0,0}; go2_piper::JointVector previous{};
  auto deadline=std::chrono::steady_clock::now(); auto startup=deadline+std::chrono::seconds(5); auto leg_time=std::chrono::steady_clock::time_point{},arm_time=leg_time;
  uint64_t last_seq=0, arm_source=0; bool have_seq=false; long ticks=0;
  go2_piper::SimFsm fsm; go2_piper::SimReadinessTracker readiness; go2_piper::JointVector entry_q{}; auto entry_time=deadline;
  while(ticks<limit) {
   auto now=std::chrono::steady_clock::now();
   for(const auto& s:sr.take()) if(s.info().valid()) {auto& m=s.data(); for(int i=0;i<12;++i){state.q[i]=m.motor_state()[i].q(); state.dq[i]=m.motor_state()[i].dq();} state.quat_wxyz=m.imu_state().quaternion(); state.gyro_body=m.imu_state().gyroscope(); state.leg_valid=state.imu_valid=true; leg_time=now;}
   for(int j=0;j<32;++j) {go2_piper_dds_ArmState a{}; void* ptr[]={&a}; dds_sample_info_t info{}; int n=dds_take(ar,ptr,&info,1,1); if(n<0) throw std::runtime_error("arm state read error"); if(!n) break;
    bool valid=info.valid_data && a.protocol_version==1 && a.connected; for(int i=0;i<6;++i) valid=valid && a.q_valid[i] && a.dq_valid[i];
    if(valid && (!have_seq || (a.source_id==arm_source && a.sequence_number>last_seq))) {for(int i=0;i<6;++i){state.q[12+i]=a.q[i]; state.dq[12+i]=a.dq[i];} state.arm_valid=true; arm_time=now; last_seq=a.sequence_number; arm_source=a.source_id; have_seq=true;}
   }
   bool ready=state.leg_valid && state.imu_valid && state.arm_valid && now-leg_time<std::chrono::milliseconds(100) && now-arm_time<std::chrono::milliseconds(100);
   if(!ready) {if(ticks>0||now>startup) throw std::runtime_error("simulation state missing or stale"); deadline=now+std::chrono::milliseconds(10); std::this_thread::sleep_until(deadline); continue;}
   go2_piper::JointVector target{};
   if(fsm_mode) {
    auto current=fsm.state(); auto elapsed=std::chrono::duration<double>(now-entry_time).count();
    bool legs_ready=false, arm_ready=false;
    if(current==go2_piper::SimState::StandUp) legs_ready=elapsed>=2.0 && readiness.Update(state,config.defaults,0,12,now);
    if(current==go2_piper::SimState::ArmReady) arm_ready=elapsed>=2.0 && readiness.Update(state,config.defaults,12,18,now);
    if((current==go2_piper::SimState::StandUp || current==go2_piper::SimState::ArmReady) && elapsed>8.0) {
      float up_z=1-2*(state.quat_wxyz[1]*state.quat_wxyz[1]+state.quat_wxyz[2]*state.quat_wxyz[2]);
      float omega=std::sqrt(state.gyro_body[0]*state.gyro_body[0]+state.gyro_body[1]*state.gyro_body[1]+state.gyro_body[2]*state.gyro_body[2]);
      std::fprintf(stderr,"Preparation timeout: state=%d elapsed=%.3f up_z=%.4f gyro_norm=%.4f\n",static_cast<int>(current),elapsed,up_z,omega);
      for(int i=0;i<18;++i) std::fprintf(stderr,"joint %d q=%.4f target=%.4f\n",i,state.q[i],config.defaults[i]);
      throw std::runtime_error("simulation preparation timed out");
    }
    go2_piper::SimFsmInput input; input.feedback_valid=ready; input.authorized=true; input.request_stand=true; input.policy_ready=true; input.request_rl=true;
    input.stand_ready=current==go2_piper::SimState::StandUp && legs_ready;
    input.arm_ready=current==go2_piper::SimState::ArmReady && arm_ready;
    if(fsm.Step(input)) { entry_q=state.q; entry_time=now; elapsed=0; current=fsm.state(); readiness.Reset();
      if(current==go2_piper::SimState::RLControl) {builder.Reset(); previous.fill(0);}
      std::fprintf(stderr,"Simulation FSM state: %d\n",static_cast<int>(current));
    }
    if(current==go2_piper::SimState::StandUp || current==go2_piper::SimState::ArmReady) {
      float alpha=static_cast<float>(std::clamp(elapsed/2.0,0.0,1.0));
      for(int i=0;i<18;++i) {
        if(current==go2_piper::SimState::StandUp) target[i]=(i<12)?entry_q[i]+alpha*(config.defaults[i]-entry_q[i]):entry_q[i];
        else target[i]=(i<12)?config.defaults[i]:entry_q[i]+alpha*(config.defaults[i]-entry_q[i]);
      }
    } else if(current==go2_piper::SimState::RLControl) {
      auto obs=builder.Build(state,user,previous); auto action=go2_piper::ProcessAction(config,policy.Infer(obs)); previous=action.clipped; target=action.target;
    } else throw std::runtime_error("simulation FSM entered unsupported state");
   } else {
    auto obs=builder.Build(state,user,previous); auto action=go2_piper::ProcessAction(config,policy.Infer(obs)); previous=action.clipped; target=action.target;
   }
   unitree_go::msg::dds_::LowCmd_ cmd; for(int i=0;i<12;++i){auto& m=cmd.motor_cmd()[i];m.mode(1);m.q(target[i]);m.dq(0);m.kp(config.kp[i]);m.kd(config.kd[i]);m.tau(0);} cw.write(cmd);
   go2_piper_dds_ArmCommand arm{}; arm.protocol_version=1; arm.session_id=static_cast<uint64_t>(getpid()); arm.sequence_number=ticks+1; arm.requested_mode=1; arm.enable_request=true; arm.valid_for_ms=80;
   for(int i=0;i<6;++i){int j=i+12;arm.q_des[i]=target[j];arm.kp[i]=config.kp[j];arm.kd[i]=config.kd[j];} if(dds_write(aw,&arm)<0) throw std::runtime_error("simulation arm command write error");
   ++ticks; deadline+=std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(config.dt)); now=std::chrono::steady_clock::now(); if(deadline<now) deadline=now; std::this_thread::sleep_until(deadline);
  }
  dds_delete(cp); std::printf("Completed %ld simulation policy ticks.\n",ticks);
 } catch(const std::exception& e){std::fprintf(stderr,"Simulation policy test failed: %s\n",e.what());return 1;}
}
