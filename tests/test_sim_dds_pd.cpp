#include "ArmState.h"
#include "ArmCommand.h"
#include <dds/dds.hpp>
#include <dds/dds.h>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <thread>
#include <sys/wait.h>
#include <unistd.h>
int main(int argc,char** argv) {
 if(argc!=3) return 1; auto child=fork(); if(child<0) return 2;
 if(child==0){execl(argv[1],argv[1],argv[2],"800","--accept-sim-commands",static_cast<char*>(nullptr));_exit(127);}
 bool leg_ok=false,arm_ok=false;
 try {
  dds::domain::DomainParticipant part(1); dds::pub::Publisher pub(part); dds::sub::Subscriber sub(part);
  dds::topic::Topic<unitree_go::msg::dds_::LowCmd_> ct(part,"rt/lowcmd"); dds::pub::DataWriter<unitree_go::msg::dds_::LowCmd_> cw(pub,ct);
  dds::topic::Topic<unitree_go::msg::dds_::LowState_> st(part,"rt/lowstate"); dds::sub::DataReader<unitree_go::msg::dds_::LowState_> sr(sub,st);
  dds_entity_t cp=dds_create_participant(1,nullptr,nullptr); if(cp<0) throw std::runtime_error("DDS participant");
  auto at=dds_create_topic(cp,&go2_piper_dds_ArmCommand_desc,"go2_piper/raw/arm_command",nullptr,nullptr);
  auto aw=dds_create_writer(cp,at,nullptr,nullptr);
  auto ast=dds_create_topic(cp,&go2_piper_dds_ArmState_desc,"go2_piper/raw/arm_state",nullptr,nullptr);
  auto ar=dds_create_reader(cp,ast,nullptr,nullptr); if(at<0||aw<0||ast<0||ar<0) throw std::runtime_error("DDS endpoint");
  unitree_go::msg::dds_::LowCmd_ cmd; for(int i=0;i<12;++i) cmd.motor_cmd()[i].mode(1);
  cmd.motor_cmd()[0].q(0.2f); cmd.motor_cmd()[0].kp(0.001f); cmd.motor_cmd()[0].kd(0.0001f);
  go2_piper_dds_ArmCommand arm{}; arm.protocol_version=1; arm.session_id=123; arm.requested_mode=1; arm.enable_request=true; arm.valid_for_ms=80; arm.q_des[0]=0.2f; arm.kp[0]=0.001f; arm.kd[0]=0.0001f;
  auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);
  while(std::chrono::steady_clock::now()<end) {
   cw.write(cmd); ++arm.sequence_number; if(dds_write(aw,&arm)<0) throw std::runtime_error("DDS write");
   for(const auto& v:sr.take()) if(v.info().valid() && v.data().motor_state()[0].q()>0.01f) leg_ok=true;
   go2_piper_dds_ArmState state{}; void* ptr[]={&state}; dds_sample_info_t info{}; int n=dds_take(ar,ptr,&info,1,1);
   if(n>0 && info.valid_data && state.q_valid[0] && state.q[0]>0.01f) arm_ok=true;
   std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  dds_delete(cp);
 } catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());}
 int status=0; if(waitpid(child,&status,0)<0||!WIFEXITED(status)||WEXITSTATUS(status)!=0) return 3;
 if(!leg_ok||!arm_ok){std::fprintf(stderr,"missing PD response: leg=%d arm=%d\n",leg_ok,arm_ok);return 4;} return 0;
}
