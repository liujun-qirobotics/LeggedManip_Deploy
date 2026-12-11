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
 if(argc!=3) return 1; pid_t child=fork(); if(child<0)return 2;
 if(child==0){execl(argv[1],argv[1],argv[2],"900","--accept-sim-commands",static_cast<char*>(nullptr));_exit(127);}
 bool saw_leg=false,saw_arm=false,zero_leg=false,zero_arm=false,rejected=true;
 try {
  dds::domain::DomainParticipant p(1); dds::pub::Publisher pub(p); dds::sub::Subscriber sub(p);
  dds::topic::Topic<unitree_go::msg::dds_::LowCmd_> ct(p,"rt/lowcmd"); dds::pub::DataWriter<unitree_go::msg::dds_::LowCmd_> cw(pub,ct);
  dds::topic::Topic<unitree_go::msg::dds_::LowState_> st(p,"rt/lowstate"); dds::sub::DataReader<unitree_go::msg::dds_::LowState_> sr(sub,st);
  auto cp=dds_create_participant(1,nullptr,nullptr); auto at=dds_create_topic(cp,&go2_piper_dds_ArmCommand_desc,"go2_piper/raw/arm_command",nullptr,nullptr);auto aw=dds_create_writer(cp,at,nullptr,nullptr);
  auto rt=dds_create_topic(cp,&go2_piper_dds_ArmState_desc,"go2_piper/raw/arm_state",nullptr,nullptr);auto rr=dds_create_reader(cp,rt,nullptr,nullptr); if(cp<0||at<0||aw<0||rt<0||rr<0) throw std::runtime_error("DDS setup failed");
  unitree_go::msg::dds_::LowCmd_ cmd; for(int i=0;i<12;++i)cmd.motor_cmd()[i].mode(1); cmd.motor_cmd()[0].tau(.001f);
  go2_piper_dds_ArmCommand a{}; a.protocol_version=1;a.session_id=123;a.enable_request=true;a.requested_mode=1;a.valid_for_ms=80;a.tau_ff[0]=.001f;
  auto start=std::chrono::steady_clock::now();
  while(std::chrono::steady_clock::now()-start<std::chrono::milliseconds(3800)) {
   auto elapsed=std::chrono::steady_clock::now()-start;
   if(elapsed<std::chrono::milliseconds(2000)) {cw.write(cmd);++a.sequence_number;dds_write(aw,&a);}
   else if(elapsed>std::chrono::milliseconds(2700)) {a.session_id=456;++a.sequence_number;dds_write(aw,&a);}
   for(const auto& sample:sr.take()) if(sample.info().valid()) {float t=sample.data().motor_state()[0].tau_est(); if(elapsed<std::chrono::milliseconds(2000)&&std::abs(t-.001f)<.00001f)saw_leg=true; if(elapsed>std::chrono::milliseconds(2300)&&std::abs(t)<.00001f)zero_leg=true;}
   go2_piper_dds_ArmState state{};void* ptr[]={&state};dds_sample_info_t info{};int n=dds_take(rr,ptr,&info,1,1);
   if(n>0&&info.valid_data&&state.tau_valid[0]) {float t=state.tau[0]; if(elapsed<std::chrono::milliseconds(2000)&&std::abs(t-.001f)<.00001f)saw_arm=true; if(elapsed>std::chrono::milliseconds(2300)&&elapsed<std::chrono::milliseconds(2700)&&std::abs(t)<.00001f)zero_arm=true; if(elapsed>std::chrono::milliseconds(3000)&&std::abs(t)>.00001f)rejected=false;}
   std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  dds_delete(cp);
 } catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());}
 int status=0;if(waitpid(child,&status,0)<0||!WIFEXITED(status)||WEXITSTATUS(status)!=0)return 3;
 if(!(saw_leg&&saw_arm&&zero_leg&&zero_arm&&rejected)){std::fprintf(stderr,"watchdog: leg=%d arm=%d legzero=%d armzero=%d reject=%d\n",saw_leg,saw_arm,zero_leg,zero_arm,rejected);return 4;} return 0;
}
