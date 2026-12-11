#include "SimModeRequest.h"
#include "SimModeResponse.h"
#include <dds/dds.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <thread>
#include <sys/wait.h>
#include <signal.h>
#include <unistd.h>
using Clock=std::chrono::steady_clock;
int main(int argc,char** argv){
 if(argc!=5)return 1;
 const char* xml="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name='lo'/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address='127.0.0.1'/></Peers></Discovery></Domain></CycloneDDS>";if(setenv("CYCLONEDDS_URI",xml,1))return 2;
 pid_t sim=fork();if(sim<0)return 3;if(sim==0){execl(argv[1],argv[1],argv[3],"12000","--accept-sim-commands","--initial-stand",static_cast<char*>(nullptr));_exit(127);}
 pid_t ctl=fork();if(ctl<0){kill(sim,SIGTERM);waitpid(sim,nullptr,0);return 4;}if(ctl==0){execl(argv[2],argv[2],"--sim-service",argv[4],"2800",static_cast<char*>(nullptr));_exit(127);}
 int result=0; dds_entity_t p=-1;
 try{
  p=dds_create_participant(1,nullptr,nullptr);if(p<0)throw std::runtime_error("participant");
  auto qt=dds_create_topic(p,&go2_piper_dds_SimModeRequest_desc,"go2_piper/sim/mode_request",nullptr,nullptr),rt=dds_create_topic(p,&go2_piper_dds_SimModeResponse_desc,"go2_piper/sim/mode_response",nullptr,nullptr);
  auto w=dds_create_writer(p,qt,nullptr,nullptr),r=dds_create_reader(p,rt,nullptr,nullptr);if(qt<0||rt<0||w<0||r<0)throw std::runtime_error("endpoints");
  uint64_t request_id=0;const uint64_t client=getpid();
  auto call=[&](unsigned command){go2_piper_dds_SimModeRequest q{};q.protocol_version=1;q.client_id=client;q.request_id=++request_id;q.command=command;auto end=Clock::now()+std::chrono::seconds(3);
   while(Clock::now()<end){dds_write(w,&q);auto next=Clock::now()+std::chrono::milliseconds(100);while(Clock::now()<next){go2_piper_dds_SimModeResponse a{};void* ptr[]={&a};dds_sample_info_t info{};int n=dds_take(r,ptr,&info,1,1);if(n>0&&info.valid_data&&a.client_id==client&&a.request_id==q.request_id)return a;std::this_thread::sleep_for(std::chrono::milliseconds(10));}}
   throw std::runtime_error("service response timeout");};
  auto wait_state=[&](unsigned desired,int max_seconds,bool require_policy){auto end=Clock::now()+std::chrono::seconds(max_seconds);while(Clock::now()<end){auto a=call(5);if(a.state==desired&&(!require_policy||a.policy_ticks>=10))return;if(a.state==7)throw std::runtime_error("controller entered fault");std::this_thread::sleep_for(std::chrono::milliseconds(100));}throw std::runtime_error("state transition timeout");};
  std::this_thread::sleep_for(std::chrono::seconds(3));auto initial=call(5);if(initial.state!=1||initial.policy_ticks!=0)throw std::runtime_error("startup not standing or policy ran without request");
  auto rl=call(1);if(!rl.accepted)throw std::runtime_error("first RL request rejected");wait_state(3,10,true);
  auto hold=call(2);if(!hold.accepted||hold.state!=8)throw std::runtime_error("hold request rejected");wait_state(1,10,false);
  std::this_thread::sleep_for(std::chrono::milliseconds(800));
  auto second=call(1);if(!second.accepted)throw std::runtime_error("second RL request rejected");wait_state(3,10,true);
  auto lie=call(3);if(!lie.accepted||lie.state!=8)throw std::runtime_error("lie did not first brake and return to stand");wait_state(5,10,false);wait_state(6,10,false);
  auto stand=call(4);if(!stand.accepted)throw std::runtime_error("stand from lie rejected");wait_state(1,12,false);
  std::puts("Stand without policy -> WBC -> Hold/Stand -> WBC -> Stand -> Lie passed.");
 }catch(const std::exception& e){std::fprintf(stderr,"mode workflow: %s\n",e.what());result=5;}
 if(p>=0)dds_delete(p);kill(ctl,SIGTERM);kill(sim,SIGTERM);waitpid(ctl,nullptr,0);waitpid(sim,nullptr,0);return result;
}
