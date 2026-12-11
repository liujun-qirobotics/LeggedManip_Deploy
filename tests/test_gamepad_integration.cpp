#include "SimModeRequest.h"
#include "SimModeResponse.h"
#include "SimVisualization.h"
#include <dds/dds.h>
#include <linux/joystick.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include <string>
#include <thread>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <signal.h>
#include <unistd.h>
using Clock=std::chrono::steady_clock;
int main(int argc,char** argv){
 if(argc<6||argc>8)return 1;bool require_fingers=argc>=7&&std::string(argv[6])=="--require-fingers";if(argc>=7&&!require_fingers)return 1;const char* sim_config=argc==8?argv[7]:nullptr;
 const char* xml="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name='lo'/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address='127.0.0.1'/></Peers></Discovery></Domain></CycloneDDS>";if(setenv("CYCLONEDDS_URI",xml,1))return 2;
 char temp[]="/tmp/teleop-test-XXXXXX";char* dir=mkdtemp(temp);if(!dir)return 3;std::string fifo=std::string(dir)+"/gamepad";if(mkfifo(fifo.c_str(),0600))return 4;int fd=open(fifo.c_str(),O_RDWR|O_NONBLOCK|O_CLOEXEC);if(fd<0)return 5;
 pid_t sim=fork();if(sim<0)return 6;if(sim==0){if(sim_config)execl(argv[1],argv[1],argv[3],"16000","--accept-sim-commands","--initial-stand","--visualization","--sim-config",sim_config,static_cast<char*>(nullptr));else execl(argv[1],argv[1],argv[3],"16000","--accept-sim-commands","--initial-stand","--visualization",static_cast<char*>(nullptr));_exit(127);}
 pid_t ctl=fork();if(ctl<0){kill(sim,SIGTERM);waitpid(sim,nullptr,0);return 7;}if(ctl==0){if(sim_config)execl(argv[2],argv[2],"--sim-service",argv[4],"3500","--gamepad",fifo.c_str(),"--teleop-config",argv[5],"--sim-config",sim_config,static_cast<char*>(nullptr));else execl(argv[2],argv[2],"--sim-service",argv[4],"3500","--gamepad",fifo.c_str(),"--teleop-config",argv[5],static_cast<char*>(nullptr));_exit(127);}
 int result=0;dds_entity_t p=-1;
 try{
  p=dds_create_participant(1,nullptr,nullptr);if(p<0)throw std::runtime_error("participant");
  auto qt=dds_create_topic(p,&go2_piper_dds_SimModeRequest_desc,"go2_piper/sim/mode_request",nullptr,nullptr),rt=dds_create_topic(p,&go2_piper_dds_SimModeResponse_desc,"go2_piper/sim/mode_response",nullptr,nullptr);
  auto w=dds_create_writer(p,qt,nullptr,nullptr),r=dds_create_reader(p,rt,nullptr,nullptr);if(qt<0||rt<0||w<0||r<0)throw std::runtime_error("endpoints");
  auto vt=dds_create_topic(p,&go2_piper_dds_SimVisualization_desc,"go2_piper/sim/visualization",nullptr,nullptr);auto vq=dds_create_qos();dds_qset_reliability(vq,DDS_RELIABILITY_BEST_EFFORT,0);dds_qset_history(vq,DDS_HISTORY_KEEP_LAST,1);auto vr=dds_create_reader(p,vt,vq,nullptr);dds_delete_qos(vq);if(vr<0)throw std::runtime_error("visualization reader");
  auto position=[&](){go2_piper_dds_SimVisualization v{},latest{};bool got=false;auto end=Clock::now()+std::chrono::seconds(2);while(Clock::now()<end&&!got){void* ptr[]={&v};dds_sample_info_t info{};int n=dds_take(vr,ptr,&info,1,1);if(n>0&&info.valid_data){latest=v;got=true;}else std::this_thread::sleep_for(std::chrono::milliseconds(10));}if(!got)throw std::runtime_error("no position");return latest;};
  uint64_t request_id=0;const uint64_t client=getpid();
  auto status=[&](){go2_piper_dds_SimModeRequest q{};q.protocol_version=1;q.client_id=client;q.request_id=++request_id;q.command=5;auto end=Clock::now()+std::chrono::seconds(3);
   while(Clock::now()<end){dds_write(w,&q);auto next=Clock::now()+std::chrono::milliseconds(100);while(Clock::now()<next){go2_piper_dds_SimModeResponse a{};void* ptr[]={&a};dds_sample_info_t info{};int n=dds_take(r,ptr,&info,1,1);if(n>0&&info.valid_data&&a.client_id==client&&a.request_id==q.request_id)return a;std::this_thread::sleep_for(std::chrono::milliseconds(10));}}
   throw std::runtime_error("service response timeout");};
  auto event=[&](unsigned char type,unsigned char number,short value){js_event e{};e.type=type;e.number=number;e.value=value;if(write(fd,&e,sizeof(e))!=sizeof(e))throw std::runtime_error("gamepad write");};
  std::this_thread::sleep_for(std::chrono::seconds(3));event(JS_EVENT_AXIS,2,-32767);std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto initial=status();if(initial.state!=1||initial.policy_ticks!=0)throw std::runtime_error("unexpected initial state");
  event(JS_EVENT_BUTTON,4,1);event(JS_EVENT_BUTTON,3,1);std::this_thread::sleep_for(std::chrono::milliseconds(150));event(JS_EVENT_BUTTON,3,0);event(JS_EVENT_BUTTON,4,0);
  auto end=Clock::now()+std::chrono::seconds(10);bool entered=false;
  while(Clock::now()<end){auto a=status();if(a.state==3&&a.policy_ticks>2){entered=true;break;}if(a.state==7)throw std::runtime_error("controller fault");std::this_thread::sleep_for(std::chrono::milliseconds(100));}if(!entered)throw std::runtime_error("gamepad WBC request did not complete");
  auto initial_wbc=status();if(std::abs(initial_wbc.task_ee_pose[0]-.45f)>1e-5||std::abs(initial_wbc.task_ee_pose[1])>1e-5||std::abs(initial_wbc.task_ee_pose[2]-.578f)>1e-5)throw std::runtime_error("unexpected WBC initial end-effector target");
  auto before=position();event(JS_EVENT_AXIS,1,-32767);std::this_thread::sleep_for(std::chrono::seconds(2));auto mid=position();std::this_thread::sleep_for(std::chrono::seconds(2));auto after=position();double qw=before.root_pose[3],x=before.root_pose[4],y=before.root_pose[5],z=before.root_pose[6];double forward=(after.root_pose[0]-mid.root_pose[0])*(1-2*(y*y+z*z))+(after.root_pose[1]-mid.root_pose[1])*2*(x*y+qw*z);std::fprintf(stderr,"WALK sustained body-forward displacement in last 2s: %.3f m\n",forward);if(forward<.10||after.root_pose[2]<.20)throw std::runtime_error("forward command failed to sustain motion or robot fell");event(JS_EVENT_AXIS,3,16384);std::this_thread::sleep_for(std::chrono::milliseconds(700));auto move=status();if(move.task_velocity[0]<.3f||move.task_velocity[2]>-.02f)throw std::runtime_error("walking input did not reach policy command");
  event(JS_EVENT_AXIS,3,0);event(JS_EVENT_AXIS,4,0);event(JS_EVENT_AXIS,2,32767);std::this_thread::sleep_for(std::chrono::milliseconds(100));
  auto fingers=position();if(require_fingers&&!fingers.fingers_valid)throw std::runtime_error("finger joints missing");if(fingers.fingers_valid){event(JS_EVENT_BUTTON,2,1);std::this_thread::sleep_for(std::chrono::milliseconds(150));event(JS_EVENT_BUTTON,2,0);std::this_thread::sleep_for(std::chrono::milliseconds(1400));auto opened=position();if(!opened.fingers_valid||opened.finger_position[0]<.018f||opened.finger_position[1]>-.018f)throw std::runtime_error("fingers failed to open");event(JS_EVENT_BUTTON,1,1);std::this_thread::sleep_for(std::chrono::milliseconds(150));event(JS_EVENT_BUTTON,1,0);std::this_thread::sleep_for(std::chrono::milliseconds(1700));auto closed=position();if(closed.finger_position[0]>.004f||closed.finger_position[1]<-.004f)throw std::runtime_error("fingers failed to close");}
  event(JS_EVENT_AXIS,4,-32767);event(JS_EVENT_AXIS,7,-32767);std::this_thread::sleep_for(std::chrono::milliseconds(800));auto arm=status();if(arm.task_ee_pose[0]<=.46f||arm.task_ee_pose[2]<=.588f||std::abs(arm.task_velocity[2])>.01f)throw std::runtime_error("arm layer did not update pose or clear yaw");
  event(JS_EVENT_AXIS,3,0);event(JS_EVENT_AXIS,4,0);event(JS_EVENT_AXIS,7,0);event(JS_EVENT_BUTTON,5,1);std::this_thread::sleep_for(std::chrono::milliseconds(100));event(JS_EVENT_AXIS,4,-32767);event(JS_EVENT_AXIS,6,-32767);event(JS_EVENT_AXIS,3,16384);
  std::this_thread::sleep_for(std::chrono::milliseconds(800));auto orientation=status();
  float norm=0;for(int i=3;i<7;++i)norm+=orientation.task_ee_pose[i]*orientation.task_ee_pose[i];
  if(std::abs(norm-1.f)>1e-5f||orientation.task_ee_pose[4]<=.01f||orientation.task_ee_pose[5]<=.01f||orientation.task_ee_pose[6]>=-.01f||std::abs(orientation.task_ee_pose[0]-arm.task_ee_pose[0])>.005f)throw std::runtime_error("orientation layer did not produce normalized wxyz orientation or changed position");
  event(JS_EVENT_BUTTON,5,0);event(JS_EVENT_AXIS,3,0);event(JS_EVENT_AXIS,4,0);event(JS_EVENT_AXIS,6,0);event(JS_EVENT_AXIS,7,0);
  std::this_thread::sleep_for(std::chrono::milliseconds(150));auto frozen=status();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));auto frozen2=status();for(int i=3;i<7;++i)if(std::abs(frozen.task_ee_pose[i]-frozen2.task_ee_pose[i])>1e-6)throw std::runtime_error("orientation did not hold after release");
  event(JS_EVENT_AXIS,2,-32767);std::this_thread::sleep_for(std::chrono::milliseconds(200));
  auto chord=[&](unsigned char button){event(JS_EVENT_BUTTON,4,1);event(JS_EVENT_BUTTON,button,1);std::this_thread::sleep_for(std::chrono::milliseconds(150));event(JS_EVENT_BUTTON,button,0);event(JS_EVENT_BUTTON,4,0);};
  auto wait_mode=[&](unsigned wanted){auto until=Clock::now()+std::chrono::seconds(12);while(Clock::now()<until){auto a=status();if(a.state==wanted)return;if(a.state==7)throw std::runtime_error("controller fault during gamepad posture switch");std::this_thread::sleep_for(std::chrono::milliseconds(100));}throw std::runtime_error("gamepad posture switch timeout");};
  chord(0);auto braking=status();if(braking.state!=8||braking.task_velocity[0]<=0.01f)throw std::runtime_error("hold did not start gradual braking while policy continued");std::this_thread::sleep_for(std::chrono::milliseconds(300));auto slowing=status();if(slowing.state!=8||slowing.policy_ticks<=braking.policy_ticks||slowing.task_velocity[0]>=braking.task_velocity[0])throw std::runtime_error("hold braking did not reduce velocity under policy control");event(JS_EVENT_AXIS,1,0);wait_mode(1);std::this_thread::sleep_for(std::chrono::milliseconds(800));chord(0);wait_mode(6);chord(2);wait_mode(1);std::this_thread::sleep_for(std::chrono::milliseconds(800));chord(3);wait_mode(3);
  close(fd);fd=-1;end=Clock::now()+std::chrono::seconds(3);bool stopped=false;while(Clock::now()<end){auto a=status();if((a.state==4||a.state==1)&&std::abs(a.task_velocity[0])<1e-6){stopped=true;break;}std::this_thread::sleep_for(std::chrono::milliseconds(50));}if(!stopped)throw std::runtime_error("gamepad disconnect did not request hold");
  std::puts("Gamepad: WBC, sustained walking, arm controls, LB+A Hold/Lie, Stand and disconnect passed.");
 }catch(const std::exception& e){std::fprintf(stderr,"gamepad integration: %s\n",e.what());result=8;}
 if(p>=0)dds_delete(p);if(fd>=0)close(fd);kill(ctl,SIGTERM);kill(sim,SIGTERM);waitpid(ctl,nullptr,0);waitpid(sim,nullptr,0);unlink(fifo.c_str());rmdir(dir);return result;
}
