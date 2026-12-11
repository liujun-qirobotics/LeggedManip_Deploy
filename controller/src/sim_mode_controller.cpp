#include "go2_piper/policy_core.hpp"
#include "go2_piper/sim_postures.hpp"
#include "go2_piper/sim_readiness.hpp"
#include "ArmState.h"
#include "ArmCommand.h"
#include "SimModeRequest.h"
#include "SimModeResponse.h"
#include "SimVisualization.h"
#include "SimGripperCommand.h"
#include "simulation/config.hpp"
#include "teleop/xbox_input.hpp"
#include "teleop/command_mapper.hpp"
#include "teleop/orientation.hpp"
#include <dds/dds.hpp>
#include <dds/dds.h>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <string>
#include <thread>
#include <unordered_map>
#include <optional>
#include <unistd.h>
namespace {
enum Mode : unsigned { Stand=1, ToWbc=2, Wbc=3, ReturnStand=4, ToLie=5, Lying=6, Fault=7, Braking=8 };
enum Request : unsigned { RequestRl=1, RequestHold=2, RequestLie=3, RequestStand=4, RequestStatus=5 };
const char* mode_name(Mode m){switch(m){case Stand:return "HOLD";case ToWbc:return "TO_WBC";case Wbc:return "WBC";case Braking:return "BRAKING";case ReturnStand:return "TO_HOLD";case ToLie:return "TO_LIE";case Lying:return "LIE";default:return "FAULT";}}
}
int main(int argc,char** argv) {
 int input_argc=argc;std::string sim_config_path;if(argc>=6&&std::string(argv[argc-2])=="--sim-config"){sim_config_path=argv[argc-1];input_argc-=2;}
 if((input_argc!=4 && input_argc!=8) || std::string(argv[1])!="--sim-service" || (input_argc==8 && (std::string(argv[4])!="--gamepad" || std::string(argv[6])!="--teleop-config"))) {std::fprintf(stderr,"Usage: %s --sim-service DEPLOY.yaml TICKS [--gamepad DEVICE --teleop-config YAML] [--sim-config YAML]\n",argv[0]);return 2;}
 char* end=nullptr;long limit=std::strtol(argv[3],&end,10);if(*argv[3]=='\0'||*end||limit<1||limit>100000)return 2;
 try {
  auto config=go2_piper::PolicyConfig::Load(argv[2]);auto sim_config=sim_config_path.empty()?simulation::Config{}:simulation::Config::Load(sim_config_path);double ratio=config.dt/sim_config.timestep;if(std::abs(ratio-std::round(ratio))>1e-4||ratio<1)throw std::runtime_error("simulation timestep must divide the policy period");go2_piper::ObservationBuilder builder(config);go2_piper::PolicyRunner policy(config);
  std::optional<teleop::XboxInput> gamepad;std::optional<teleop::CommandMapper> mapper;teleop::MapperConfig teleop_config;std::array<float,3> arm_rpy{};bool gamepad_was_connected=false;
  if(input_argc==8){teleop_config=teleop::MapperConfig::Load(argv[7]);for(int i=0;i<3;++i)if(sim_config.initial_ee_pose[i]<teleop_config.arm_min[i]||sim_config.initial_ee_pose[i]>teleop_config.arm_max[i])throw std::runtime_error("initial_ee_pose outside teleop arm_min/arm_max; update both configurations");gamepad.emplace(argv[5],teleop::XboxLayout::Load(argv[7]));mapper.emplace(teleop_config);}
  const char* xml="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name='lo'/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address='127.0.0.1'/></Peers></Discovery></Domain></CycloneDDS>";
  if(setenv("CYCLONEDDS_URI",xml,1)!=0)throw std::runtime_error("DDS isolation setup failed");
  dds::domain::DomainParticipant participant(1);dds::sub::Subscriber sub(participant);dds::pub::Publisher pub(participant);
  dds::topic::Topic<unitree_go::msg::dds_::LowState_> lt(participant,"rt/lowstate");dds::sub::DataReader<unitree_go::msg::dds_::LowState_> lr(sub,lt);
  dds::topic::Topic<unitree_go::msg::dds_::LowCmd_> lct(participant,"rt/lowcmd");dds::pub::DataWriter<unitree_go::msg::dds_::LowCmd_> lw(pub,lct);
  dds_entity_t cp=dds_create_participant(1,nullptr,nullptr);if(cp<0)throw std::runtime_error("DDS participant");
  auto topic=[&](const dds_topic_descriptor_t* desc,const char* name){auto t=dds_create_topic(cp,desc,name,nullptr,nullptr);if(t<0)throw std::runtime_error("DDS topic");return t;};
  auto ar=dds_create_reader(cp,topic(&go2_piper_dds_ArmState_desc,"go2_piper/raw/arm_state"),nullptr,nullptr);
  auto aw=dds_create_writer(cp,topic(&go2_piper_dds_ArmCommand_desc,"go2_piper/raw/arm_command"),nullptr,nullptr);
  auto mr=dds_create_reader(cp,topic(&go2_piper_dds_SimModeRequest_desc,"go2_piper/sim/mode_request"),nullptr,nullptr);
  auto mw=dds_create_writer(cp,topic(&go2_piper_dds_SimModeResponse_desc,"go2_piper/sim/mode_response"),nullptr,nullptr);
  auto gw=dds_create_writer(cp,topic(&go2_piper_dds_SimGripperCommand_desc,"go2_piper/sim/gripper_command"),nullptr,nullptr);
  auto vq=dds_create_qos();dds_qset_reliability(vq,DDS_RELIABILITY_BEST_EFFORT,0);dds_qset_history(vq,DDS_HISTORY_KEEP_LAST,1);auto vr=dds_create_reader(cp,topic(&go2_piper_dds_SimVisualization_desc,"go2_piper/sim/visualization"),vq,nullptr);dds_delete_qos(vq);
  if(ar<0||aw<0||mr<0||mw<0||gw<0)throw std::runtime_error("DDS endpoint");
  const auto initial_ee=sim_config.initial_ee_pose;
  go2_piper::RobotState state;go2_piper::UserCommand user;user.velocity_valid=user.ee_pose_valid=true;user.ee_pose=initial_ee;go2_piper::JointVector previous{},entry{},last_target=sim_config.stand_pose;double root_xyz[3]{};bool have_root=false,have_fingers=false;float gripper=0,gripper_goal=0,finger_position[2]{};
  using Clock=std::chrono::steady_clock;auto now=Clock::now(),deadline=now,startup=now+std::chrono::seconds(5),leg_time=Clock::time_point{},arm_time=leg_time,entry_time=now;
  go2_piper::SimReadinessSettings readiness_settings;readiness_settings.joint_tolerance=readiness_settings.abduction_tolerance=readiness_settings.calf_tolerance=sim_config.joint_tolerance;readiness_settings.minimum_up_z=sim_config.minimum_up_z;readiness_settings.max_angular_speed=sim_config.max_angular_speed;readiness_settings.stable_for=std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(sim_config.stable_seconds));auto stand_settings=readiness_settings,wbc_settings=readiness_settings;stand_settings.abduction_tolerance=sim_config.stand_abduction_tolerance;wbc_settings.calf_tolerance=sim_config.wbc_calf_tolerance;go2_piper::SimReadinessTracker readiness(readiness_settings),stand_readiness(stand_settings),wbc_readiness(wbc_settings);Mode mode=Stand;bool pending_lie=false,have_seq=false;
  go2_piper::JointVector stand_kp=config.kp,stand_kd=config.kd,last_kp=config.kp,last_kd=config.kd,entry_kp=config.kp,entry_kd=config.kd;
  for(int i=0;i<12;++i){stand_kp[i]=sim_config.stand_leg_kp;stand_kd[i]=sim_config.stand_leg_kd;last_kp[i]=stand_kp[i];last_kd[i]=stand_kd[i];}uint64_t arm_seq=0,arm_source=0;long ticks=0;uint64_t policy_ticks=0;auto next_log=now,braking_started=now;double braking_duration=0;
  std::unordered_map<uint64_t,go2_piper_dds_SimModeResponse> response_cache;
  auto enter=[&](Mode next,Clock::time_point time){mode=next;entry=last_target;entry_kp=last_kp;entry_kd=last_kd;entry_time=time;readiness.Reset();stand_readiness.Reset();wbc_readiness.Reset();std::fprintf(stderr,"MODE %u %s\n",unsigned(mode),mode_name(mode));if(mode==Wbc){builder.Reset();previous.fill(0);user.velocity.fill(0);user.ee_pose=initial_ee;arm_rpy.fill(0);}};
  std::fprintf(stderr,"MODE %u\n",unsigned(mode));
  while(ticks<limit) {
   now=Clock::now();
   if(vr>=0)for(int i=0;i<32;++i){go2_piper_dds_SimVisualization v{};void* ptr[]={&v};dds_sample_info_t info{};int n=dds_take(vr,ptr,&info,1,1);if(n<=0)break;if(info.valid_data&&v.protocol_version==1){for(int j=0;j<3;++j)root_xyz[j]=v.root_pose[j];have_root=true;have_fingers=v.fingers_valid;if(have_fingers)for(int j=0;j<2;++j)finger_position[j]=v.finger_position[j];}}
   for(const auto& sample:lr.take())if(sample.info().valid()){auto& m=sample.data();for(int i=0;i<12;++i){state.q[i]=m.motor_state()[i].q();state.dq[i]=m.motor_state()[i].dq();}state.quat_wxyz=m.imu_state().quaternion();state.gyro_body=m.imu_state().gyroscope();state.leg_valid=state.imu_valid=true;leg_time=now;}
   for(int i=0;i<32;++i){go2_piper_dds_ArmState a{};void* ptr[]={&a};dds_sample_info_t info{};int n=dds_take(ar,ptr,&info,1,1);if(n<0)throw std::runtime_error("arm read");if(!n)break;bool valid=info.valid_data&&a.protocol_version==1&&a.connected;for(int j=0;j<6;++j)valid=valid&&a.q_valid[j]&&a.dq_valid[j];if(valid&&(!have_seq||(a.source_id==arm_source&&a.sequence_number>arm_seq))){for(int j=0;j<6;++j){state.q[j+12]=a.q[j];state.dq[j+12]=a.dq[j];}arm_source=a.source_id;arm_seq=a.sequence_number;have_seq=true;state.arm_valid=true;arm_time=now;}}
   bool ready=state.leg_valid&&state.imu_valid&&state.arm_valid&&now-leg_time<std::chrono::milliseconds(100)&&now-arm_time<std::chrono::milliseconds(100);
   if(!ready){if(ticks>0||now>startup)throw std::runtime_error("stale simulation feedback");deadline=now+std::chrono::milliseconds(10);std::this_thread::sleep_until(deadline);continue;}
   bool standing=mode==Stand && stand_readiness.Update(state,sim_config.stand_pose,0,18,now);
   auto request_mode=[&](unsigned command){
    bool accepted=command==RequestStatus;
    if(command==RequestRl&&mode==Stand&&standing){enter(ToWbc,now);accepted=true;}
    else if((command==RequestHold||command==RequestLie)&&(mode==Wbc||mode==Braking||mode==ToWbc||mode==ReturnStand||(mode==Stand&&(command==RequestHold||standing)))){
     pending_lie=command==RequestLie;
     if(mode==Wbc){braking_duration=sim_config.brake_settle_seconds;for(int i=0;i<3;++i){double accel=i==2?teleop_config.max_yaw_accel:teleop_config.max_linear_accel;braking_duration=std::max(braking_duration,double(std::abs(user.velocity[i]))/accel+sim_config.brake_settle_seconds);}braking_started=now;mode=Braking;std::fprintf(stderr,"MODE %u %s\n",unsigned(mode),mode_name(mode));}
     else if(mode==Stand&&pending_lie)enter(ToLie,now);else if(mode==ToWbc)enter(ReturnStand,now);
     accepted=true;
    }
    else if(command==RequestStand&&mode==Lying){pending_lie=false;enter(ReturnStand,now);accepted=true;}
    return accepted;
   };
   if(gamepad){
    auto input=mapper->Update(gamepad->Poll());
    if(gamepad_was_connected && !input.connected){user.velocity.fill(0);if(mode==Wbc||mode==Braking||mode==ToWbc){pending_lie=false;enter(ReturnStand,now);}std::fprintf(stderr,"GAMEPAD disconnected\n");}
    gamepad_was_connected=input.connected;
    if(input.connected){
      unsigned command=input.mode==teleop::ModeRequest::Wbc?RequestRl:input.mode==teleop::ModeRequest::Hold?(mode==Stand?RequestLie:RequestHold):input.mode==teleop::ModeRequest::Stand?RequestStand:0;
      if(command)std::fprintf(stderr,"GAMEPAD request=%u accepted=%d\n",command,request_mode(command));
      if(mode==Wbc){
       if(input.gripper>0)gripper_goal=sim_config.gripper_open;else if(input.gripper<0)gripper_goal=sim_config.gripper_close;
       for(int i=0;i<3;++i){float rate=(i==2?teleop_config.max_yaw_accel:teleop_config.max_linear_accel)*config.dt;user.velocity[i]+=std::clamp(input.velocity[i]-user.velocity[i],-rate,rate);user.ee_pose[i]=std::clamp(user.ee_pose[i]+input.arm_rate[i]*config.dt,teleop_config.arm_min[i],teleop_config.arm_max[i]);}
       auto quat=teleop::UpdateOrientation(arm_rpy,input.arm_rpy_rate,teleop_config.arm_rpy_min,teleop_config.arm_rpy_max,config.dt);
       for(int i=0;i<4;++i)user.ee_pose[3+i]=quat[i];
      }else if(mode!=Braking)user.velocity.fill(0);
    }
   }
   for(int n=0;n<32;++n){go2_piper_dds_SimModeRequest req{};void* ptr[]={&req};dds_sample_info_t info{};int count=dds_take(mr,ptr,&info,1,1);if(count<0)throw std::runtime_error("mode request read");if(!count)break;
    if(!info.valid_data||req.protocol_version!=1||!req.client_id||!req.request_id)continue;
    auto cached=response_cache.find(req.client_id);
    if(cached!=response_cache.end() && req.request_id==cached->second.request_id) {dds_write(mw,&cached->second);continue;}
    if(cached!=response_cache.end() && req.request_id<cached->second.request_id) continue;
    if(cached==response_cache.end() && response_cache.size()>=64) continue;
    bool accepted=request_mode(req.command);
    if(req.command==RequestRl && !accepted) {
      float up=1-2*(state.quat_wxyz[1]*state.quat_wxyz[1]+state.quat_wxyz[2]*state.quat_wxyz[2]);
      float gyro=std::sqrt(state.gyro_body[0]*state.gyro_body[0]+state.gyro_body[1]*state.gyro_body[1]+state.gyro_body[2]*state.gyro_body[2]);
      std::fprintf(stderr,"RL rejected: mode=%u up_z=%.4f gyro=%.4f\n",unsigned(mode),up,gyro);
      for(int i=0;i<18;++i) std::fprintf(stderr,"joint %d q=%.4f stand=%.4f\n",i,state.q[i],sim_config.stand_pose[i]);
    }
    go2_piper_dds_SimModeResponse resp{};resp.protocol_version=1;resp.client_id=req.client_id;resp.request_id=req.request_id;resp.command=req.command;resp.state=mode;resp.accepted=accepted;resp.policy_ticks=policy_ticks;for(int k=0;k<3;++k)resp.task_velocity[k]=user.velocity[k];for(int k=0;k<7;++k)resp.task_ee_pose[k]=user.ee_pose[k];response_cache[req.client_id]=resp;if(dds_write(mw,&resp)<0)throw std::runtime_error("mode response write");
   }
   if(mode==Braking){for(int i=0;i<3;++i){float step=(i==2?teleop_config.max_yaw_accel:teleop_config.max_linear_accel)*config.dt;user.velocity[i]+=std::clamp(-user.velocity[i],-step,step);}if(std::chrono::duration<double>(now-braking_started).count()>=braking_duration)enter(ReturnStand,now);}
   go2_piper::JointVector target{};double elapsed=std::chrono::duration<double>(now-entry_time).count();
   if(mode==Stand) target=sim_config.stand_pose;
   else if(mode==Lying) target=sim_config.lie_pose;
   else if(mode==ToWbc || mode==ReturnStand || mode==ToLie){
    const auto& goal=mode==ToWbc?config.defaults:(mode==ToLie?sim_config.lie_pose:sim_config.stand_pose);
    target=go2_piper::SmoothPosture(entry,goal,elapsed,sim_config.transition_seconds);
    if(elapsed>sim_config.transition_timeout_seconds){
      float up=1-2*(state.quat_wxyz[1]*state.quat_wxyz[1]+state.quat_wxyz[2]*state.quat_wxyz[2]);
      float gyro=std::sqrt(state.gyro_body[0]*state.gyro_body[0]+state.gyro_body[1]*state.gyro_body[1]+state.gyro_body[2]*state.gyro_body[2]);
      std::fprintf(stderr,"transition timeout from mode %u, up_z=%.4f gyro=%.4f\n",unsigned(mode),up,gyro);
      for(int i=0;i<18;++i)std::fprintf(stderr,"joint %d q=%.4f goal=%.4f\n",i,state.q[i],goal[i]);
      enter(Fault,now);throw std::runtime_error("simulation posture transition timed out");
    }
    if(elapsed>=sim_config.transition_seconds && (mode==ReturnStand?stand_readiness:mode==ToWbc?wbc_readiness:readiness).Update(state,goal,0,18,now)){
     if(mode==ToWbc)enter(Wbc,now);else if(mode==ReturnStand&&pending_lie){pending_lie=false;enter(ToLie,now);}else if(mode==ReturnStand)enter(Stand,now);else enter(Lying,now);
     elapsed=0;
    }
   } else if(mode==Wbc||mode==Braking){++policy_ticks;auto obs=builder.Build(state,user,previous);auto result=go2_piper::ProcessAction(config,policy.Infer(obs));previous=result.clipped;target=go2_piper::SmoothPosture(entry,result.target,elapsed,sim_config.transition_seconds);}
   else throw std::runtime_error("simulation fault");
   go2_piper::JointVector kp{},kd{};
   if(mode==ToWbc){kp=stand_kp;kd=stand_kd;}
   else if(mode==ReturnStand||mode==ToLie){kp=go2_piper::SmoothPosture(entry_kp,stand_kp,elapsed,sim_config.transition_seconds);kd=go2_piper::SmoothPosture(entry_kd,stand_kd,elapsed,sim_config.transition_seconds);}
   else if(mode==Wbc||mode==Braking){kp=go2_piper::SmoothPosture(entry_kp,config.kp,elapsed,sim_config.transition_seconds);kd=go2_piper::SmoothPosture(entry_kd,config.kd,elapsed,sim_config.transition_seconds);}
   else {kp=stand_kp;kd=stand_kd;}
   last_kp=kp;last_kd=kd;last_target=target;
   gripper+=std::clamp(gripper_goal-gripper,-sim_config.gripper_speed*config.dt,sim_config.gripper_speed*config.dt);
   if(now>=next_log){float up=1-2*(state.quat_wxyz[1]*state.quat_wxyz[1]+state.quat_wxyz[2]*state.quat_wxyz[2]);
    if(have_root)std::fprintf(stderr,"[sim] mode=%-8s policy=%llu pos=(%+.3f,%+.3f,%+.3f) up=%.3f cmd_vel=(%+.3f,%+.3f,%+.3f) ee=(%+.3f,%+.3f,%+.3f)\n",mode_name(mode),static_cast<unsigned long long>(policy_ticks),root_xyz[0],root_xyz[1],root_xyz[2],up,user.velocity[0],user.velocity[1],user.velocity[2],user.ee_pose[0],user.ee_pose[1],user.ee_pose[2]);
    else std::fprintf(stderr,"[sim] mode=%-8s policy=%llu pos=unavailable up=%.3f cmd_vel=(%+.3f,%+.3f,%+.3f) ee=(%+.3f,%+.3f,%+.3f)\n",mode_name(mode),static_cast<unsigned long long>(policy_ticks),up,user.velocity[0],user.velocity[1],user.velocity[2],user.ee_pose[0],user.ee_pose[1],user.ee_pose[2]);if(have_fingers)std::fprintf(stderr,"[gripper] q=(%+.3f,%+.3f) target=(%+.3f,%+.3f) m\n",finger_position[0],finger_position[1],gripper,-gripper);next_log=now+std::chrono::milliseconds(500);}
   unitree_go::msg::dds_::LowCmd_ cmd;for(int i=0;i<12;++i){auto& m=cmd.motor_cmd()[i];m.mode(1);m.q(target[i]);m.dq(0);m.kp(kp[i]);m.kd(kd[i]);m.tau(0);}lw.write(cmd);
   go2_piper_dds_ArmCommand a{};a.protocol_version=1;a.session_id=static_cast<uint64_t>(getpid());a.sequence_number=ticks+1;a.requested_mode=1;a.enable_request=true;a.valid_for_ms=80;for(int i=0;i<6;++i){int j=i+12;a.q_des[i]=target[j];a.kp[i]=kp[j];a.kd[i]=kd[j];}if(dds_write(aw,&a)<0)throw std::runtime_error("arm command write");
   go2_piper_dds_SimGripperCommand g{};g.protocol_version=1;g.session_id=static_cast<uint64_t>(getpid());g.sequence_number=ticks+1;g.target[0]=gripper;g.target[1]=-gripper;g.valid_for_ms=80;if(dds_write(gw,&g)<0)throw std::runtime_error("gripper command write");
   ++ticks;deadline+=std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(config.dt));now=Clock::now();if(deadline<now)deadline=now;std::this_thread::sleep_until(deadline);
  }
  dds_delete(cp);std::printf("Completed %ld simulation ticks in mode %u\n",ticks,unsigned(mode));
 }catch(const std::exception& e){std::fprintf(stderr,"Simulation mode controller failed: %s\n",e.what());return 1;}
}
