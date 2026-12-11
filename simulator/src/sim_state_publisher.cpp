#include "go2_piper/mujoco_state_source.hpp"
#include "go2_piper/sim_pd.hpp"
#include "go2_piper/sim_postures.hpp"
#include "go2_piper/sample_guard.hpp"
#include "ArmState.h"
#include "ArmCommand.h"
#include "SimVisualization.h"
#include "SimGripperCommand.h"
#include "simulation/config.hpp"
#include <dds/dds.hpp>
#include <dds/dds.h>
#include <unitree/idl/go2/LowState_.hpp>
#include <unitree/idl/go2/LowCmd_.hpp>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <memory>
#include <optional>
#include <thread>
#include <unistd.h>

int main(int argc, char** argv) {
  if (argc < 3 || argc > 9) { std::fprintf(stderr, "Usage: %s MODEL.xml STEPS [--accept-sim-commands] [--initial-stand] [--visualization] [--origin] [--sim-config YAML]\n", argv[0]); return 2; }
  bool accept_commands=false, initial_stand=false, visualization=false, origin=false;
  std::string sim_config_path;
  for(int i=3;i<argc;++i) {
    if(std::string(argv[i])=="--accept-sim-commands") accept_commands=true;
    else if(std::string(argv[i])=="--initial-stand") initial_stand=true;
    else if(std::string(argv[i])=="--visualization") visualization=true;
    else if(std::string(argv[i])=="--origin") origin=true;
    else if(std::string(argv[i])=="--sim-config" && i+1<argc) sim_config_path=argv[++i];
    else { std::fprintf(stderr,"Unknown argument\n"); return 2; }
  }
  if(initial_stand && !accept_commands) {std::fprintf(stderr,"--initial-stand requires --accept-sim-commands\n");return 2;}
  char* end = nullptr; long steps = std::strtol(argv[2], &end, 10);
  if (*argv[2] == '\0' || *end != '\0' || steps < 1 || steps > 1000000) { std::fprintf(stderr, "STEPS must be in [1,1000000]\n"); return 2; }
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> model(mj_loadXML(argv[1], nullptr, error, sizeof(error)), mj_deleteModel);
  if (!model) { std::fprintf(stderr, "Model load failed: %s\n", error); return 1; }
  std::unique_ptr<mjData, decltype(&mj_deleteData)> data(mj_makeData(model.get()), mj_deleteData);
  if (!data) return 1;
  try {
    auto settings=sim_config_path.empty()?simulation::Config{}:simulation::Config::Load(sim_config_path);
    auto map = go2_piper::ResolveSimAddresses(model.get());
    if(!sim_config_path.empty())for(int i=0;i<18;++i){int j=mj_name2id(model.get(),mjOBJ_JOINT,go2_piper::kCanonicalJointNames[i]);if(model->jnt_limited[j]){double lo=model->jnt_range[2*j],hi=model->jnt_range[2*j+1];if(settings.stand_pose[i]<lo||settings.stand_pose[i]>hi||settings.lie_pose[i]<lo||settings.lie_pose[i]>hi)throw std::runtime_error(std::string("configured posture exceeds joint range: ")+go2_piper::kCanonicalJointNames[i]);}}
    std::array<int,18> motors{};
    int finger_joint[2]={mj_name2id(model.get(),mjOBJ_JOINT,"finger_joint1"),mj_name2id(model.get(),mjOBJ_JOINT,"finger_joint2")};
    int finger_actuator[2]={mj_name2id(model.get(),mjOBJ_ACTUATOR,"finger1"),mj_name2id(model.get(),mjOBJ_ACTUATOR,"finger2")};
    bool fingers=finger_joint[0]>=0&&finger_joint[1]>=0&&finger_actuator[0]>=0&&finger_actuator[1]>=0;
    if(fingers)for(int i=0;i<2;++i)if(model->jnt_type[finger_joint[i]]!=mjJNT_SLIDE||model->actuator_trnid[2*finger_actuator[i]]!=finger_joint[i])throw std::runtime_error("invalid finger joint or actuator");
    if (accept_commands) motors = go2_piper::ResolveSimActuators(model.get());
    model->opt.timestep = settings.timestep;
    int root_qpos=-1;
    if(initial_stand || visualization) {
      int base=mj_name2id(model.get(),mjOBJ_BODY,"base_link");
      if(base<0 || model->body_jntnum[base]!=1) throw std::runtime_error("initial stand/viewer requires base_link free joint");
      int root=model->body_jntadr[base];
      if(model->jnt_type[root]!=mjJNT_FREE) throw std::runtime_error("initial stand/viewer requires free root");
      root_qpos=model->jnt_qposadr[root];
    }
    if(initial_stand) {
      for(int i=0;i<18;++i) data->qpos[map.qpos[i]]=settings.stand_pose[i];
      // Height comes from the selected WBC training snapshot; simulation only.
      data->qpos[root_qpos+2]=0.35;
      if(settings.override_base){for(int i=0;i<3;++i)data->qpos[root_qpos+i]=settings.base_position[i];for(int i=0;i<4;++i)data->qpos[root_qpos+3+i]=settings.base_quaternion[i];}
      else if(origin){data->qpos[root_qpos]=data->qpos[root_qpos+1]=0;data->qpos[root_qpos+3]=1;for(int i=4;i<7;++i)data->qpos[root_qpos+i]=0;}
    }
    mj_forward(model.get(), data.get());
    // Override caller configuration to prevent accidental discovery on robot networks.
    const char* xml = "<CycloneDDS><Domain><General><Interfaces><NetworkInterface name='lo'/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address='127.0.0.1'/></Peers></Discovery></Domain></CycloneDDS>";
    if (setenv("CYCLONEDDS_URI", xml, 1) != 0) throw std::runtime_error("Cannot isolate DDS configuration");
    dds::domain::DomainParticipant participant(1);
    dds::topic::Topic<unitree_go::msg::dds_::LowState_> leg_topic(participant, "rt/lowstate");
    dds::pub::Publisher publisher(participant);
    dds::pub::DataWriter<unitree_go::msg::dds_::LowState_> leg_writer(publisher, leg_topic);
    dds_entity_t arm_participant = dds_create_participant(1, nullptr, nullptr);
    if (arm_participant < 0) throw std::runtime_error("Cannot create arm DDS participant");
    auto arm_topic = dds_create_topic(arm_participant, &go2_piper_dds_ArmState_desc, "go2_piper/raw/arm_state", nullptr, nullptr);
    auto arm_writer = arm_topic < 0 ? arm_topic : dds_create_writer(arm_participant, arm_topic, nullptr, nullptr);
    if (arm_writer < 0) { dds_delete(arm_participant); throw std::runtime_error("Cannot create arm state writer"); }
    dds_entity_t viz_writer=-1;
    if(visualization) {
      auto topic=dds_create_topic(arm_participant,&go2_piper_dds_SimVisualization_desc,"go2_piper/sim/visualization",nullptr,nullptr);
      auto qos=dds_create_qos(); if(!qos) throw std::runtime_error("visualization QoS allocation failed");
      dds_qset_reliability(qos,DDS_RELIABILITY_BEST_EFFORT,0);dds_qset_history(qos,DDS_HISTORY_KEEP_LAST,1);
      viz_writer=topic<0?topic:dds_create_writer(arm_participant,topic,qos,nullptr);dds_delete_qos(qos);
      if(viz_writer<0)throw std::runtime_error("visualization writer creation failed");
    }
    dds::sub::Subscriber sub(participant);
    std::optional<dds::sub::DataReader<unitree_go::msg::dds_::LowCmd_>> leg_reader;
    std::optional<dds::topic::Topic<unitree_go::msg::dds_::LowCmd_>> cmd_topic;
    dds_entity_t arm_reader = -1;
    dds_entity_t gripper_reader = -1;
    if (accept_commands) {
      cmd_topic.emplace(participant,"rt/lowcmd");
      leg_reader.emplace(sub,*cmd_topic);
      auto topic = dds_create_topic(arm_participant, &go2_piper_dds_ArmCommand_desc, "go2_piper/raw/arm_command", nullptr, nullptr);
      arm_reader = topic < 0 ? topic : dds_create_reader(arm_participant,topic,nullptr,nullptr);
      if (arm_reader < 0) throw std::runtime_error("Cannot create simulation arm command reader");
      auto gt=dds_create_topic(arm_participant,&go2_piper_dds_SimGripperCommand_desc,"go2_piper/sim/gripper_command",nullptr,nullptr);
      gripper_reader=gt<0?gt:dds_create_reader(arm_participant,gt,nullptr,nullptr);if(gripper_reader<0)throw std::runtime_error("Cannot create gripper reader");
    }
    go2_piper::RobotCommand command; std::array<bool,18> enabled{};
    auto leg_time = std::chrono::steady_clock::time_point{};
    auto arm_expiry = std::chrono::steady_clock::time_point{};
    go2_piper::SampleGuard arm_guard; bool arm_session_set = false;
    go2_piper::SampleGuard gripper_guard;bool gripper_session_set=false;float finger_goal[2]{};auto gripper_expiry=std::chrono::steady_clock::time_point{};
    auto deadline = std::chrono::steady_clock::now();
    auto startup_timeout=deadline+std::chrono::seconds(10);
    bool physics_started=!initial_stand;
    for (long tick = 0; tick < steps; ++tick) {
      unitree_go::msg::dds_::LowState_ leg;
      go2_piper_dds_ArmState arm{}; arm.protocol_version = 1; arm.source_id = static_cast<uint64_t>(getpid()); arm.sequence_number = tick; arm.connected = true;
      arm.sample_time_ns = static_cast<uint64_t>(data->time * 1e9); arm.clock_type = 1; // simulation time
      for (int i = 0; i < 18; ++i) {
        float q = static_cast<float>(data->qpos[map.qpos[i]]), dq = static_cast<float>(data->qvel[map.qvel[i]]);
        if (!std::isfinite(q) || !std::isfinite(dq)) throw std::runtime_error("Non-finite MuJoCo joint state");
        float tau = static_cast<float>(data->qfrc_actuator[map.qvel[i]]);
        if (!std::isfinite(tau)) throw std::runtime_error("Non-finite MuJoCo actuator torque");
        if (i < 12) { leg.motor_state()[i].q(q); leg.motor_state()[i].dq(dq); leg.motor_state()[i].tau_est(tau); }
        else { arm.q[i-12] = q; arm.dq[i-12] = dq; arm.tau[i-12] = tau; arm.q_valid[i-12] = arm.dq_valid[i-12] = arm.tau_valid[i-12] = true; }
      }
      for (int i = 0; i < 4; ++i) {
        float value = static_cast<float>(data->sensordata[map.imu_quat+i]);
        if (!std::isfinite(value)) throw std::runtime_error("Non-finite MuJoCo IMU quaternion");
        leg.imu_state().quaternion()[i] = value;
      }
      for (int i = 0; i < 3; ++i) {
        float value = static_cast<float>(data->sensordata[map.imu_gyro+i]);
        if (!std::isfinite(value)) throw std::runtime_error("Non-finite MuJoCo IMU gyro");
        leg.imu_state().gyroscope()[i] = value;
      }
      if(visualization && tick%4==0) {
        go2_piper_dds_SimVisualization v{};v.protocol_version=1;v.source_id=static_cast<uint64_t>(getpid());v.sequence_number=tick;v.simulation_time=data->time;
        for(int i=0;i<7;++i)v.root_pose[i]=data->qpos[root_qpos+i];
        for(int i=0;i<18;++i)v.joint_position[i]=static_cast<float>(data->qpos[map.qpos[i]]);
        v.fingers_valid=fingers;if(fingers)for(int i=0;i<2;++i)v.finger_position[i]=static_cast<float>(data->qpos[model->jnt_qposadr[finger_joint[i]]]);
        if(dds_write(viz_writer,&v)<0)throw std::runtime_error("visualization state publication failed");
      }
      leg.tick(static_cast<uint32_t>(tick)); leg_writer.write(leg);
      if (dds_write(arm_writer, &arm) < 0) throw std::runtime_error("Arm state publication failed");
      if (accept_commands) {
        auto now = std::chrono::steady_clock::now();
        for (const auto& sample : leg_reader->take()) if (sample.info().valid()) {
          const auto& msg = sample.data(); bool valid = true;
          for (int i=0;i<12;++i) { const auto& m=msg.motor_cmd()[i];
            valid = valid && m.mode()==1 && go2_piper::ValidSimCommand(m.q(),m.dq(),m.kp(),m.kd(),m.tau()); }
          if (valid) { for(int i=0;i<12;++i) {const auto& m=msg.motor_cmd()[i]; command.q_des[i]=m.q(); command.dq_des[i]=m.dq(); command.kp[i]=m.kp(); command.kd[i]=m.kd(); command.tau_ff[i]=m.tau();} leg_time=now; }
        }
        go2_piper_dds_ArmCommand arm_cmd{}; void* buffer[]={&arm_cmd}; dds_sample_info_t info{};
        for (int n=0;n<32;++n) {
          int result=dds_take(arm_reader,buffer,&info,1,1); if(result<0) throw std::runtime_error("Arm command read failed"); if(result==0) break;
          bool valid=info.valid_data && arm_cmd.protocol_version==1 && arm_cmd.session_id!=0 && arm_cmd.requested_mode==1 && arm_cmd.enable_request && arm_cmd.valid_for_ms>0 && arm_cmd.valid_for_ms<=100;
          for(int i=0;i<6;++i) valid=valid && go2_piper::ValidSimCommand(arm_cmd.q_des[i],arm_cmd.dq_des[i],arm_cmd.kp[i],arm_cmd.kd[i],arm_cmd.tau_ff[i]);
          if(valid) {
            if(!arm_session_set) { arm_guard.Reset(arm_cmd.session_id); arm_session_set=true; }
            if(arm_guard.Accept(arm_cmd.session_id,arm_cmd.sequence_number,now)) {
              for(int i=0;i<6;++i) {int j=i+12; command.q_des[j]=arm_cmd.q_des[i]; command.dq_des[j]=arm_cmd.dq_des[i]; command.kp[j]=arm_cmd.kp[i]; command.kd[j]=arm_cmd.kd[i]; command.tau_ff[j]=arm_cmd.tau_ff[i];}
              arm_expiry=now+std::chrono::milliseconds(arm_cmd.valid_for_ms);
            }
          }
        }
        for(int i=0;i<12;++i) enabled[i]=(leg_time!=std::chrono::steady_clock::time_point{} && now-leg_time<std::chrono::milliseconds(50));
        for(int i=12;i<18;++i) enabled[i]=(now<arm_expiry);
        go2_piper::ApplySimPd(data.get(),map,motors,command,enabled);
        if(fingers){for(int n=0;n<32;++n){go2_piper_dds_SimGripperCommand g{};void* gp[]={&g};dds_sample_info_t gi{};int count=dds_take(gripper_reader,gp,&gi,1,1);if(count<0)throw std::runtime_error("gripper read failed");if(!count)break;
          bool valid=gi.valid_data&&g.protocol_version==1&&g.session_id&&g.valid_for_ms>0&&g.valid_for_ms<=100&&std::isfinite(g.target[0])&&std::isfinite(g.target[1])&&g.target[0]>=settings.gripper_close-.0001f&&g.target[0]<=settings.gripper_open+.0001f&&std::abs(g.target[0]+g.target[1])<.0001f;
          if(valid){if(!gripper_session_set){gripper_guard.Reset(g.session_id);gripper_session_set=true;}if(gripper_guard.Accept(g.session_id,g.sequence_number,now)){for(int i=0;i<2;++i)finger_goal[i]=g.target[i];gripper_expiry=now+std::chrono::milliseconds(g.valid_for_ms);}}}
         for(int i=0;i<2;++i){int j=finger_joint[i],a=finger_actuator[i];double force=now<gripper_expiry?settings.gripper_kp*(finger_goal[i]-data->qpos[model->jnt_qposadr[j]])-settings.gripper_kd*data->qvel[model->jnt_dofadr[j]]:0;double bound=settings.gripper_max_effort;data->ctrl[a]=std::clamp(force,-bound,bound);}}
      }
      if(initial_stand && !physics_started) {
        if(leg_time!=std::chrono::steady_clock::time_point{} && std::chrono::steady_clock::now()<arm_expiry) physics_started=true;
        else if(std::chrono::steady_clock::now()>startup_timeout) throw std::runtime_error("initial stand timed out waiting for simulation controller");
      }
      if(physics_started) mj_step(model.get(), data.get());
      deadline += std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(settings.timestep)); std::this_thread::sleep_until(deadline);
    }
    dds_delete(arm_participant);
    std::printf("Published %ld simulation steps (dt=%.6f s), simulation command mode %s.\n", steps, settings.timestep, accept_commands ? "enabled" : "disabled");
  } catch (const std::exception& e) { std::fprintf(stderr, "Simulation failed: %s\n", e.what()); return 1; }
}
