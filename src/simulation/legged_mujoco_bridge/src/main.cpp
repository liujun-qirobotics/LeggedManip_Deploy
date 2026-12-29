#include <mujoco/mujoco.h>
#include "viewer.hpp"
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/int8.hpp>
#include <legged_wbc_interfaces/msg/joint_command.hpp>
#include <legged_wbc_interfaces/msg/robot_state.hpp>
#include "go2_piper/joint_order.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <thread>
#include "navigation.hpp"
#include "wrist.hpp"
#include "finger_contacts.hpp"

using Clock = std::chrono::steady_clock;
using Command = legged_wbc_interfaces::msg::JointCommand;
using State = legged_wbc_interfaces::msg::RobotState;
using Fingers = sensor_msgs::msg::JointState;
using Pose = geometry_msgs::msg::PoseStamped;
using Request = std_msgs::msg::Int8;

struct Drive { int q, v, motor; };

Drive drive(const mjModel* m, const std::string& name) {
  int j = mj_name2id(m, mjOBJ_JOINT, name.c_str());
  if (j >= 0) {
    for (int i=0; i<m->nu; ++i)
      if (m->actuator_trntype[i] == mjTRN_JOINT && m->actuator_trnid[2*i] == j)
        return {m->jnt_qposadr[j], m->jnt_dofadr[j], i};
  }
  throw std::runtime_error("Missing joint or motor: "+name);
}

void run(rclcpp::Node& node) {
  const auto path = std::filesystem::absolute(node.declare_parameter<std::string>("scene", "simulator/mujoco/flat.xml"));
  const double timeout = node.declare_parameter("command_timeout", 1.);
  const double speed = node.declare_parameter("gripper_speed", .035);
  const double grip_kp = node.declare_parameter("gripper_kp", 225.);
  const double grip_kd = node.declare_parameter("gripper_kd", 5.6);
  if (!(grip_kp > 0 && grip_kd >= 0) || !std::isfinite(grip_kp + grip_kd))
    throw std::runtime_error("Invalid gripper gains");
  const int hz = node.declare_parameter("publish_hz", 50);
  char error[2048]{};
  std::unique_ptr<mjModel, decltype(&mj_deleteModel)> m(
      mj_loadXML(path.c_str(), nullptr, error, sizeof(error)), mj_deleteModel);
  if (!m) throw std::runtime_error(error);
  const double dt = m->opt.timestep;
  if (hz <= 0 || !(timeout>0 && speed>0 && dt>0) || !std::isfinite(timeout+speed+dt))
    throw std::runtime_error("Invalid simulation parameters");
  const int ratio = std::lround(1./(dt*hz));
  if (ratio < 1 || std::abs(dt*hz*ratio-1.) > 1e-6)
    throw std::runtime_error("Physics frequency must be divisible by publish_hz");
  int base = mj_name2id(m.get(), mjOBJ_BODY, "base_link");
  if (base < 0 || m->body_jntnum[base]!=1 || m->jnt_type[m->body_jntadr[base]]!=mjJNT_FREE)
    throw std::runtime_error("Expected floating base_link");
  const int root = m->body_jntadr[base];
  std::unique_ptr<mjData, decltype(&mj_deleteData)> d(mj_makeData(m.get()), mj_deleteData);
  if (!d) throw std::runtime_error("Cannot allocate MuJoCo state");
  State state;
  Command stand;
  Fingers fingers;
  fingers.name = {"finger_joint1","finger_joint2"};
  fingers.position.resize(2);
  fingers.velocity.resize(2);
  fingers.effort.resize(2);
  std::array<Drive,20> drives;
  constexpr double stance[] = {0.,.67,-1.3};
  for (int i=0; i<18; ++i) {
    state.joint_names[i] = go2_piper::kCanonicalJointNames[i];
    drives[i] = drive(m.get(), state.joint_names[i]);
    stand.position[i] = i<12 ? stance[i%3] : 0.;
    stand.kp[i] = i<12 ? (i%3==2 ? 75 : 60) : (i<15 ? 40 : 30);
    stand.kd[i] = i<12 ? 5 : 1;
    d->qpos[drives[i].q] = stand.position[i];
  }
  for (int i=0;i<2;++i) drives[18+i] = drive(m.get(), fingers.name[i]);
  mj_forward(m.get(), d.get());
  int walls = 0;
  for (int i=0; i<m->ngeom; ++i) walls += m->geom_group[i] == 4;
  RCLCPP_INFO(node.get_logger(), "Scene: %s | walls=%d | H toggles wall height", path.c_str(), walls);
  Viewer viewer;
  if (!node.declare_parameter("headless",false)) viewer.open(
      m.get(),node.declare_parameter<std::string>("viewport.mode","chase"),
      node.declare_parameter("viewport.distance",2.8),node.declare_parameter("viewport.elevation",-24.));

  auto states = node.create_publisher<State>("wbc/robot_state",1);
  auto poses = node.create_publisher<Pose>("sim/base_pose",1);
  auto grips = node.create_publisher<Fingers>("wbc/gripper_state",1);
  Command cmd = stand;
  double gap = 0, goal = 0;
  Clock::time_point last{};
  auto commands = node.create_subscription<Command>("wbc/joint_command",1,
    [&](Command::ConstSharedPtr msg) {
      if (msg->joint_names != state.joint_names) {
        RCLCPP_WARN(node.get_logger(),"Rejected unexpected joint order");
        return;
      }
      for (int i=0;i<18;++i)
        if (!std::isfinite(double(msg->position[i])+msg->velocity[i]+msg->kp[i]+msg->kd[i]+msg->effort_ff[i])
            || msg->kp[i]<0 || msg->kd[i]<0) return;
      cmd = *msg;
      last = Clock::now();
    });
  auto requests = node.create_subscription<Request>("wbc/gripper_request",1,
    [&](Request::ConstSharedPtr msg) {
      if (msg->data==1) goal=.04;
      if (msg->data==-1) goal=0;
    });
  Pose pose;
  pose.header.frame_id = "world";
  state.leg_valid = state.arm_valid = state.imu_valid = true;
  RCLCPP_INFO(node.get_logger(),"MUJOCO_READY version=%s physics=%.0f Hz state=%d Hz",mj_versionString(),1/dt,hz);
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node.get_node_base_interface());
  std::unique_ptr<Navigation> navigation;
  if (node.declare_parameter("navigation.enabled", true))
    navigation = std::make_unique<Navigation>(node, dt);
  std::unique_ptr<Wrist> wrist;
  if(node.declare_parameter("wrist_camera",false)) wrist=std::make_unique<Wrist>(node,m.get(),base);
  FingerContacts contacts(m.get());
  auto deadline = Clock::now();
  auto render_at = deadline;
  for (int64_t tick=0; rclcpp::ok() && (!viewer.window || !glfwWindowShouldClose(viewer.window)); ++tick) {
    executor.spin_some();
    if (last!=Clock::time_point{} && std::chrono::duration<double>(Clock::now()-last).count()>timeout)
      throw std::runtime_error("WBC command timeout");
    gap += std::clamp(goal-gap,-speed*dt,speed*dt);
    for (int i=0;i<20;++i) {
      auto [q,v,u] = drives[i];
      double effort = i<18 ? cmd.kp[i]*(cmd.position[i]-d->qpos[q])
          +cmd.kd[i]*(cmd.velocity[i]-d->qvel[v])+cmd.effort_ff[i]
          : grip_kp*((i==18 ? gap : -gap)-d->qpos[q])-grip_kd*d->qvel[v];
      d->ctrl[u] = std::clamp(effort,m->actuator_ctrlrange[2*u],m->actuator_ctrlrange[2*u+1]);
    }
    mj_step(m.get(),d.get());
    contacts.sample(m.get(),d.get(),node.get_logger(),goal);
    if (d->time < (tick+.5)*dt) throw std::runtime_error("MuJoCo state reset unexpectedly");
    if (navigation) navigation->sample(m.get(), d.get(), root);
    if ((tick+1)%ratio==0) {
      state.header.stamp = pose.header.stamp = fingers.header.stamp = node.now();
      for (int i=0;i<20;++i) {
        auto [q,v,u] = drives[i];
        if (i<18) {
          state.position[i]=d->qpos[q];
          state.velocity[i]=d->qvel[v];
          state.effort[i]=d->actuator_force[u];
        } else {
          fingers.position[i-18]=d->qpos[q];
          fingers.velocity[i-18]=d->qvel[v];
          fingers.effort[i-18]=d->actuator_force[u];
        }
      }
      const auto* p=d->qpos+m->jnt_qposadr[root];
      auto& pos=pose.pose.position;
      pos.x=p[0]; pos.y=p[1]; pos.z=p[2];
      auto& rot=pose.pose.orientation;
      rot.w=p[3]; rot.x=p[4]; rot.y=p[5]; rot.z=p[6];
      std::copy_n(p+3,4,state.base_quat_wxyz.begin());
      std::copy_n(d->qvel+m->jnt_dofadr[root]+3,3,state.base_angular_velocity.begin());
      states->publish(state);
      poses->publish(pose);
      if(wrist) wrist->sample(d.get(),pose.header.stamp,((tick+1)/ratio)%std::max(1,hz/10)==0);
      grips->publish(fingers);
    }
    if (viewer.window && Clock::now()>=render_at) {
      render_at=Clock::now()+std::chrono::milliseconds(33);
      viewer.draw(m.get(),d.get(),base);
    }
    deadline += std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(dt));
    const auto now = Clock::now();
    if (now-deadline>std::chrono::milliseconds(50)) {
      if (navigation) navigation->skip(std::chrono::duration_cast<std::chrono::nanoseconds>(now-deadline).count());
      deadline=now;
    }
    std::this_thread::sleep_until(deadline);
  }
}

int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  int result=0;
  try {
    rclcpp::Node node("mujoco_sim");
    run(node);
  } catch (const std::exception& e) {
    if (rclcpp::ok()) {
      RCLCPP_ERROR(rclcpp::get_logger("mujoco_sim"),"%s",e.what());
      result=1;
    }
  }
  rclcpp::shutdown();
  return result;
}
