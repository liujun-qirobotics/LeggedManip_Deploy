#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/int8.hpp>
#include <legged_wbc_interfaces/msg/manual_command.hpp>
#include <legged_wbc_interfaces/msg/task_target.hpp>
#include <legged_wbc_interfaces/msg/wbc_status.hpp>
#include <legged_wbc_interfaces/msg/skill_target.hpp>
#include <legged_wbc_interfaces/msg/skill_gripper.hpp>
#include <legged_wbc_interfaces/msg/skill_interruption.hpp>
#include <legged_wbc_interfaces/srv/skill_session.hpp>
#include "teleop/command_mapper.hpp"
#include "teleop/orientation.hpp"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <random>
using namespace std::chrono_literals;
namespace msg=legged_wbc_interfaces::msg;
using Clock=std::chrono::steady_clock;
class Coordinator final : public rclcpp::Node {
 public:
 Coordinator():Node("wbc_command_coordinator") {
  auto path=declare_parameter<std::string>("config", "");
  ground_=declare_parameter<double>("ground_height",0.0);
  manual_timeout_=declare_parameter<double>("manual_timeout",0.20);
  release_delay_=declare_parameter<double>("release_delay",0.30);
  source_timeout_=declare_parameter<double>("source_timeout",0.20);
  status_timeout_=declare_parameter<double>("status_timeout",0.20);
  if(path.empty()||!std::isfinite(ground_)||!validTime(manual_timeout_)||!validTime(release_delay_)||!validTime(source_timeout_)||!validTime(status_timeout_)) throw std::runtime_error("invalid coordinator configuration");
  config_=teleop::MapperConfig::Load(path);
  spin_gain_=declare_parameter("navigation.spin_gain",1.);
  spin_floor_=declare_parameter("navigation.spin_min_yaw",0.);
  if(!std::isfinite(spin_gain_+spin_floor_)||spin_gain_<1||spin_floor_<0||spin_floor_>config_.max_yaw)
    throw std::runtime_error("invalid navigation spin compensation");
  out_=create_publisher<msg::TaskTarget>("wbc/task_target",1);
  pause_=create_publisher<std_msgs::msg::Bool>("wbc/manual_pause",1);
  grip_=create_publisher<std_msgs::msg::Int8>("wbc/gripper_request",1);
  interruption_=create_publisher<msg::SkillInterruption>("wbc/skill_interruption",rclcpp::QoS(10).reliable().transient_local());
  std::random_device random; session_prefix_=std::to_string(random())+"-"+std::to_string(random());
  session_service_=create_service<legged_wbc_interfaces::srv::SkillSession>("wbc/skill_session",[this](const std::shared_ptr<legged_wbc_interfaces::srv::SkillSession::Request> req,std::shared_ptr<legged_wbc_interfaces::srv::SkillSession::Response> res){
   using Request=legged_wbc_interfaces::srv::SkillSession::Request;
   if(req->operation==Request::START){
    if(!freshWbc()||manualPaused()){res->reason="WBC not ready or manual takeover active";return;}
    if(!session_id_.empty()){res->reason="another skill session is active";return;}
    session_id_=session_prefix_+"-"+std::to_string(++session_serial_);skill_time_={};resetNavigation();res->accepted=true;res->session_id=session_id_;res->reason="started";
   }else if(req->operation==Request::END){
    if(session_id_.empty()||req->session_id!=session_id_){res->reason="session is not active";return;}
    res->accepted=true;res->session_id=session_id_;res->reason="ended";session_id_.clear();skill_time_={};
   }else res->reason="unknown operation";
  });
  status_sub_=create_subscription<msg::WbcStatus>("wbc/status",1,[this](msg::WbcStatus::ConstSharedPtr s){
   status_=*s;status_time_=Clock::now();
   if(s->mode!=msg::WbcStatus::WBC){interruptSkill(msg::SkillInterruption::WBC_INACTIVE);initialized_=false;skill_time_={};resetNavigation();manual_time_={};manual_seen_={};manual_active_=false;}
  });
  manual_sub_=create_subscription<msg::ManualCommand>("wbc/input/manual",1,[this](msg::ManualCommand::ConstSharedPtr m){
   if(!freshWbc()||!validManual(*m))return;
   auto now=Clock::now();manual_=*m;manual_time_=now;
   if(m->active){if(!manual_active_){interruptSkill(msg::SkillInterruption::MANUAL_TAKEOVER);syncFromStatus();}manual_active_=true;manual_seen_=now;skill_time_={};resetNavigation();if(m->gripper && m->gripper!=last_grip_){std_msgs::msg::Int8 g;g.data=m->gripper;grip_->publish(g);}last_grip_=m->gripper;}
   else {manual_active_=false;manual_.base_velocity.fill(0);last_grip_=0;}
  });
  nav_sub_=create_subscription<geometry_msgs::msg::Twist>("wbc/input/navigation",1,[this](geometry_msgs::msg::Twist::ConstSharedPtr m){
   if(!freshWbc()||manualPaused()||!session_id_.empty())return;
   if(!std::isfinite(m->linear.x)||!std::isfinite(m->linear.y)||!std::isfinite(m->angular.z))return;
   if(age(nav_time_)>=source_timeout_)resetNavigation();
   double yaw=m->angular.z;
   // Only boost in-place turns. Preserve exact stops and reject numerical noise.
   if(std::hypot(m->linear.x,m->linear.y)<.03 && (spin_gain_>1. || spin_floor_>0.)){
    const double speed=std::abs(yaw);
    if(speed<.01) yaw=0.;
    else yaw=std::copysign(std::max(spin_floor_,std::min(speed*spin_gain_,std::max(speed,.60))),yaw);
   }
   nav_={static_cast<float>(std::clamp(m->linear.x,-double(config_.max_forward),double(config_.max_forward))),static_cast<float>(std::clamp(m->linear.y,-double(config_.max_lateral),double(config_.max_lateral))),static_cast<float>(std::clamp(yaw,-double(config_.max_yaw),double(config_.max_yaw)))};nav_time_=Clock::now();
  });
  skill_sub_=create_subscription<msg::SkillTarget>("wbc/input/skill",1,[this](msg::SkillTarget::ConstSharedPtr m){
   if(!freshWbc()||manualPaused()||session_id_.empty()||m->session_id!=session_id_||!validTarget(m->target))return;
   skill_=m->target;skill_time_=Clock::now();
  });
  skill_grip_sub_=create_subscription<msg::SkillGripper>("wbc/input/skill_gripper",1,[this](msg::SkillGripper::ConstSharedPtr m){
   if(!freshWbc()||manualPaused()||session_id_.empty()||m->session_id!=session_id_||age(skill_time_)>=source_timeout_||(m->command!=1&&m->command!=-1))return;
   std_msgs::msg::Int8 g;g.data=m->command;grip_->publish(g);
  });
  timer_=create_wall_timer(kPeriod,[this]{tick();});
 }
 private:
 static constexpr auto kPeriod=20ms;
 static bool validTime(double v){return std::isfinite(v)&&v>0;}
 static double age(Clock::time_point t){return t==Clock::time_point{}?1e9:std::chrono::duration<double>(Clock::now()-t).count();}
 bool freshWbc()const{return age(status_time_)<status_timeout_&&status_.mode==msg::WbcStatus::WBC&&status_.feedback_fresh&&status_.command_valid;}
 bool manualPaused()const{return age(manual_seen_)<release_delay_||(manual_active_&&age(manual_time_)<manual_timeout_);}
 void interruptSkill(uint8_t reason){
  if(session_id_.empty())return;
  msg::SkillInterruption event;event.header.stamp=get_clock()->now();event.session_id=session_id_;event.reason=reason;
  session_id_.clear();skill_time_={};interruption_->publish(event);
 }
 bool validManual(const msg::ManualCommand& m)const{
  for(int i=0;i<3;++i)if(!std::isfinite(m.base_velocity[i])||!std::isfinite(m.arm_rate[i])||!std::isfinite(m.arm_rpy_rate[i])||std::abs(m.arm_rate[i])>config_.arm_xy_rate+config_.arm_z_rate+0.01||std::abs(m.arm_rpy_rate[i])>config_.arm_rpy_rate[i]+0.01)return false;
  return m.gripper>=-1&&m.gripper<=1;
 }
 bool validTarget(const msg::TaskTarget& m)const{
  for(float x:m.base_velocity)if(!std::isfinite(x))return false;
  double n=0;for(int i=0;i<7;++i){if(!std::isfinite(m.ee_pose[i]))return false;if(i>=3)n+=double(m.ee_pose[i])*m.ee_pose[i];}
  return n>.98&&n<1.02;
 }
 void syncFromStatus(){
  if(!freshWbc())return;
  target_.ee_pose=status_.applied_ee_pose;
  auto q=target_.ee_pose;float w=q[3],x=q[4],y=q[5],z=q[6];
  rpy_[0]=std::atan2(2*(w*x+y*z),1-2*(x*x+y*y));
  rpy_[1]=std::asin(std::clamp(2*(w*y-z*x),-1.f,1.f));
  rpy_[2]=std::atan2(2*(w*z+x*y),1-2*(y*y+z*z));initialized_=true;
 }
 // Do not snap an existing target that lies outside a configured manual range.
 static float boundedStep(float current,float delta,float lo,float hi){
  if(current<lo)return std::min(lo,current+std::max(0.f,delta));
  if(current>hi)return std::max(hi,current+std::min(0.f,delta));
  return std::clamp(current+delta,lo,hi);
 }
 void resetNavigation(){
  nav_time_={};
  nav_output_.fill(0.f);
 }
 // Never extend a stop or keep driving in the old direction after a reversal.
 static float rampAxis(float previous,float requested,float step){
  if(requested==0.f || previous*requested<0.f)return 0.f;
  return std::copysign(std::min(std::abs(requested),std::abs(previous)+step),requested);
 }
 void tick(){
  if(manual_active_&&age(manual_time_)>=manual_timeout_){manual_active_=false;last_grip_=0;}
  bool paused=manualPaused();std_msgs::msg::Bool p;p.data=paused;pause_->publish(p);
  if(!freshWbc()){resetNavigation();interruptSkill(msg::SkillInterruption::WBC_INACTIVE);initialized_=false;return;}
  if(!initialized_)syncFromStatus();
  target_.base_velocity.fill(0);
  if(paused){
   if(manual_active_&&age(manual_time_)<manual_timeout_){
    target_.base_velocity={std::clamp(manual_.base_velocity[0],-config_.max_forward,config_.max_forward),std::clamp(manual_.base_velocity[1],-config_.max_lateral,config_.max_lateral),std::clamp(manual_.base_velocity[2],-config_.max_yaw,config_.max_yaw)};
    bool rotate=false;
    for(int i=0;i<3;++i){float offset=i==2?ground_:0;target_.ee_pose[i]=boundedStep(target_.ee_pose[i],manual_.arm_rate[i]*.02f,config_.arm_min[i]+offset,config_.arm_max[i]+offset);rotate|=std::abs(manual_.arm_rpy_rate[i])>1e-5f;}
    if(rotate){for(int i=0;i<3;++i)rpy_[i]=boundedStep(rpy_[i],manual_.arm_rpy_rate[i]*.02f,config_.arm_rpy_min[i],config_.arm_rpy_max[i]);std::array<float,3> zero{};auto q=teleop::UpdateOrientation(rpy_,zero,{-3.2f,-3.2f,-3.2f},{3.2f,3.2f,3.2f},.02f);for(int i=0;i<4;++i)target_.ee_pose[i+3]=q[i];}
   }
  } else if(age(skill_time_)<source_timeout_){target_=skill_;target_.base_velocity[0]=std::clamp(target_.base_velocity[0],-config_.max_forward,config_.max_forward);target_.base_velocity[1]=std::clamp(target_.base_velocity[1],-config_.max_lateral,config_.max_lateral);target_.base_velocity[2]=std::clamp(target_.base_velocity[2],-config_.max_yaw,config_.max_yaw);}
  else if(age(nav_time_)<source_timeout_){
   constexpr float period=std::chrono::duration<float>(kPeriod).count();
   for(size_t i=0;i<nav_.size();++i){
    const bool spin=i==2 && std::hypot(nav_[0],nav_[1])<.03f;
    const float accel=i==2?config_.max_yaw_accel*(spin?spin_gain_:1.):config_.max_linear_accel;
    nav_output_[i]=rampAxis(nav_output_[i],nav_[i],accel*period);
   }
   target_.base_velocity=nav_output_;
  }else resetNavigation();
  target_.header.stamp=get_clock()->now();out_->publish(target_);
 }
 teleop::MapperConfig config_;double spin_gain_,spin_floor_,ground_,manual_timeout_,release_delay_,source_timeout_,status_timeout_;
 msg::WbcStatus status_;msg::ManualCommand manual_;msg::TaskTarget skill_,target_;std::array<float,3> rpy_{},nav_{},nav_output_{};
 Clock::time_point status_time_{},manual_time_{},manual_seen_{},nav_time_{},skill_time_{};bool initialized_{},manual_active_{};int last_grip_{};
 std::string session_id_,session_prefix_;uint64_t session_serial_{};
 rclcpp::Publisher<msg::TaskTarget>::SharedPtr out_;rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pause_;rclcpp::Publisher<std_msgs::msg::Int8>::SharedPtr grip_;
 rclcpp::Publisher<msg::SkillInterruption>::SharedPtr interruption_;rclcpp::Service<legged_wbc_interfaces::srv::SkillSession>::SharedPtr session_service_;
 rclcpp::Subscription<msg::WbcStatus>::SharedPtr status_sub_;rclcpp::Subscription<msg::ManualCommand>::SharedPtr manual_sub_;rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr nav_sub_;rclcpp::Subscription<msg::SkillTarget>::SharedPtr skill_sub_;rclcpp::Subscription<msg::SkillGripper>::SharedPtr skill_grip_sub_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<Coordinator>());}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("wbc_command_coordinator"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
