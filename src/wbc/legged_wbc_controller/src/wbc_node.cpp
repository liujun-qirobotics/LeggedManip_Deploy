#include <rclcpp/rclcpp.hpp>
#include <legged_wbc_interfaces/msg/robot_state.hpp>
#include <legged_wbc_interfaces/msg/task_target.hpp>
#include <legged_wbc_interfaces/msg/joint_command.hpp>
#include <legged_wbc_interfaces/msg/wbc_status.hpp>
#include <legged_wbc_interfaces/srv/set_mode.hpp>
#include "go2_piper/joint_order.hpp"
#include "go2_piper/wbc_controller.hpp"
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>

using namespace std::chrono_literals;
using go2_piper::WbcMode;
using go2_piper::WbcRequest;
using Clock = std::chrono::steady_clock;
namespace msg = legged_wbc_interfaces::msg;
using SetMode = legged_wbc_interfaces::srv::SetMode;

class WbcNode final : public rclcpp::Node {
 public:
 WbcNode():Node("wbc_controller") {
  auto path=declare_parameter<std::string>("policy_config", "");
  feedback_timeout_=declare_parameter<double>("feedback_timeout", 0.1);
  task_timeout_=declare_parameter<double>("task_timeout", 0.25);
  if(path.empty()||!std::isfinite(feedback_timeout_)||feedback_timeout_<=0||!std::isfinite(task_timeout_)||task_timeout_<=0)
   throw std::runtime_error("policy_config and positive finite feedback_timeout/task_timeout are required");
  auto policy=go2_piper::PolicyConfig::Load(path);
  ground_height_=declare_parameter<double>("ground_height", 0.0);
  if(!std::isfinite(ground_height_))throw std::runtime_error("ground_height must be finite");
  core_=std::make_unique<go2_piper::WbcController>(policy,settings_);
  task_.velocity_valid=task_.ee_pose_valid=true;
  task_.ee_pose=settings_.initial_ee_pose;
  command_pub_=create_publisher<msg::JointCommand>("wbc/joint_command",rclcpp::QoS(1).reliable());
  status_pub_=create_publisher<msg::WbcStatus>("wbc/status",rclcpp::QoS(1).reliable());
  state_sub_=create_subscription<msg::RobotState>("wbc/robot_state",rclcpp::QoS(1).reliable(),[this](msg::RobotState::ConstSharedPtr m){
   bool names_ok=true;for(size_t i=0;i<18;++i)names_ok=names_ok&&m->joint_names[i]==go2_piper::kCanonicalJointNames[i];
   state_.q=m->position;state_.dq=m->velocity;state_.tau=m->effort;state_.quat_wxyz=m->base_quat_wxyz;state_.gyro_body=m->base_angular_velocity;
   state_.leg_valid=m->leg_valid&&names_ok;state_.arm_valid=m->arm_valid&&names_ok;state_.imu_valid=m->imu_valid;
   last_feedback_=Clock::now();have_feedback_=true;
   if(!names_ok)RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"Invalid canonical joint name/order in robot_state");
  });
  task_sub_=create_subscription<msg::TaskTarget>("wbc/task_target",rclcpp::QoS(1).reliable(),[this](msg::TaskTarget::ConstSharedPtr m){
   if(mode_!=WbcMode::Wbc)return;
   task_.velocity=m->base_velocity;task_.ee_pose=m->ee_pose;task_.ee_pose[2]-=static_cast<float>(ground_height_);last_task_=Clock::now();have_task_=true;
  });
  service_=create_service<SetMode>("wbc/set_mode",[this](const std::shared_ptr<SetMode::Request> req,std::shared_ptr<SetMode::Response> res){
   WbcRequest request=WbcRequest::None;
   switch(req->mode){case SetMode::Request::WBC:request=WbcRequest::Wbc;break;case SetMode::Request::HOLD:request=WbcRequest::Hold;break;case SetMode::Request::LIE:request=WbcRequest::Lie;break;case SetMode::Request::STAND:request=WbcRequest::Stand;break;default:res->reason="unknown mode";return;}
   auto now=Clock::now();
   if(fault_||mode_==WbcMode::Fault){res->reason="controller fault; restart node";return;}
   if(!have_feedback_||std::chrono::duration<double>(now-last_feedback_).count()>feedback_timeout_){res->reason="no fresh feedback";return;}
   if(pending_){res->reason="another request is pending";return;}
   res->queued=true;res->request_id=++next_request_id_;res->reason="queued; check wbc/status for result";pending_=Pending{request,res->request_id};
  });
  timer_=create_wall_timer(std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(policy.dt)),[this]{Tick();});
  RCLCPP_INFO(get_logger(),"WBC node ready; period %.3f s, waiting for robot state",policy.dt);
 }
 private:
 struct Pending{WbcRequest request;uint64_t id;};
 void Tick(){
  auto now=Clock::now();msg::WbcStatus status;status.header.stamp=get_clock()->now();
  bool fresh=have_feedback_&&std::chrono::duration<double>(now-last_feedback_).count()<=feedback_timeout_;
  status.feedback_fresh=fresh;
  if(!have_feedback_&&!fault_){status.mode=msg::WbcStatus::WAITING_FEEDBACK;PublishStatus(status);return;}
  if(!fresh)state_.leg_valid=state_.arm_valid=state_.imu_valid=false;
  if(!have_task_||std::chrono::duration<double>(now-last_task_).count()>task_timeout_)task_.velocity.fill(0);
  WbcRequest request=WbcRequest::None;uint64_t request_id=0;
  if(pending_){request=pending_->request;request_id=pending_->id;pending_.reset();}
  try {
   if(!fault_){
    auto prev=mode_;auto output=core_->Step(state_,task_,request,now);mode_=output.mode;
    if(prev!=WbcMode::Fault && mode_==WbcMode::Fault){
     float max_error=0;for(size_t i=0;i<18;++i)max_error=std::max(max_error,std::abs(state_.q[i]-settings_.stand_pose[i]));
     float up=1-2*(state_.quat_wxyz[1]*state_.quat_wxyz[1]+state_.quat_wxyz[2]*state_.quat_wxyz[2]);
     float omega=std::sqrt(state_.gyro_body[0]*state_.gyro_body[0]+state_.gyro_body[1]*state_.gyro_body[1]+state_.gyro_body[2]*state_.gyro_body[2]);
     RCLCPP_ERROR(get_logger(),"WBC fault: previous_mode=%u feedback_fresh=%d leg_valid=%d arm_valid=%d imu_valid=%d stand_max_error=%.3f up_z=%.3f gyro=%.3f",static_cast<unsigned>(prev),fresh,state_.leg_valid,state_.arm_valid,state_.imu_valid,max_error,up,omega);
    }
    if(request_id){last_request_id_=request_id;last_request_accepted_=output.request_accepted;}
    if(prev!=WbcMode::Wbc&&mode_==WbcMode::Wbc){task_.velocity.fill(0);task_.ee_pose=settings_.initial_ee_pose;have_task_=false;}
    status.mode=static_cast<uint8_t>(mode_);status.command_valid=output.command_valid;status.applied_base_velocity=output.task.velocity;status.applied_ee_pose=output.task.ee_pose;status.applied_ee_pose[2]+=static_cast<float>(ground_height_);
    if(output.command_valid){msg::JointCommand cmd;cmd.header.stamp=status.header.stamp;for(size_t i=0;i<18;++i)cmd.joint_names[i]=go2_piper::kCanonicalJointNames[i];cmd.position=output.command.q_des;cmd.velocity=output.command.dq_des;cmd.kp=output.command.kp;cmd.kd=output.command.kd;cmd.effort_ff=output.command.tau_ff;command_pub_->publish(cmd);}
   } else status.mode=msg::WbcStatus::FAULT;
  } catch(const std::exception& e) {fault_=true;status.mode=msg::WbcStatus::FAULT;if(request_id){last_request_id_=request_id;last_request_accepted_=false;}RCLCPP_ERROR(get_logger(),"WBC control error: %s",e.what());}
  PublishStatus(status);
 }
 void PublishStatus(msg::WbcStatus& s){s.last_request_id=last_request_id_;s.last_request_accepted=last_request_accepted_;status_pub_->publish(s);}
 std::unique_ptr<go2_piper::WbcController> core_;
 go2_piper::WbcSettings settings_;go2_piper::RobotState state_;go2_piper::UserCommand task_;WbcMode mode_{WbcMode::Hold};
 Clock::time_point last_feedback_{},last_task_{};double feedback_timeout_{},task_timeout_{},ground_height_{};
 bool have_feedback_{false},have_task_{false},fault_{false};std::optional<Pending> pending_;uint64_t next_request_id_{0},last_request_id_{0};bool last_request_accepted_{false};
 rclcpp::Publisher<msg::JointCommand>::SharedPtr command_pub_;rclcpp::Publisher<msg::WbcStatus>::SharedPtr status_pub_;
 rclcpp::Subscription<msg::RobotState>::SharedPtr state_sub_;rclcpp::Subscription<msg::TaskTarget>::SharedPtr task_sub_;
 rclcpp::Service<SetMode>::SharedPtr service_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<WbcNode>());}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("wbc_controller"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
