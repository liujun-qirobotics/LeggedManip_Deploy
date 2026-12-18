#include <rclcpp/rclcpp.hpp>
#include <legged_wbc_interfaces/msg/manual_command.hpp>
#include <legged_wbc_interfaces/msg/wbc_status.hpp>
#include <legged_wbc_interfaces/srv/set_mode.hpp>
#include <std_msgs/msg/int8.hpp>
#include "teleop/xbox_input.hpp"
#include "teleop/command_mapper.hpp"
#include "teleop/orientation.hpp"
#include <algorithm>
#include <chrono>
#include <memory>
using namespace std::chrono_literals;
namespace msg=legged_wbc_interfaces::msg;
using SetMode=legged_wbc_interfaces::srv::SetMode;
class GamepadNode final:public rclcpp::Node {
 public:
 GamepadNode():Node("wbc_gamepad") {
  device_=declare_parameter<std::string>("device","/dev/input/js0");
  auto path=declare_parameter<std::string>("config","");
  ground_=declare_parameter<double>("ground_height",0.0);
  if(path.empty()||!std::isfinite(ground_))throw std::runtime_error("valid config and ground_height required");
  config_=teleop::MapperConfig::Load(path);layout_=teleop::XboxLayout::Load(path);mapper_=std::make_unique<teleop::CommandMapper>(config_);
  tasks_=create_publisher<msg::ManualCommand>("wbc/input/manual",1);
  status_sub_=create_subscription<msg::WbcStatus>("wbc/status",1,[this](msg::WbcStatus::ConstSharedPtr s){
   auto now=std::chrono::steady_clock::now();last_status_=now;
   mode_=s->mode;
  });
  client_=create_client<SetMode>("wbc/set_mode");
  timer_=create_wall_timer(20ms,[this]{Tick();});
 }
 private:
 void Tick(){
  auto now=std::chrono::steady_clock::now();
  if(!input_){if(now<next_retry_)return;next_retry_=now+2s;try{input_=std::make_unique<teleop::XboxInput>(device_,layout_);RCLCPP_INFO(get_logger(),"Gamepad connected: %s",device_.c_str());}catch(const std::exception&){RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),5000,"Waiting for gamepad %s",device_.c_str());return;}}
  auto in=mapper_->Update(input_->Poll());
  if(!in.connected){input_.reset();RCLCPP_WARN(get_logger(),"Gamepad disconnected; task stream stopped");return;}
  bool status_fresh=last_status_!=std::chrono::steady_clock::time_point{} && now-last_status_<500ms;
  if(in.mode!=teleop::ModeRequest::None && status_fresh && client_->service_is_ready()){
   auto req=std::make_shared<SetMode::Request>();
   if(in.mode==teleop::ModeRequest::Wbc)req->mode=SetMode::Request::WBC;
   else if(in.mode==teleop::ModeRequest::Hold)req->mode=mode_==msg::WbcStatus::HOLD?SetMode::Request::LIE:SetMode::Request::HOLD;
   else if(in.mode==teleop::ModeRequest::Stand)req->mode=SetMode::Request::STAND;
   if(req->mode)client_->async_send_request(req,[this](rclcpp::Client<SetMode>::SharedFuture f){auto r=f.get();RCLCPP_INFO(get_logger(),"mode request id=%lu queued=%d: %s",r->request_id,r->queued,r->reason.c_str());});
  }
  if(!status_fresh||mode_!=msg::WbcStatus::WBC)return;
  msg::ManualCommand command;command.header.stamp=get_clock()->now();
  command.base_velocity=in.velocity;command.arm_rate=in.arm_rate;command.arm_rpy_rate=in.arm_rpy_rate;command.gripper=in.gripper;
  command.active=in.gripper!=0;
  for(int i=0;i<3;++i)command.active=command.active||std::abs(in.velocity[i])>1e-5f||std::abs(in.arm_rate[i])>1e-5f||std::abs(in.arm_rpy_rate[i])>1e-5f;
  if(command.active||was_active_)tasks_->publish(command);
  was_active_=command.active;
 }
 std::string device_;double ground_{};teleop::MapperConfig config_;teleop::XboxLayout layout_;
 std::unique_ptr<teleop::XboxInput> input_;std::unique_ptr<teleop::CommandMapper> mapper_;
 uint8_t mode_{msg::WbcStatus::WAITING_FEEDBACK};bool was_active_{};
 std::chrono::steady_clock::time_point last_status_{},next_retry_{};
 rclcpp::Publisher<msg::ManualCommand>::SharedPtr tasks_;
 rclcpp::Subscription<msg::WbcStatus>::SharedPtr status_sub_;rclcpp::Client<SetMode>::SharedPtr client_;rclcpp::TimerBase::SharedPtr timer_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);try{rclcpp::spin(std::make_shared<GamepadNode>());}catch(const std::exception& e){RCLCPP_FATAL(rclcpp::get_logger("wbc_gamepad"),"%s",e.what());rclcpp::shutdown();return 1;}rclcpp::shutdown();return 0;}
