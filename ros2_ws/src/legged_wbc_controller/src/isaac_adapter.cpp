#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <std_msgs/msg/float32_multi_array.hpp>
#include <legged_wbc_interfaces/msg/robot_state.hpp>
#include <legged_wbc_interfaces/msg/joint_command.hpp>
#include "go2_piper/joint_order.hpp"
#include <algorithm>
#include <chrono>
#include <unordered_map>
using Clock=std::chrono::steady_clock;
class IsaacAdapter final : public rclcpp::Node {
 public:
 IsaacAdapter():Node("isaac_wbc_adapter") {
  state_pub_=create_publisher<legged_wbc_interfaces::msg::RobotState>("wbc/robot_state",1);
  command_pub_=create_publisher<std_msgs::msg::Float32MultiArray>("isaac/joint_command",1);
  imu_sub_=create_subscription<sensor_msgs::msg::Imu>("isaac/imu",1,[this](sensor_msgs::msg::Imu::ConstSharedPtr m){imu_=*m;imu_at_=Clock::now();have_imu_=true;});
  joints_sub_=create_subscription<sensor_msgs::msg::JointState>("isaac/joint_states",1,[this](sensor_msgs::msg::JointState::ConstSharedPtr m){
   if(!have_imu_||Clock::now()-imu_at_>std::chrono::milliseconds(100)||m->name.size()!=m->position.size()||m->name.size()!=m->velocity.size())return;
   std::unordered_map<std::string,size_t> indices;for(size_t i=0;i<m->name.size();++i)if(!indices.emplace(m->name[i],i).second)return;
   legged_wbc_interfaces::msg::RobotState s;s.header=m->header;
   for(size_t i=0;i<18;++i){auto it=indices.find(go2_piper::kCanonicalJointNames[i]);if(it==indices.end()){RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"missing canonical joint %s",go2_piper::kCanonicalJointNames[i]);return;}auto j=it->second;s.joint_names[i]=it->first;s.position[i]=m->position[j];s.velocity[i]=m->velocity[j];if(m->effort.size()==m->name.size())s.effort[i]=m->effort[j];}
   s.base_quat_wxyz={float(imu_.orientation.w),float(imu_.orientation.x),float(imu_.orientation.y),float(imu_.orientation.z)};
   s.base_angular_velocity={float(imu_.angular_velocity.x),float(imu_.angular_velocity.y),float(imu_.angular_velocity.z)};
   s.leg_valid=s.arm_valid=s.imu_valid=true;state_pub_->publish(s);
  });
  command_sub_=create_subscription<legged_wbc_interfaces::msg::JointCommand>("wbc/joint_command",1,[this](legged_wbc_interfaces::msg::JointCommand::ConstSharedPtr m){
   for(size_t i=0;i<18;++i)if(m->joint_names[i]!=go2_piper::kCanonicalJointNames[i])return;
   std_msgs::msg::Float32MultiArray out;out.data.reserve(90);for(const auto* a:{&m->position,&m->velocity,&m->kp,&m->kd,&m->effort_ff})out.data.insert(out.data.end(),a->begin(),a->end());command_pub_->publish(out);
  });
 }
 private:
 sensor_msgs::msg::Imu imu_;Clock::time_point imu_at_{};bool have_imu_{};
 rclcpp::Publisher<legged_wbc_interfaces::msg::RobotState>::SharedPtr state_pub_;
 rclcpp::Publisher<std_msgs::msg::Float32MultiArray>::SharedPtr command_pub_;
 rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
 rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joints_sub_;
 rclcpp::Subscription<legged_wbc_interfaces::msg::JointCommand>::SharedPtr command_sub_;
};
int main(int argc,char** argv){rclcpp::init(argc,argv);rclcpp::spin(std::make_shared<IsaacAdapter>());rclcpp::shutdown();}
