#include "simulation/config.hpp"
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <filesystem>
#include <stdexcept>
namespace simulation {
namespace {
template <typename T,size_t N> void read_array(const YAML::Node& n,std::array<T,N>& out,const char* name) {
 if(!n.IsSequence()||n.size()!=N)throw std::runtime_error(std::string("invalid ")+name);
 for(size_t i=0;i<N;++i){out[i]=n[i].as<T>();if(!std::isfinite(out[i]))throw std::runtime_error(std::string("non-finite ")+name);}
}
void positive(double x,const char* name){if(!std::isfinite(x)||x<=0)throw std::runtime_error(std::string("invalid ")+name);}
}
Config Config::Load(const std::string& path){
 auto root=YAML::LoadFile(path);if(root["schema_version"].as<int>()!=1)throw std::runtime_error("unsupported simulation config schema");Config c;
 auto scene=root["scene"].as<std::string>();if(scene.empty())throw std::runtime_error("empty scene path");auto p=std::filesystem::path(scene);if(p.is_relative())p=std::filesystem::absolute(std::filesystem::path(path)).parent_path()/p;c.scene=std::filesystem::absolute(p).lexically_normal().string();
 auto s=root["simulation"],t=root["controller"],g=root["gripper"];
 c.timestep=s["timestep"].as<double>();positive(c.timestep,"timestep");if(c.timestep>.02)throw std::runtime_error("timestep exceeds controller period");
 c.max_steps=s["max_steps"].as<long>();c.max_ticks=t["max_ticks"].as<long>();if(c.max_steps<1||c.max_steps>1000000||c.max_ticks<1||c.max_ticks>100000)throw std::runtime_error("step/tick limit outside supported range");c.viewer=s["viewer"].as<bool>();
 read_array(s["initial_base_position"],c.base_position,"initial_base_position");read_array(s["initial_base_quaternion"],c.base_quaternion,"initial_base_quaternion");c.override_base=true;
 read_array(t["initial_ee_pose"],c.initial_ee_pose,"initial_ee_pose");
 read_array(t["stand_pose"],c.stand_pose,"stand_pose");read_array(t["lie_pose"],c.lie_pose,"lie_pose");
 auto norm=[](auto const& q,size_t begin){double n=0;for(size_t i=begin;i<q.size();++i)n+=double(q[i])*q[i];return n;};
 if(std::abs(norm(c.base_quaternion,0)-1)>.001||std::abs(norm(c.initial_ee_pose,3)-1)>.001)throw std::runtime_error("quaternions must be normalized wxyz");
 c.transition_seconds=t["transition_seconds"].as<double>();c.transition_timeout_seconds=t["transition_timeout_seconds"].as<double>();positive(c.transition_seconds,"transition_seconds");if(!std::isfinite(c.transition_timeout_seconds)||c.transition_timeout_seconds<=c.transition_seconds)throw std::runtime_error("transition timeout must exceed transition duration");
 c.stand_leg_kp=t["stand_leg_kp"].as<float>();c.stand_leg_kd=t["stand_leg_kd"].as<float>();positive(c.stand_leg_kp,"stand_leg_kp");positive(c.stand_leg_kd,"stand_leg_kd");
 c.brake_settle_seconds=t["brake_settle_seconds"].as<double>();positive(c.brake_settle_seconds,"brake_settle_seconds");auto r=t["readiness"];
 c.joint_tolerance=r["joint_tolerance"].as<float>();c.stand_abduction_tolerance=r["stand_abduction_tolerance"].as<float>();c.wbc_calf_tolerance=r["wbc_calf_tolerance"].as<float>();c.minimum_up_z=r["minimum_up_z"].as<float>();c.max_angular_speed=r["max_angular_speed"].as<float>();c.stable_seconds=r["stable_seconds"].as<double>();
 positive(c.joint_tolerance,"joint_tolerance");positive(c.stand_abduction_tolerance,"stand_abduction_tolerance");positive(c.wbc_calf_tolerance,"wbc_calf_tolerance");positive(c.max_angular_speed,"max_angular_speed");positive(c.stable_seconds,"stable_seconds");if(!std::isfinite(c.minimum_up_z)||c.minimum_up_z<0||c.minimum_up_z>1)throw std::runtime_error("minimum_up_z must be in [0,1]");
 if(c.transition_seconds+c.stable_seconds>=c.transition_timeout_seconds)throw std::runtime_error("transition timeout must allow transition and stability intervals");
 c.gripper_open=g["open"].as<float>();c.gripper_close=g["close"].as<float>();c.gripper_speed=g["speed"].as<float>();c.gripper_kp=g["kp"].as<float>();c.gripper_kd=g["kd"].as<float>();c.gripper_max_effort=g["max_effort"].as<float>();
 if(!std::isfinite(c.gripper_open)||!std::isfinite(c.gripper_close)||c.gripper_open<=c.gripper_close||c.gripper_open<0||c.gripper_close>0||c.gripper_open>.042f||c.gripper_close<-.007f)throw std::runtime_error("gripper targets outside model joint range or do not include initial zero");positive(c.gripper_speed,"gripper speed");positive(c.gripper_kp,"gripper kp");positive(c.gripper_kd,"gripper kd");positive(c.gripper_max_effort,"gripper max_effort");
 return c;
}
}
