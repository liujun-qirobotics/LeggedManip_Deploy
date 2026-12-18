#include "teleop/command_mapper.hpp"
#include <algorithm>
#include <cmath>
#include <yaml-cpp/yaml.h>
#include <stdexcept>
#include <string>
namespace teleop {
MapperConfig MapperConfig::Load(const std::string& path){
 auto y=YAML::LoadFile(path); if(y["schema_version"].as<int>()!=1)throw std::runtime_error("unsupported teleop schema");
 MapperConfig c;auto n=y["simulation"];c.deadzone=n["deadzone"].as<float>();c.max_forward=n["max_forward"].as<float>();c.max_lateral=n["max_lateral"].as<float>();c.max_yaw=n["max_yaw"].as<float>();c.arm_xy_rate=n["arm_xy_rate"].as<float>();c.arm_z_rate=n["arm_z_rate"].as<float>();c.arm_layer_threshold=n["arm_layer_threshold"].as<float>();c.max_linear_accel=n["max_linear_accel"].as<float>();c.max_yaw_accel=n["max_yaw_accel"].as<float>();
 auto signs=n["axis_signs"];if(!signs.IsSequence()||signs.size()!=4)throw std::runtime_error("invalid axis signs");for(int i=0;i<4;++i){c.axis_signs[i]=signs[i].as<int>();if(c.axis_signs[i]!=1&&c.axis_signs[i]!=-1)throw std::runtime_error("invalid axis sign");}
 auto rrate=n["arm_rpy_rate"],rmin=n["arm_rpy_min"],rmax=n["arm_rpy_max"];
 if(!rrate.IsSequence()||rrate.size()!=3||!rmin.IsSequence()||rmin.size()!=3||!rmax.IsSequence()||rmax.size()!=3)throw std::runtime_error("invalid orientation settings");
 for(int i=0;i<3;++i){c.arm_rpy_rate[i]=rrate[i].as<float>();c.arm_rpy_min[i]=rmin[i].as<float>();c.arm_rpy_max[i]=rmax[i].as<float>();if(!std::isfinite(c.arm_rpy_rate[i])||c.arm_rpy_rate[i]<0||!std::isfinite(c.arm_rpy_min[i])||!std::isfinite(c.arm_rpy_max[i])||c.arm_rpy_min[i]>=c.arm_rpy_max[i])throw std::runtime_error("invalid orientation settings");}
 // Avoid Euler singularity and undefined equivalent representations.
 for(int i=0;i<3;++i)if(c.arm_rpy_min[i]>0||c.arm_rpy_max[i]<0)throw std::runtime_error("orientation bounds must include initial zero");
 if(c.arm_rpy_min[1]<=-1.5f||c.arm_rpy_max[1]>=1.5f)throw std::runtime_error("pitch bounds approach singularity");
 auto amin=n["arm_min"],amax=n["arm_max"];if(!amin.IsSequence()||amin.size()!=3||!amax.IsSequence()||amax.size()!=3)throw std::runtime_error("invalid arm bounds");
 for(int i=0;i<3;++i){c.arm_min[i]=amin[i].as<float>();c.arm_max[i]=amax[i].as<float>();if(!std::isfinite(c.arm_min[i])||!std::isfinite(c.arm_max[i])||c.arm_min[i]>=c.arm_max[i])throw std::runtime_error("invalid arm bounds");}
 float values[]={c.deadzone,c.max_forward,c.max_lateral,c.max_yaw,c.arm_xy_rate,c.arm_z_rate,c.arm_layer_threshold,c.max_linear_accel,c.max_yaw_accel};for(float v:values)if(!std::isfinite(v)||v<0)throw std::runtime_error("invalid teleop scale");
 if(c.deadzone>=1||c.arm_layer_threshold<=0||c.arm_layer_threshold>=1||c.max_linear_accel<=0||c.max_yaw_accel<=0)throw std::runtime_error("invalid teleop threshold");
 auto button=[](const std::string& s){if(s=="A")return Button::A;if(s=="B")return Button::B;if(s=="X")return Button::X;if(s=="Y")return Button::Y;if(s=="L1")return Button::L1;if(s=="R1")return Button::R1;throw std::runtime_error("unsupported mode button: "+s);};
 auto b=n["buttons"];c.modifier=button(b["modifier"].as<std::string>());c.mode_buttons={button(b["wbc"].as<std::string>()),button(b["hold"].as<std::string>()),button(b["stand"].as<std::string>())};
 for(size_t i=0;i<c.mode_buttons.size();++i){if(c.mode_buttons[i]==c.modifier)throw std::runtime_error("mode button equals modifier");for(size_t j=0;j<i;++j)if(c.mode_buttons[i]==c.mode_buttons[j])throw std::runtime_error("duplicate mode button");}
 return c;
}
MappedInput CommandMapper::Update(const RemoteState& s){
 MappedInput result; result.connected=s.connected;
 if(!s.connected){armed_=false;layer_=-1;wait_neutral_=true;previous_.fill(false);return result;}
 auto deadzone=[&](float x){if(!std::isfinite(x))return 0.f; x=std::clamp(x,-1.f,1.f);return std::abs(x)<config_.deadzone?0.f:x;};
 bool any=false;for(bool b:s.buttons)any=any||b;
 if(!armed_){if(!any&&s.l2<config_.arm_layer_threshold)armed_=true;return result;}
 bool l1=s.pressed(config_.modifier), layer=s.l2>=config_.arm_layer_threshold;result.arm_layer=layer;
 if(layer&&!s.pressed(Button::R1))result.gripper=int(s.pressed(Button::X))-int(s.pressed(Button::B));
 std::array<bool,3> chords{l1&&!layer&&s.pressed(config_.mode_buttons[0]),l1&&!layer&&s.pressed(config_.mode_buttons[1]),l1&&!layer&&s.pressed(config_.mode_buttons[2])};
 constexpr ModeRequest requests[]={ModeRequest::Wbc,ModeRequest::Hold,ModeRequest::Stand};
 for(size_t i=0;i<chords.size();++i)if(chords[i]&&!previous_[i]){result.mode=requests[i];break;}previous_=chords;
 result.velocity[0]=deadzone(s.ly)*config_.axis_signs[1]*config_.max_forward;result.velocity[1]=-deadzone(s.lx)*config_.axis_signs[0]*config_.max_lateral;
 int selected=layer?(s.pressed(Button::R1)?2:1):0;
 result.orientation_layer=selected==2;
 if(selected!=layer_){layer_=selected;wait_neutral_=true;}
 bool neutral=deadzone(s.rx)==0 && deadzone(s.ry)==0 && !s.pressed(Button::Up) && !s.pressed(Button::Down) && !s.pressed(Button::Left) && !s.pressed(Button::Right);
 if(wait_neutral_ && neutral)wait_neutral_=false;
 if(!wait_neutral_){
  if(selected==2){
   result.arm_rpy_rate[0]=(int(s.pressed(Button::Left))-int(s.pressed(Button::Right)))*config_.arm_rpy_rate[0];
   result.arm_rpy_rate[1]=deadzone(s.ry)*config_.axis_signs[3]*config_.arm_rpy_rate[1];
   result.arm_rpy_rate[2]=-deadzone(s.rx)*config_.axis_signs[2]*config_.arm_rpy_rate[2];
  }else if(selected==1){
   result.arm_rate[0]=deadzone(s.ry)*config_.axis_signs[3]*config_.arm_xy_rate;
   result.arm_rate[1]=-deadzone(s.rx)*config_.axis_signs[2]*config_.arm_xy_rate;
   result.arm_rate[2]=(int(s.pressed(Button::Up))-int(s.pressed(Button::Down)))*config_.arm_z_rate;
  }else result.velocity[2]=-deadzone(s.rx)*config_.axis_signs[2]*config_.max_yaw;
 }
 return result;
}
}
