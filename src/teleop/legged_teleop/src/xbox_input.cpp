#include "teleop/xbox_input.hpp"
#include <algorithm>
#include <cerrno>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <yaml-cpp/yaml.h>
#include <array>
#include <unistd.h>
namespace teleop {
XboxLayout XboxLayout::Load(const std::string& path) {
 auto y=YAML::LoadFile(path);if(y["schema_version"].as<int>()!=1)throw std::runtime_error("unsupported teleop schema");
 auto axes=y["xbox"]["axes"],buttons=y["xbox"]["buttons"];XboxLayout r;
 r.lx=axes["lx"].as<int>();r.ly=axes["ly"].as<int>();r.rx=axes["rx"].as<int>();r.ry=axes["ry"].as<int>();r.lt=axes["lt"].as<int>();r.rt=axes["rt"].as<int>();r.dpad_x=axes["dpad_x"].as<int>();r.dpad_y=axes["dpad_y"].as<int>();
 r.a=buttons["a"].as<int>();r.b=buttons["b"].as<int>();r.x=buttons["x"].as<int>();r.y=buttons["y"].as<int>();r.l1=buttons["l1"].as<int>();r.r1=buttons["r1"].as<int>();r.select=buttons["select"].as<int>();r.start=buttons["start"].as<int>();
 auto validate=[](std::array<int,8> v){for(size_t i=0;i<v.size();++i){if(v[i]<0||v[i]>255)throw std::runtime_error("invalid Xbox input index");for(size_t j=0;j<i;++j)if(v[i]==v[j])throw std::runtime_error("duplicate Xbox input index");}};
 validate({r.lx,r.ly,r.lt,r.rx,r.ry,r.rt,r.dpad_x,r.dpad_y});validate({r.a,r.b,r.x,r.y,r.l1,r.r1,r.select,r.start});
 auto calibration=y["xbox"]["calibration"];
 auto read=[](const YAML::Node& n, auto& out){if(!n.IsSequence()||n.size()!=out.size())throw std::runtime_error("invalid joystick calibration array");for(size_t i=0;i<out.size();++i){out[i]=n[i].as<int>();if(out[i]<-32768||out[i]>32767)throw std::runtime_error("joystick calibration outside raw range");}};
 read(calibration["stick_center"],r.center);read(calibration["stick_min"],r.minimum);read(calibration["stick_max"],r.maximum);read(calibration["trigger_min"],r.trigger_min);read(calibration["trigger_max"],r.trigger_max);
 for(int i=0;i<4;++i)if(r.minimum[i]>=r.center[i]||r.center[i]>=r.maximum[i])throw std::runtime_error("invalid joystick center or range");
 for(int i=0;i<2;++i)if(r.trigger_min[i]>=r.trigger_max[i])throw std::runtime_error("invalid trigger range");
 return r;
}
void XboxDecoder::Reset() noexcept {state_=RemoteState{};}
void XboxDecoder::Apply(const js_event& e) noexcept {
 state_.connected=true;const unsigned type=e.type&~JS_EVENT_INIT;
 auto axis=[](short v){return std::clamp(static_cast<float>(v)/32767.f,-1.f,1.f);};
 auto stick=[&](int i){float d=float(e.value)-layout_.center[i];float span=d>=0?float(layout_.maximum[i]-layout_.center[i]):float(layout_.center[i]-layout_.minimum[i]);return std::clamp(d/span,-1.f,1.f);};
 auto trigger=[&](int i){return std::clamp(float(e.value-layout_.trigger_min[i])/float(layout_.trigger_max[i]-layout_.trigger_min[i]),0.f,1.f);};
 auto set=[&](Button b,bool value){state_.buttons[static_cast<size_t>(b)]=value;};
 if(type==JS_EVENT_BUTTON){
  const std::array<int,8> ids{layout_.a,layout_.b,layout_.x,layout_.y,layout_.l1,layout_.r1,layout_.select,layout_.start};
  const std::array<Button,8> map{Button::A,Button::B,Button::X,Button::Y,Button::L1,Button::R1,Button::Select,Button::Start};
  for(size_t i=0;i<ids.size();++i)if(e.number==ids[i])set(map[i],e.value!=0);
 }else if(type==JS_EVENT_AXIS){float x=axis(e.value);
  if(e.number==layout_.lx)state_.lx=stick(0);
  else if(e.number==layout_.ly)state_.ly=-stick(1);
  else if(e.number==layout_.lt){state_.l2=trigger(0);set(Button::L2,state_.l2>0.6f);}
  else if(e.number==layout_.rx)state_.rx=stick(2);
  else if(e.number==layout_.ry)state_.ry=-stick(3);
  else if(e.number==layout_.rt)set(Button::R2,trigger(1)>0.6f);
  else if(e.number==layout_.dpad_x){set(Button::Left,x<-.5f);set(Button::Right,x>.5f);}
  else if(e.number==layout_.dpad_y){set(Button::Up,x<-.5f);set(Button::Down,x>.5f);}
 }
}
XboxInput::XboxInput(const std::string& path,XboxLayout layout):decoder_(layout){fd_=open(path.c_str(),O_RDONLY|O_NONBLOCK|O_CLOEXEC);if(fd_<0)throw std::runtime_error("cannot open Xbox gamepad: "+path);}
XboxInput::~XboxInput(){if(fd_>=0)close(fd_);}
RemoteState XboxInput::Poll(){
 if(fd_<0)return {};
 pollfd p{fd_,static_cast<short>(POLLIN|POLLERR|POLLHUP),0};int status=poll(&p,1,0);
 if(status<0&&errno!=EINTR) {close(fd_);fd_=-1;decoder_.Reset();return {};}
 if(status>0&&(p.revents&(POLLERR|POLLHUP|POLLNVAL))){close(fd_);fd_=-1;decoder_.Reset();return {};}
 js_event e{};for(int i=0;i<256;++i){ssize_t n=read(fd_,&e,sizeof(e));if(n==sizeof(e)){decoder_.Apply(e);continue;}if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK||errno==EINTR))break;close(fd_);fd_=-1;decoder_.Reset();break;}
 auto state=decoder_.state();state.connected=fd_>=0;return state;
}
}
