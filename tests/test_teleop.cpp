#include "teleop/xbox_input.hpp"
#include "teleop/unitree_input.hpp"
#include "teleop/command_mapper.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
int main(int argc,char** argv){
 if(argc!=2)return 1; auto config=teleop::MapperConfig::Load(argv[1]);teleop::XboxDecoder xbox;
 auto axis=[&](int n,int v){js_event e{};e.type=JS_EVENT_AXIS;e.number=n;e.value=v;xbox.Apply(e);};
 auto button=[&](int n,int v){js_event e{};e.type=JS_EVENT_BUTTON;e.number=n;e.value=v;xbox.Apply(e);};
 axis(0,16384);axis(1,-32767);axis(3,8192);axis(4,-16384);axis(2,-32767);button(4,1);button(3,1);
 auto custom=teleop::XboxLayout::Load(argv[1]);std::swap(custom.lx,custom.rx);teleop::XboxDecoder swapped(custom);js_event custom_event{};custom_event.type=JS_EVENT_AXIS;custom_event.number=custom.lx;custom_event.value=16384;swapped.Apply(custom_event);if(swapped.state().lx<.49f||swapped.state().rx!=0)return 13;
 custom.center[0]=1000;custom.minimum[0]=-1000;custom.maximum[0]=3000;teleop::XboxDecoder calibrated(custom);custom_event.number=custom.lx;custom_event.value=1000;calibrated.Apply(custom_event);if(calibrated.state().lx!=0)return 14;custom_event.value=2000;calibrated.Apply(custom_event);if(std::abs(calibrated.state().lx-.5f)>1e-6)return 15;
 auto xs=xbox.state();unitree_go::msg::dds_::WirelessController_ u;u.lx(xs.lx);u.ly(xs.ly);u.rx(xs.rx);u.ry(xs.ry);u.keys((1u<<1)|(1u<<11));auto us=teleop::DecodeUnitree(u);
 if(std::abs(xs.ly-1)>1e-5||xs.buttons!=us.buttons||xs.lx!=us.lx||xs.ry!=us.ry)return 2;
 teleop::CommandMapper m(config); if(m.Update(xs).mode!=teleop::ModeRequest::None)return 3;
 button(3,0);button(4,0);axis(3,0);axis(4,0);m.Update(xbox.state());m.Update(xbox.state());button(4,1);button(3,1);axis(3,8192);
 auto out=m.Update(xbox.state());if(out.mode!=teleop::ModeRequest::Wbc||std::abs(out.velocity[0]-1.f)>1e-5||std::abs(out.velocity[1]+.3f)>1e-4||std::abs(out.velocity[2]+.25f)>1e-4)return 4;
 teleop::CommandMapper limits(config);teleop::RemoteState neutral;neutral.connected=true;limits.Update(neutral);limits.Update(neutral);neutral.ly=-1;neutral.lx=-1;neutral.rx=-1;auto reverse=limits.Update(neutral);if(std::abs(reverse.velocity[0]+1.f)>1e-5||std::abs(reverse.velocity[1]-.6f)>1e-5||std::abs(reverse.velocity[2]-1.f)>1e-5)return 19;
 if(m.Update(xbox.state()).mode!=teleop::ModeRequest::None)return 5;
 button(3,0);button(4,0);m.Update(xbox.state());button(4,1);button(0,1);if(m.Update(xbox.state()).mode!=teleop::ModeRequest::Hold)return 16;if(m.Update(xbox.state()).mode!=teleop::ModeRequest::None)return 17;button(0,0);button(4,0);m.Update(xbox.state());button(4,1);button(0,1);if(m.Update(xbox.state()).mode!=teleop::ModeRequest::Hold)return 18;button(0,0);
 button(4,0);button(3,0);axis(2,32767);out=m.Update(xbox.state());if(out.arm_rate[0]!=0||out.arm_rate[1]!=0)return 11;
 button(2,1);if(m.Update(xbox.state()).gripper!=1)return 20;button(1,1);if(m.Update(xbox.state()).gripper!=0)return 21;button(2,0);if(m.Update(xbox.state()).gripper!=-1)return 22;button(5,1);if(m.Update(xbox.state()).gripper!=0)return 23;button(5,0);button(1,0);
 axis(3,0);axis(4,0);m.Update(xbox.state());axis(3,8192);axis(4,-16384);axis(7,-32767);out=m.Update(xbox.state());
 if(!out.arm_layer||out.velocity[2]!=0||out.arm_rate[0]<=0||out.arm_rate[1]>=0||out.arm_rate[2]<=0)return 6;
 button(5,1);out=m.Update(xbox.state());if(out.arm_rpy_rate[0]!=0||out.arm_rpy_rate[1]!=0||out.arm_rpy_rate[2]!=0)return 12;
 axis(3,0);axis(4,0);axis(7,0);m.Update(xbox.state());axis(3,8192);axis(4,-16384);axis(6,-32767);out=m.Update(xbox.state());
 if(!out.orientation_layer||out.arm_rate[0]!=0||out.arm_rate[1]!=0||out.arm_rate[2]!=0||out.arm_rpy_rate[0]<=0||out.arm_rpy_rate[1]<=0||out.arm_rpy_rate[2]>=0)return 9;
 button(5,0);out=m.Update(xbox.state());if(out.orientation_layer||out.arm_rpy_rate[0]!=0||out.arm_rpy_rate[1]!=0||out.arm_rpy_rate[2]!=0)return 10;
 xbox.Reset();out=m.Update(xbox.state());if(out.connected||out.mode!=teleop::ModeRequest::None||out.velocity[0]!=0)return 7;
 u.lx(std::numeric_limits<float>::quiet_NaN());try{teleop::DecodeUnitree(u);return 8;}catch(const std::exception&){}
}
