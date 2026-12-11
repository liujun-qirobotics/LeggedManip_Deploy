#include "teleop/unitree_input.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace teleop {
RemoteState DecodeUnitree(const unitree_go::msg::dds_::WirelessController_& m){
 RemoteState r;float a[]={m.lx(),m.ly(),m.rx(),m.ry()};for(float x:a)if(!std::isfinite(x)||x < -1.01f||x>1.01f)throw std::runtime_error("invalid Unitree joystick axis");
 r.lx=std::clamp(a[0],-1.f,1.f);r.ly=std::clamp(a[1],-1.f,1.f);r.rx=std::clamp(a[2],-1.f,1.f);r.ry=std::clamp(a[3],-1.f,1.f);
 for(std::size_t i=0;i<r.buttons.size();++i)r.buttons[i]=(m.keys()&(1u<<i))!=0;
 r.l2=r.pressed(Button::L2)?1.f:0.f;r.connected=true;return r;
}
}
