#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
namespace teleop {
// Increment relative XYZ Euler commands within explicit simulation bounds.
// Output order is (w,x,y,z), matching the selected policy input.
inline std::array<float,4> UpdateOrientation(std::array<float,3>& rpy,
    const std::array<float,3>& rate, const std::array<float,3>& lower,
    const std::array<float,3>& upper, float dt) {
 if(!std::isfinite(dt)||dt<=0)throw std::runtime_error("invalid orientation timestep");
 for(int i=0;i<3;++i){
  if(!std::isfinite(rpy[i])||!std::isfinite(rate[i])||!std::isfinite(lower[i])||!std::isfinite(upper[i])||lower[i]>=upper[i])throw std::runtime_error("invalid orientation command");
  rpy[i]=std::clamp(rpy[i]+rate[i]*dt,lower[i],upper[i]);
 }
 float cr=std::cos(rpy[0]*.5f),sr=std::sin(rpy[0]*.5f);
 float cp=std::cos(rpy[1]*.5f),sp=std::sin(rpy[1]*.5f);
 float cy=std::cos(rpy[2]*.5f),sy=std::sin(rpy[2]*.5f);
 return {cr*cp*cy+sr*sp*sy,sr*cp*cy-cr*sp*sy,cr*sp*cy+sr*cp*sy,cr*cp*sy-sr*sp*cy};
}
}
