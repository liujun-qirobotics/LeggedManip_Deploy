#pragma once
#include "go2_piper/types.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace go2_piper {
// Unitree SDK2 2.0.2 go2_stand_example.cpp _targetPos_2 and _targetPos_3.
// The arm stays at zero. These are simulation references, not hardware limits.
inline constexpr JointVector kExampleStand{0,.67f,-1.3f, 0,.67f,-1.3f, 0,.67f,-1.3f, 0,.67f,-1.3f, 0,0,0,0,0,0};
inline constexpr JointVector kExampleLie{-.35f,1.36f,-2.65f, .35f,1.36f,-2.65f, -.5f,1.36f,-2.65f, .5f,1.36f,-2.65f, 0,0,0,0,0,0};
inline JointVector SmoothPosture(const JointVector& from,const JointVector& to,double elapsed,double duration) {
 if(!std::isfinite(elapsed)||!std::isfinite(duration)||duration<=0) throw std::runtime_error("invalid posture transition time");
 double u=std::clamp(elapsed/duration,0.0,1.0); float blend=static_cast<float>(u*u*(3-2*u));
 JointVector q{}; for(int i=0;i<18;++i)q[i]=from[i]+blend*(to[i]-from[i]); return q;
}
}
