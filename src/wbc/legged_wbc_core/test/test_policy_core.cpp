#include "go2_piper/policy_core.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>
int main(int argc,char** argv) {
 if(argc!=2) return 1;
 auto c=go2_piper::PolicyConfig::Load(argv[1]); go2_piper::ObservationBuilder b(c);
 go2_piper::RobotState s; s.leg_valid=s.arm_valid=s.imu_valid=true;
 go2_piper::UserCommand u; u.velocity_valid=u.ee_pose_valid=true; u.ee_pose[3]=1;
 for(int i=0;i<18;++i) {s.q[i]=c.defaults[i]; s.dq[i]=float(i);}
 go2_piper::JointVector previous{};
 auto obs=b.Build(s,u,previous);
 if(obs[9]!=0||obs[17]!=-1||obs[18]!=0||std::abs(obs[125]-0.85f)>1e-6||obs[206]!=1) return 2;
 b.Build(s,u,previous); auto full=b.Build(s,u,previous);
 if(full[11]!=-1||full[14]!=-1||full[17]!=-1) return 3;
 go2_piper::PolicyRunner p(c); auto raw=p.Infer(obs); auto result=go2_piper::ProcessAction(c,raw);
 for(int i=0;i<18;++i) if(!std::isfinite(raw[i])||!std::isfinite(result.target[i])) return 4;
 previous[0]=std::numeric_limits<float>::quiet_NaN(); try { b.Build(s,u,previous); return 5; } catch(const std::exception&) {}
 b.Reset(); auto again=b.Build(s,u,{}); if(again!=obs) return 6;
 u.ee_pose[3]=0; try {b.Build(s,u,{}); return 7;} catch(const std::exception&) {}
}
