#include "go2_piper/sim_pd.hpp"
#include <cmath>
#include <memory>
int main(int argc,char** argv) {
 if(argc!=2) return 1; char err[1024]{};
 std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[1],nullptr,err,sizeof(err)),mj_deleteModel); if(!m) return 2;
 std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m.get()),mj_deleteData); if(!d) return 3;
 auto addr=go2_piper::ResolveSimAddresses(m.get()); auto motors=go2_piper::ResolveSimActuators(m.get()); go2_piper::RobotCommand cmd; std::array<bool,18> enabled{};
 for(int active=0;active<18;++active) {
  enabled.fill(false); enabled[active]=true; d->qpos[addr.qpos[active]]=0.1; d->qvel[addr.qvel[active]]=0.2;
  cmd.q_des[active]=0.5; cmd.dq_des[active]=0; cmd.kp[active]=10; cmd.kd[active]=2; cmd.tau_ff[active]=0.3;
  go2_piper::ApplySimPd(d.get(),addr,motors,cmd,enabled);
  for(int i=0;i<18;++i) {double expected=i==active?3.9:0; if(std::abs(d->ctrl[motors[i]]-expected)>1e-5) return 4;}
 }
 // With one command enabled at a time, verify the corresponding hinge actually moves.
 for(int active=0;active<18;++active) {
  mj_resetData(m.get(),d.get()); cmd={}; enabled.fill(false); enabled[active]=true;
  cmd.q_des[active]=0.2f; cmd.kp[active]=0.001f; cmd.kd[active]=0.0001f;
  for(int step=0;step<200;++step) {go2_piper::ApplySimPd(d.get(),addr,motors,cmd,enabled); mj_step(m.get(),d.get());}
  if(!std::isfinite(d->qpos[addr.qpos[active]]) || d->qpos[addr.qpos[active]]<=0.005) return 6;
 }
 cmd.kp[0]=-1; enabled.fill(false); enabled[0]=true;
 try {go2_piper::ApplySimPd(d.get(),addr,motors,cmd,enabled); return 5;} catch(const std::exception&) {}
}
