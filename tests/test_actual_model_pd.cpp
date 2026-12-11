#include "go2_piper/sim_pd.hpp"
#include <cmath>
#include <cstdio>
#include <memory>
int main(int argc,char** argv) {
 if(argc!=2)return 1; char err[2048]{};
 std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[1],nullptr,err,sizeof(err)),mj_deleteModel);
 if(!m){std::fprintf(stderr,"%s\n",err);return 2;}
 std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m.get()),mj_deleteData); if(!d)return 3;
 auto addr=go2_piper::ResolveSimAddresses(m.get()); auto motors=go2_piper::ResolveSimActuators(m.get());
 m->opt.timestep=.005; m->opt.gravity[0]=m->opt.gravity[1]=m->opt.gravity[2]=0;
 for(int active=0;active<18;++active) {
  mj_resetData(m.get(),d.get()); d->qpos[2]=3;
  for(int i=0;i<18;++i) {int id=mj_name2id(m.get(),mjOBJ_JOINT,go2_piper::kCanonicalJointNames[i]); if(m->jnt_limited[id]) d->qpos[addr.qpos[i]]=(m->jnt_range[2*id]+m->jnt_range[2*id+1])*.5;}
  mj_forward(m.get(),d.get()); double start=d->qpos[addr.qpos[active]];
  go2_piper::RobotCommand cmd; std::array<bool,18> enabled{}; enabled[active]=true;
  cmd.q_des[active]=start+0.05; cmd.kp[active]=3; cmd.kd[active]=0.2;
  for(int step=0;step<200;++step){go2_piper::ApplySimPd(d.get(),addr,motors,cmd,enabled);mj_step(m.get(),d.get());}
  double movement=d->qpos[addr.qpos[active]]-start;
  if(!std::isfinite(movement)||movement<=0.001) {std::fprintf(stderr,"joint %s moved %g\n",go2_piper::kCanonicalJointNames[active],movement);return 4;}
 }
 std::puts("Actual MJCF: all 18 joint actuators moved in commanded direction (isolated, zero gravity)");
}
