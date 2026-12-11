#include "go2_piper/policy_core.hpp"
#include "go2_piper/sim_pd.hpp"
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <stdexcept>
int main(int argc,char** argv) {
 if(argc!=5) {std::fprintf(stderr,"Usage: %s MODEL.xml DEPLOY.yaml normal|zero DELAY_SECONDS\n",argv[0]); return 2;}
 char* end=nullptr; double delay=std::strtod(argv[4],&end); if(*end||delay<0||delay>5)return 2;
 if(std::strcmp(argv[3],"normal")&&std::strcmp(argv[3],"zero"))return 2;
 try {
  auto c=go2_piper::PolicyConfig::Load(argv[2]); char err[2048]{};
  std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[1],nullptr,err,sizeof(err)),mj_deleteModel); if(!m) throw std::runtime_error(err);
  std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m.get()),mj_deleteData); if(!d)throw std::runtime_error("data allocation");
  auto map=go2_piper::ResolveSimAddresses(m.get()); auto motors=go2_piper::ResolveSimActuators(m.get());
  const int base=mj_name2id(m.get(),mjOBJ_BODY,"base_link"); if(base<0)throw std::runtime_error("missing base_link");
  m->opt.timestep=.005; if(!std::strcmp(argv[3],"zero")) for(int i=0;i<3;++i)m->opt.gravity[i]=0;
  for(int i=0;i<static_cast<int>(delay/.005);++i)mj_step(m.get(),d.get());
  mj_forward(m.get(),d.get());
  go2_piper::RobotCommand cmd; std::array<bool,18> enabled{}; enabled.fill(true); std::array<double,18> entry{};
  for(int i=0;i<18;++i){entry[i]=d->qpos[map.qpos[i]];cmd.kp[i]=c.kp[i];cmd.kd[i]=c.kd[i];}
  std::puts("time,base_z,up_z,contacts,rr_thigh,rr_target,rr_dq,rr_actuator_torque,rr_raw_ctrl,rl_thigh,rl_target,rl_dq,rl_actuator_torque,rl_raw_ctrl");
  for(int step=0;step<=1600;++step) {
   double t=step*.005; float alpha=static_cast<float>(std::clamp(t/2.,0.,1.));
   for(int i=0;i<18;++i) cmd.q_des[i]=i<12?entry[i]+alpha*(c.defaults[i]-entry[i]):entry[i];
   go2_piper::ApplySimPd(d.get(),map,motors,cmd,enabled);
   if(step%100==0) {
    const mjtNum* q=d->xquat+4*base; double upz=1-2*(q[1]*q[1]+q[2]*q[2]); int rr=7,rl=10;
    std::printf("%.3f,%.6f,%.6f,%d,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",t,d->xpos[3*base+2],upz,d->ncon,d->qpos[map.qpos[rr]],cmd.q_des[rr],d->qvel[map.qvel[rr]],d->qfrc_actuator[map.qvel[rr]],d->ctrl[motors[rr]],d->qpos[map.qpos[rl]],cmd.q_des[rl],d->qvel[map.qvel[rl]],d->qfrc_actuator[map.qvel[rl]],d->ctrl[motors[rl]]);
   }
   mj_step(m.get(),d.get());
  }
  for(int i=0;i<d->ncon;++i) {
   const auto& contact=d->contact[i];
   const char* first=mj_id2name(m.get(),mjOBJ_BODY,m->geom_bodyid[contact.geom1]);
   const char* second=mj_id2name(m.get(),mjOBJ_BODY,m->geom_bodyid[contact.geom2]);
   std::fprintf(stderr,"contact: %s <-> %s distance=%.6f\n",first?first:"(unnamed)",second?second:"(unnamed)",contact.dist);
  }
 } catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}
}
