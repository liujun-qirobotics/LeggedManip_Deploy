#include "go2_piper/mujoco_state_source.hpp"
#include <array>
#include <cmath>
#include <cstdio>
#include <memory>
int main(int argc,char** argv) {
 if(argc!=2) return 1; char err[1024]{};
 std::unique_ptr<mjModel,decltype(&mj_deleteModel)> m(mj_loadXML(argv[1],nullptr,err,sizeof(err)),mj_deleteModel); if(!m)return 2;
 std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m.get()),mj_deleteData); if(!d)return 3;
 auto a=go2_piper::ResolveSimAddresses(m.get());
 const std::array<std::array<double,4>,3> quats{{{1,0,0,0},{0.9238795325,0,0.3826834324,0},{0.7071067812,0,0,0.7071067812}}};
 for(auto q:quats) {
  mj_resetData(m.get(),d.get()); for(int i=0;i<4;++i)d->qpos[3+i]=q[i]; d->qvel[3]=0.2;d->qvel[4]=-0.3;d->qvel[5]=0.4; mj_forward(m.get(),d.get());
  for(int i=0;i<4;++i) if(std::abs(d->sensordata[a.imu_quat+i]-d->qpos[3+i])>1e-7)return 4;
  for(int i=0;i<3;++i) if(std::abs(d->sensordata[a.imu_gyro+i]-d->qvel[3+i])>1e-7) {std::fprintf(stderr,"gyro %d sensor=%g qvel=%g\n",i,d->sensordata[a.imu_gyro+i],d->qvel[3+i]);return 5;}
 }
}
