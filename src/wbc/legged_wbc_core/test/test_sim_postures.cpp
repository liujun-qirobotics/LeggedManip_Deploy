#include "go2_piper/sim_postures.hpp"
#include <cmath>
int main(){
 go2_piper::JointVector from{},to{};to.fill(1);
 auto a=go2_piper::SmoothPosture(from,to,0,2),b=go2_piper::SmoothPosture(from,to,1,2),c=go2_piper::SmoothPosture(from,to,2,2);
 for(int i=0;i<18;++i) if(a[i]!=0||std::abs(b[i]-.5f)>1e-6||c[i]!=1)return 1;
 for(int i=0;i<4;++i)if(go2_piper::kExampleStand[3*i]!=0 || go2_piper::kExampleStand[3*i+1]!=.67f || go2_piper::kExampleStand[3*i+2]!=-1.3f)return 2;
 for(int i=12;i<18;++i)if(go2_piper::kExampleStand[i]!=0||go2_piper::kExampleLie[i]!=0)return 3;
 try{go2_piper::SmoothPosture(from,to,0,0);return 4;}catch(const std::exception&){}
}
