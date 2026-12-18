#include "teleop/orientation.hpp"
#include <array>
#include <cmath>
#include <limits>
int main(){
 std::array<float,3> rpy{},lower{-.5f,-.5f,-.5f},upper{.5f,.5f,.5f};
 auto q=teleop::UpdateOrientation(rpy,{0,0,0},lower,upper,.02f);if(q!=std::array<float,4>{1,0,0,0})return 1;
 q=teleop::UpdateOrientation(rpy,{0,0,1},lower,upper,.2f);if(std::abs(q[0]-std::cos(.1f))>1e-6||std::abs(q[3]-std::sin(.1f))>1e-6)return 2;
 for(int i=0;i<1000;++i)q=teleop::UpdateOrientation(rpy,{1,1,1},lower,upper,.02f);
 if(rpy[0]!=.5f||rpy[1]!=.5f||rpy[2]!=.5f)return 3;
 float norm=0;for(float x:q)norm+=x*x;if(std::abs(norm-1)>1e-6)return 4;
 auto before=q;for(int i=0;i<100;++i)q=teleop::UpdateOrientation(rpy,{0,0,0},lower,upper,.02f);if(q!=before)return 5;
 try {teleop::UpdateOrientation(rpy,{0,0,std::numeric_limits<float>::quiet_NaN()},lower,upper,.02f);return 6;}catch(const std::exception&){}
}
