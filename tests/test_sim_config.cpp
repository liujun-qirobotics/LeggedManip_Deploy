#include "simulation/config.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unistd.h>
int main(int argc,char** argv){
 if(argc!=2)return 1;
 try{
  auto c=simulation::Config::Load(argv[1]);
  if(!std::filesystem::path(c.scene).is_absolute()||!std::filesystem::is_regular_file(c.scene)||std::abs(c.initial_ee_pose[2]-.578f)>1e-5||std::abs(c.timestep-.005)>1e-8)return 2;
  std::ifstream in(argv[1]);std::ostringstream out;out<<in.rdbuf();std::string data=out.str();
  auto edit=[&](const std::string& from,const std::string& to){auto pos=data.find(from);if(pos==std::string::npos)throw std::runtime_error("fixture missing");data.replace(pos,from.size(),to);};
  edit("0.450, 0.0, 0.578","0.470, 0.0, 0.550");edit("timestep: 0.005","timestep: 0.010");
  char name[]="/tmp/sim-config-test-XXXXXX";int fd=mkstemp(name);if(fd<0)return 3;close(fd);{std::ofstream file(name);file<<data;}
  auto changed=simulation::Config::Load(name);if(std::abs(changed.initial_ee_pose[0]-.47f)>1e-5||std::abs(changed.initial_ee_pose[2]-.55f)>1e-5||std::abs(changed.timestep-.01)>1e-8){unlink(name);return 4;}
  edit("initial_base_quaternion: [1.0, 0.0, 0.0, 0.0]","initial_base_quaternion: [2.0, 0.0, 0.0, 0.0]");{std::ofstream file(name);file<<data;}
  bool rejected=false;try{simulation::Config::Load(name);}catch(const std::exception&){rejected=true;}unlink(name);if(!rejected)return 5;
 }catch(const std::exception&){return 6;}return 0;
}
