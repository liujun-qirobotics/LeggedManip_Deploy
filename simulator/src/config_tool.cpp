#include "simulation/config.hpp"
#include <cstdio>
#include <exception>
#include <string>
int main(int argc,char** argv){
 if(argc!=3){std::fprintf(stderr,"Usage: %s CONFIG.yaml {scene|steps|ticks|viewer}\n",argv[0]);return 2;}
 try{auto c=simulation::Config::Load(argv[1]);std::string field=argv[2];if(field=="scene")std::puts(c.scene.c_str());else if(field=="steps")std::printf("%ld\n",c.max_steps);else if(field=="ticks")std::printf("%ld\n",c.max_ticks);else if(field=="viewer")std::printf("%d\n",int(c.viewer));else return 2;}
 catch(const std::exception& e){std::fprintf(stderr,"Simulation configuration error: %s\n",e.what());return 1;}
}
