#include "teleop/xbox_input.hpp"
#include <chrono>
#include <cstdio>
#include <exception>
#include <thread>
int main(int argc,char** argv){
 if(argc!=2){std::fprintf(stderr,"Usage: %s DEVICE\n",argv[0]);return 2;}
 try {teleop::XboxInput input(argv[1]);auto end=std::chrono::steady_clock::now()+std::chrono::seconds(2);bool received=false;
 while(std::chrono::steady_clock::now()<end){auto s=input.Poll();if(s.connected){received=true;std::printf("lx=%.3f ly=%.3f rx=%.3f ry=%.3f LT=%.3f buttons=",s.lx,s.ly,s.rx,s.ry,s.l2);for(bool b:s.buttons)std::printf("%d",int(b));std::printf("\n");break;}std::this_thread::sleep_for(std::chrono::milliseconds(20));}
 if(!received){std::fprintf(stderr,"No gamepad initialization events; check device connection\n");return 1;}
 }catch(const std::exception& e){std::fprintf(stderr,"%s\n",e.what());return 1;}
}
