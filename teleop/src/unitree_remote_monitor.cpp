#include "teleop/unitree_input.hpp"
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <net/if.h>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <mutex>
#include <string>
#include <thread>
int main(int argc,char** argv){
 if(argc==2&&std::string(argv[1])=="--help"){
  std::puts("Usage: unitree_remote_monitor --read-only --interface IFACE [--seconds N] [--domain ID]\nSubscribes to SDK2 rt/wirelesscontroller; sends no robot control or service commands.");return 0;
 }
 if(argc<4||std::string(argv[1])!="--read-only"||std::string(argv[2])!="--interface"){
  std::fprintf(stderr,"Use --read-only --interface IFACE [--seconds N] [--domain ID]; see --help.\n");return 2;
 }
 std::string iface=argv[3];if(iface.empty()||if_nametoindex(iface.c_str())==0){std::fprintf(stderr,"Network interface not found: %s\n",iface.c_str());return 2;}
 long seconds=10,domain=0;for(int i=4;i<argc;i+=2){
  if(i+1>=argc)return 2;char* end=nullptr;long value=std::strtol(argv[i+1],&end,10);if(*argv[i+1]=='\0'||*end)return 2;
  if(std::string(argv[i])=="--seconds" && value>=1 && value<=3600)seconds=value;
  else if(std::string(argv[i])=="--domain" && value>=0 && value<=232)domain=value;
  else return 2;
 }
 try {
  std::mutex mutex;teleop::RemoteState latest{};std::atomic<unsigned long long> count{0},invalid{0};
  unitree::robot::ChannelFactory::Instance()->Init(static_cast<int32_t>(domain),iface);
  unitree::robot::ChannelSubscriber<unitree_go::msg::dds_::WirelessController_> subscriber("rt/wirelesscontroller");
  subscriber.InitChannel([&](const void* data){if(!data)return;try{auto state=teleop::DecodeUnitree(*static_cast<const unitree_go::msg::dds_::WirelessController_*>(data));{std::lock_guard<std::mutex> lock(mutex);latest=state;}++count;}catch(const std::exception&){++invalid;}},1);
  auto until=std::chrono::steady_clock::now()+std::chrono::seconds(seconds);unsigned long long printed=0;
  while(std::chrono::steady_clock::now()<until){auto n=count.load();if(n!=printed){teleop::RemoteState s;{std::lock_guard<std::mutex> lock(mutex);s=latest;}std::printf("samples=%llu lx=%.3f ly=%.3f rx=%.3f ry=%.3f buttons=",n,s.lx,s.ly,s.rx,s.ry);for(bool b:s.buttons)std::printf("%d",int(b));std::printf(" invalid=%llu\n",invalid.load());std::fflush(stdout);printed=n;}std::this_thread::sleep_for(std::chrono::milliseconds(250));}
  subscriber.CloseChannel();std::printf("Read-only monitor finished: samples=%llu invalid=%llu\n",count.load(),invalid.load());
  if(count.load()==0){std::fprintf(stderr,"No messages received; check actual robot firmware, topic, network and domain.\n");return 1;}
 }catch(const std::exception& e){std::fprintf(stderr,"Read-only monitor failed: %s\n",e.what());return 1;}
}
