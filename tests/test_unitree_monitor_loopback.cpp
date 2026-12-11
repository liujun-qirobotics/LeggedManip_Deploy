#include <dds/dds.hpp>
#include <unitree/idl/go2/WirelessController_.hpp>
#include <chrono>
#include <cstdio>
#include <thread>
#include <sys/wait.h>
#include <unistd.h>
int main(int argc,char** argv){
 if(argc!=2)return 1;pid_t child=fork();if(child<0)return 2;
 if(child==0){execl(argv[1],argv[1],"--read-only","--interface","lo","--seconds","4","--domain","193",static_cast<char*>(nullptr));_exit(127);}
 try{
  dds::domain::DomainParticipant p(193);dds::pub::Publisher pub(p);dds::topic::Topic<unitree_go::msg::dds_::WirelessController_> topic(p,"rt/wirelesscontroller");dds::pub::DataWriter<unitree_go::msg::dds_::WirelessController_> writer(pub,topic);
  unitree_go::msg::dds_::WirelessController_ m;m.ly(.2f);m.keys(1u<<11);
  auto end=std::chrono::steady_clock::now()+std::chrono::seconds(3);while(std::chrono::steady_clock::now()<end){writer.write(m);std::this_thread::sleep_for(std::chrono::milliseconds(20));}
 }catch(const std::exception& e){std::fprintf(stderr,"publisher: %s\n",e.what());waitpid(child,nullptr,0);return 3;}
 int status=0;if(waitpid(child,&status,0)<0||!WIFEXITED(status)||WEXITSTATUS(status)!=0)return 4;
}
