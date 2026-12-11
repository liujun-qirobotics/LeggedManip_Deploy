#include "teleop/xbox_input.hpp"
#include <linux/joystick.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <poll.h>
#include <unistd.h>
#include <csignal>
#include <stdexcept>
#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <exception>
#include <limits>
#include <string>
static volatile sig_atomic_t stop=0;
static void on_signal(int){stop=1;}
int main(int argc,char** argv){
 if(argc==2&&std::string(argv[1])=="--help"){std::puts("Usage: gamepad_calibrate DEVICE TELEOP.yaml [SECONDS]\nRead-only raw and normalized joystick inspection; does not send commands or change configuration.");return 0;}
 if(argc!=3&&argc!=4){std::fprintf(stderr,"Usage: %s DEVICE TELEOP.yaml [SECONDS]\n",argv[0]);return 2;}
 char* end=nullptr;long seconds=argc==4?std::strtol(argv[3],&end,10):60;if(seconds<1||seconds>600||(argc==4&&(*argv[3]=='\0'||*end)))return 2;
 try{
  teleop::XboxDecoder decoder(teleop::XboxLayout::Load(argv[2]));int fd=open(argv[1],O_RDONLY|O_NONBLOCK|O_CLOEXEC);if(fd<0)throw std::runtime_error("cannot open joystick device");
  char name[128]="unknown";unsigned char axes=0,buttons=0;ioctl(fd,JSIOCGNAME(sizeof(name)),name);ioctl(fd,JSIOCGAXES,&axes);ioctl(fd,JSIOCGBUTTONS,&buttons);
  std::printf("Device: %s | axes=%u buttons=%u | read-only, Ctrl+C ends\n",name,unsigned(axes),unsigned(buttons));
  std::puts("Move one control at a time; record raw axis/button IDs and direction. This tool never changes the mapping.");
  std::puts("Button bit order: R1 L1 Start Select R2 L2 F1 F2 A B X Y Up Right Down Left");
  std::array<int,256> minimum{},maximum{},counts{};minimum.fill(std::numeric_limits<int>::max());maximum.fill(std::numeric_limits<int>::min());
  std::signal(SIGINT,on_signal);std::signal(SIGTERM,on_signal);auto until=std::chrono::steady_clock::now()+std::chrono::seconds(seconds);
  while(!stop&&std::chrono::steady_clock::now()<until){pollfd p{fd,static_cast<short>(POLLIN|POLLERR|POLLHUP),0};int n=poll(&p,1,50);if(n<0)continue;if(n>0&&(p.revents&(POLLHUP|POLLERR|POLLNVAL)))break;
   for(int i=0;i<256;++i){js_event e{};auto got=read(fd,&e,sizeof(e));if(got!=sizeof(e))break;decoder.Apply(e);auto type=e.type&~JS_EVENT_INIT;
    if(type==JS_EVENT_AXIS){auto id=e.number;minimum[id]=std::min(minimum[id],int(e.value));maximum[id]=std::max(maximum[id],int(e.value));++counts[id];}
    const auto& s=decoder.state();std::printf("%s id=%u value=%d%s | lx=%+.3f ly=%+.3f rx=%+.3f ry=%+.3f LT=%.3f buttons=",type==JS_EVENT_AXIS?"axis":"button",unsigned(e.number),int(e.value),(e.type&JS_EVENT_INIT)?" init":"",s.lx,s.ly,s.rx,s.ry,s.l2);for(bool b:s.buttons)std::printf("%d",int(b));std::puts("");std::fflush(stdout);
   }
  }
  std::puts("Observed raw axis ranges:");for(int i=0;i<256;++i)if(counts[i])std::printf("  axis %d: min=%d max=%d samples=%d\n",i,minimum[i],maximum[i],counts[i]);close(fd);return 0;
 }catch(const std::exception& e){std::fprintf(stderr,"Calibration failed: %s\n",e.what());return 1;}
}
