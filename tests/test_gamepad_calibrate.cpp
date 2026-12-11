#include <linux/joystick.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
int main(int argc,char** argv){
 if(argc!=3)return 1;char tmp[]="/tmp/gamepad-cal-XXXXXX";auto dir=mkdtemp(tmp);if(!dir)return 2;std::string fifo=std::string(dir)+"/js";if(mkfifo(fifo.c_str(),0600))return 3;
 int fd=open(fifo.c_str(),O_RDWR|O_NONBLOCK|O_CLOEXEC);int output[2];if(fd<0||pipe(output))return 4;pid_t child=fork();if(child<0)return 5;
 if(child==0){dup2(output[1],STDOUT_FILENO);close(output[0]);close(output[1]);execl(argv[1],argv[1],fifo.c_str(),argv[2],"1",static_cast<char*>(nullptr));_exit(127);}
 close(output[1]);std::this_thread::sleep_for(std::chrono::milliseconds(100));js_event e{};e.type=JS_EVENT_AXIS;e.number=1;e.value=-32767;if(write(fd,&e,sizeof(e))!=sizeof(e))return 6;
 e.type=JS_EVENT_BUTTON;e.number=3;e.value=1;if(write(fd,&e,sizeof(e))!=sizeof(e))return 7;
 int status=0;auto waited=waitpid(child,&status,0);char buf[4096];std::string result;ssize_t n;while((n=read(output[0],buf,sizeof(buf)))>0)result.append(buf,n);
 close(output[0]);close(fd);unlink(fifo.c_str());rmdir(dir);
 if(waited<0||!WIFEXITED(status)||WEXITSTATUS(status)!=0)return 8;
 if(result.find("axis id=1 value=-32767")==std::string::npos||result.find("ly=+1.000")==std::string::npos||result.find("button id=3 value=1")==std::string::npos||result.find("axis 1: min=-32767 max=-32767")==std::string::npos){std::fprintf(stderr,"%s\n",result.c_str());return 9;}return 0;
}
