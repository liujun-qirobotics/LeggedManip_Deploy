#include <csignal>
#include <sys/wait.h>
#include <unistd.h>
#include <string>
int main(int argc,char** argv) {
 if(argc!=5 && argc!=6) return 1;
 pid_t simulator=fork(); if(simulator<0) return 2;
 if(simulator==0) {execl(argv[1],argv[1],argv[3],"1200","--accept-sim-commands",static_cast<char*>(nullptr));_exit(127);}
 pid_t controller=fork(); if(controller<0){kill(simulator,SIGTERM);waitpid(simulator,nullptr,0);return 3;}
 if(controller==0) {
  if(argc==6 && std::string(argv[5])=="fsm") execl(argv[2],argv[2],"--fsm-sim",argv[4],"10","--request-rl",static_cast<char*>(nullptr));
  else execl(argv[2],argv[2],"--simulation-test",argv[4],"10",static_cast<char*>(nullptr));
  _exit(127);
 }
 int status=0; auto result=waitpid(controller,&status,0); kill(simulator,SIGTERM); waitpid(simulator,nullptr,0);
 return result<0||!WIFEXITED(status)||WEXITSTATUS(status)!=0 ? 4 : 0;
}
