#include <csignal>
#include <sys/wait.h>
#include <unistd.h>
int main(int argc,char** argv){
 if(argc!=4)return 1;pid_t sim=fork();if(sim<0)return 2;
 if(sim==0){execl(argv[1],argv[1],argv[3],"1500","--visualization",static_cast<char*>(nullptr));_exit(127);}
 pid_t viewer=fork();if(viewer<0){kill(sim,SIGTERM);waitpid(sim,nullptr,0);return 3;}
 if(viewer==0){execl(argv[2],argv[2],argv[3],"--hidden","--frames","10",static_cast<char*>(nullptr));_exit(127);}
 int status=0;auto result=waitpid(viewer,&status,0);kill(sim,SIGTERM);waitpid(sim,nullptr,0);
 return result<0||!WIFEXITED(status)||WEXITSTATUS(status)!=0?4:0;
}
