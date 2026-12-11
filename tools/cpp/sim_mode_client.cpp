#include "SimModeRequest.h"
#include "SimModeResponse.h"
#include <dds/dds.h>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <string>
#include <thread>
#include <unistd.h>
int main(int argc,char** argv){
 if(argc!=2){std::fprintf(stderr,"Usage: %s rl|hold|lie|stand|status\n",argv[0]);return 2;}
 std::string op=argv[1]; unsigned cmd=op=="rl"?1:op=="hold"?2:op=="lie"?3:op=="stand"?4:op=="status"?5:0;if(!cmd)return 2;
 const char* xml="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name='lo'/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address='127.0.0.1'/></Peers></Discovery></Domain></CycloneDDS>";
 if(setenv("CYCLONEDDS_URI",xml,1)!=0)return 1;
 auto p=dds_create_participant(1,nullptr,nullptr);if(p<0)return 1;
 auto qt=dds_create_topic(p,&go2_piper_dds_SimModeRequest_desc,"go2_piper/sim/mode_request",nullptr,nullptr);
 auto rt=dds_create_topic(p,&go2_piper_dds_SimModeResponse_desc,"go2_piper/sim/mode_response",nullptr,nullptr);
 auto writer=qt<0?qt:dds_create_writer(p,qt,nullptr,nullptr);auto reader=rt<0?rt:dds_create_reader(p,rt,nullptr,nullptr);if(writer<0||reader<0){dds_delete(p);return 1;}
 go2_piper_dds_SimModeRequest req{};req.protocol_version=1;req.client_id=static_cast<uint64_t>(getpid());req.request_id=static_cast<uint64_t>(std::chrono::steady_clock::now().time_since_epoch().count());req.command=cmd;
 auto until=std::chrono::steady_clock::now()+std::chrono::seconds(4);int result=1;
 while(std::chrono::steady_clock::now()<until){
  if(dds_write(writer,&req)<0)break;
  for(int k=0;k<10;++k){go2_piper_dds_SimModeResponse res{};void* ptr[]={&res};dds_sample_info_t info{};auto n=dds_take(reader,ptr,&info,1,1);if(n<0)break;if(n&&info.valid_data&&res.client_id==req.client_id&&res.request_id==req.request_id){std::printf("%s: %s (state=%u, policy_ticks=%llu)\n",argv[1],res.accepted?"accepted":"rejected",res.state,static_cast<unsigned long long>(res.policy_ticks));if(cmd==5)std::printf("velocity=[%.3f, %.3f, %.3f] ee_xyz=[%.3f, %.3f, %.3f] ee_wxyz=[%.3f, %.3f, %.3f, %.3f]\n",res.task_velocity[0],res.task_velocity[1],res.task_velocity[2],res.task_ee_pose[0],res.task_ee_pose[1],res.task_ee_pose[2],res.task_ee_pose[3],res.task_ee_pose[4],res.task_ee_pose[5],res.task_ee_pose[6]);result=res.accepted?0:3;goto done;}std::this_thread::sleep_for(std::chrono::milliseconds(10));}
 }
 std::fprintf(stderr,"Mode service response timed out\n");
done: dds_delete(p);return result;
}
