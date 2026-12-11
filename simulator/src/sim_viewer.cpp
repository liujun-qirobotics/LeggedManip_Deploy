// Camera interactions follow MuJoCo sample/basic.cc (Apache-2.0, 2021 DeepMind).
#include "go2_piper/mujoco_state_source.hpp"
#include "SimVisualization.h"
#include <mujoco/mujoco.h>
#include <GLFW/glfw3.h>
#include <dds/dds.h>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <stdexcept>
#include <string>

struct Viewer {mjModel* model{};mjvCamera camera{};mjvOption option{};mjvScene scene{};mjrContext context{};double last_x{},last_y{};};
static void button(GLFWwindow* window,int,int,int){auto* v=static_cast<Viewer*>(glfwGetWindowUserPointer(window));glfwGetCursorPos(window,&v->last_x,&v->last_y);}
static void cursor(GLFWwindow* window,double x,double y){
 auto* v=static_cast<Viewer*>(glfwGetWindowUserPointer(window));double dx=x-v->last_x,dy=y-v->last_y;v->last_x=x;v->last_y=y;
 bool left=glfwGetMouseButton(window,GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS,right=glfwGetMouseButton(window,GLFW_MOUSE_BUTTON_RIGHT)==GLFW_PRESS,middle=glfwGetMouseButton(window,GLFW_MOUSE_BUTTON_MIDDLE)==GLFW_PRESS;
 if(!left&&!right&&!middle)return;int width=0,height=0;glfwGetWindowSize(window,&width,&height);if(height<=0)return;
 bool shift=glfwGetKey(window,GLFW_KEY_LEFT_SHIFT)==GLFW_PRESS||glfwGetKey(window,GLFW_KEY_RIGHT_SHIFT)==GLFW_PRESS;
 mjtMouse action=right?(shift?mjMOUSE_MOVE_H:mjMOUSE_MOVE_V):left?(shift?mjMOUSE_ROTATE_H:mjMOUSE_ROTATE_V):mjMOUSE_ZOOM;
 mjv_moveCamera(v->model,action,dx/height,dy/height,&v->scene,&v->camera);
}
static void scroll(GLFWwindow* window,double,double y){auto* v=static_cast<Viewer*>(glfwGetWindowUserPointer(window));mjv_moveCamera(v->model,mjMOUSE_ZOOM,0,-.05*y,&v->scene,&v->camera);}
static void key(GLFWwindow* window,int k,int,int action,int){if(k==GLFW_KEY_ESCAPE&&action==GLFW_PRESS)glfwSetWindowShouldClose(window,GLFW_TRUE);}
int main(int argc,char** argv){
 if(argc<2){std::fprintf(stderr,"Usage: %s MODEL.xml [--hidden] [--frames N]\n",argv[0]);return 2;}
 bool hidden=false;long frames=-1;for(int i=2;i<argc;++i){std::string a=argv[i];if(a=="--hidden")hidden=true;else if(a=="--frames"&&i+1<argc){char* end=nullptr;frames=std::strtol(argv[++i],&end,10);if(*end||frames<1)return 2;}else return 2;}
 char error[2048]{};std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model(mj_loadXML(argv[1],nullptr,error,sizeof(error)),mj_deleteModel);if(!model){std::fprintf(stderr,"Model load failed: %s\n",error);return 1;}
 std::unique_ptr<mjData,decltype(&mj_deleteData)> data(mj_makeData(model.get()),mj_deleteData);if(!data)return 1;
 GLFWwindow* window=nullptr;dds_entity_t participant=-1;Viewer v;bool graphics=false;
 try{
  auto map=go2_piper::ResolveSimAddresses(model.get());int base=mj_name2id(model.get(),mjOBJ_BODY,"base_link");
  if(base<0||model->body_jntnum[base]!=1||model->jnt_type[model->body_jntadr[base]]!=mjJNT_FREE)throw std::runtime_error("viewer requires base_link free joint");
  int root=model->jnt_qposadr[model->body_jntadr[base]];
  int finger[2]={mj_name2id(model.get(),mjOBJ_JOINT,"finger_joint1"),mj_name2id(model.get(),mjOBJ_JOINT,"finger_joint2")};
  const char* xml="<CycloneDDS><Domain><General><Interfaces><NetworkInterface name='lo'/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer address='127.0.0.1'/></Peers></Discovery></Domain></CycloneDDS>";
  if(setenv("CYCLONEDDS_URI",xml,1))throw std::runtime_error("DDS isolation failed");
  participant=dds_create_participant(1,nullptr,nullptr);if(participant<0)throw std::runtime_error("DDS participant failed");
  auto topic=dds_create_topic(participant,&go2_piper_dds_SimVisualization_desc,"go2_piper/sim/visualization",nullptr,nullptr);
  auto qos=dds_create_qos();if(!qos)throw std::runtime_error("DDS QoS failed");dds_qset_reliability(qos,DDS_RELIABILITY_BEST_EFFORT,0);dds_qset_history(qos,DDS_HISTORY_KEEP_LAST,1);
  auto reader=topic<0?topic:dds_create_reader(participant,topic,qos,nullptr);dds_delete_qos(qos);if(reader<0)throw std::runtime_error("DDS reader failed");
  if(!glfwInit())throw std::runtime_error("GLFW could not open display; use --headless or check DISPLAY");
  if(hidden)glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
  window=glfwCreateWindow(1200,800,"Go2 + PiPER | simulation",nullptr,nullptr);if(!window)throw std::runtime_error("GLFW window creation failed");
  glfwMakeContextCurrent(window);glfwSwapInterval(1);v.model=model.get();mjv_defaultCamera(&v.camera);mjv_defaultOption(&v.option);mjv_defaultScene(&v.scene);mjr_defaultContext(&v.context);
  mjv_makeScene(model.get(),&v.scene,2000);mjr_makeContext(model.get(),&v.context,mjFONTSCALE_150);graphics=true;
  v.camera.type=mjCAMERA_FREE;v.camera.lookat[0]=data->qpos[root];v.camera.lookat[1]=data->qpos[root+1];v.camera.lookat[2]=0.25;v.camera.distance=2.5;v.camera.azimuth=135;v.camera.elevation=-20;
  glfwSetWindowUserPointer(window,&v);glfwSetMouseButtonCallback(window,button);glfwSetCursorPosCallback(window,cursor);glfwSetScrollCallback(window,scroll);glfwSetKeyCallback(window,key);
  bool have=false;uint64_t source=0,seq=0;auto last=std::chrono::steady_clock::time_point{};auto start=std::chrono::steady_clock::now();long frame=0;double simtime=0;
  while(!glfwWindowShouldClose(window)&&(frames<0||frame<frames)){
   for(int n=0;n<32;++n){go2_piper_dds_SimVisualization state{};void* buffer[]={&state};dds_sample_info_t info{};int result=dds_take(reader,buffer,&info,1,1);if(result<0)throw std::runtime_error("viewer state read failed");if(!result)break;
    bool ok=info.valid_data&&state.protocol_version==1&&std::isfinite(state.simulation_time);for(double x:state.root_pose)ok=ok&&std::isfinite(x);for(float x:state.joint_position)ok=ok&&std::isfinite(x);
    if(state.fingers_valid)for(float x:state.finger_position)ok=ok&&std::isfinite(x);
    if(ok && (!have||(state.source_id==source&&state.sequence_number>seq))) {if(!have){v.camera.lookat[0]=state.root_pose[0];v.camera.lookat[1]=state.root_pose[1];}for(int i=0;i<7;++i)data->qpos[root+i]=state.root_pose[i];for(int i=0;i<18;++i)data->qpos[map.qpos[i]]=state.joint_position[i];if(state.fingers_valid)for(int i=0;i<2;++i)if(finger[i]>=0)data->qpos[model->jnt_qposadr[finger[i]]]=state.finger_position[i];data->time=state.simulation_time;mj_forward(model.get(),data.get());have=true;source=state.source_id;seq=state.sequence_number;simtime=state.simulation_time;last=std::chrono::steady_clock::now();}
   }
   mjrRect rect{0,0,0,0};glfwGetFramebufferSize(window,&rect.width,&rect.height);mjv_updateScene(model.get(),data.get(),&v.option,nullptr,&v.camera,mjCAT_ALL,&v.scene);mjr_render(rect,&v.scene,&v.context);
   char line[160];if(!have)std::snprintf(line,sizeof(line),"Waiting for simulator state");else if(std::chrono::steady_clock::now()-last>std::chrono::milliseconds(500))std::snprintf(line,sizeof(line),"STATE STALE | sim %.2fs",simtime);else std::snprintf(line,sizeof(line),"Sim %.2fs | xyz %.2f %.2f %.2f | ESC closes",simtime,data->qpos[root],data->qpos[root+1],data->qpos[root+2]);
   mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,rect,line,nullptr,&v.context);glfwSwapBuffers(window);glfwPollEvents();if(have)++frame;
   if(frames>0 && !have && std::chrono::steady_clock::now()-start>std::chrono::seconds(5))throw std::runtime_error("viewer state timeout");
  }
  if(frames>0&&!have)throw std::runtime_error("viewer did not receive simulator state");
  std::printf("Viewer closed: frames=%ld received=%d\n",frame,int(have));
 }catch(const std::exception& e){std::fprintf(stderr,"Viewer failed: %s\n",e.what());if(graphics){mjr_freeContext(&v.context);mjv_freeScene(&v.scene);}if(window)glfwDestroyWindow(window);glfwTerminate();if(participant>=0)dds_delete(participant);return 1;}
 if(graphics){mjr_freeContext(&v.context);mjv_freeScene(&v.scene);}if(window)glfwDestroyWindow(window);glfwTerminate();if(participant>=0)dds_delete(participant);return 0;
}
