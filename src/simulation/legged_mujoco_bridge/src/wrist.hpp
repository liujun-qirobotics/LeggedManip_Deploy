#pragma once
#include <EGL/egl.h>
#include <EGL/eglext.h>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_ros/static_transform_broadcaster.h>
#include <condition_variable>
#include <mutex>
#include <vector>

// The worker owns its EGL context and mjData. Only the newest qpos is queued.
class Wrist {
  using Image = sensor_msgs::msg::Image;
  using Info = sensor_msgs::msg::CameraInfo;
  using Stamp = builtin_interfaces::msg::Time;
  static constexpr int W=640, H=480;
  const mjModel* m;
  int cam, ee, base;
  rclcpp::Publisher<Image>::SharedPtr rgb, depth;
  rclcpp::Publisher<Info>::SharedPtr info;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr tool;
  tf2_ros::StaticTransformBroadcaster tf;
  std::unique_ptr<mjData,decltype(&mj_deleteData)> fk;
  std::mutex mutex;
  std::condition_variable ready;
  std::vector<mjtNum> q;
  Stamp stamp;
  bool pending=false, stop=false;
  std::thread worker;
  GLFWwindow* hidden=nullptr;
  bool own_glfw=false;

  struct Renderer {
    EGLDisplay display=EGL_NO_DISPLAY;
    EGLContext context=EGL_NO_CONTEXT;
    EGLSurface surface=EGL_NO_SURFACE;
    mjvScene scene{};
    mjrContext render{};
    GLFWwindow* window=nullptr;
    void openEgl() {
      display=eglGetDisplay(EGL_DEFAULT_DISPLAY);
      if(!eglInitialize(display,nullptr,nullptr)){
        display=eglGetPlatformDisplay(EGL_PLATFORM_SURFACELESS_MESA,nullptr,nullptr);
        if(!eglInitialize(display,nullptr,nullptr)) throw std::runtime_error("EGL display unavailable");
      }
      const EGLint attrs[]={EGL_RENDERABLE_TYPE,EGL_OPENGL_BIT,EGL_SURFACE_TYPE,EGL_PBUFFER_BIT,EGL_RED_SIZE,8,EGL_GREEN_SIZE,8,EGL_BLUE_SIZE,8,EGL_DEPTH_SIZE,24,EGL_NONE};
      EGLConfig config;
      EGLint count=0;
      if(!eglBindAPI(EGL_OPENGL_API)||!eglChooseConfig(display,attrs,&config,1,&count)||!count)
        throw std::runtime_error("EGL OpenGL config unavailable");
      const EGLint size[]={EGL_WIDTH,1,EGL_HEIGHT,1,EGL_NONE};
      surface=eglCreatePbufferSurface(display,config,size);
      context=eglCreateContext(display,config,EGL_NO_CONTEXT,nullptr);
      if(!surface || !context || !eglMakeCurrent(display,surface,surface,context))
        throw std::runtime_error("EGL wrist context unavailable");
    }
    void open(const mjModel* model, GLFWwindow* hidden) {
      window=hidden;
      if(window){
        glfwMakeContextCurrent(window);
        if(glfwGetCurrentContext()!=window) throw std::runtime_error("cannot bind wrist GLFW context");
        glfwSwapInterval(0);
      } else {
        openEgl();
      }
      mjv_defaultScene(&scene);
      mjv_makeScene(model,&scene,3000);
      mjr_defaultContext(&render);
      mjr_makeContext(model,&render,mjFONTSCALE_100);
      mjr_resizeOffscreen(W,H,&render);
      mjr_setBuffer(mjFB_OFFSCREEN,&render);
      render.readDepthMap=mjDEPTH_ZEROFAR;
    }
    ~Renderer(){
      if(scene.maxgeom){ mjr_freeContext(&render); mjv_freeScene(&scene); }
      if(window) glfwMakeContextCurrent(nullptr);
      if(display){
        eglMakeCurrent(display,EGL_NO_SURFACE,EGL_NO_SURFACE,EGL_NO_CONTEXT);
        if(context) eglDestroyContext(display,context);
        if(surface) eglDestroySurface(display,surface);
        eglTerminate(display);
      }
    }
  };

  void run(){
    Renderer gl;
    gl.open(m,hidden);
    std::unique_ptr<mjData,decltype(&mj_deleteData)> d(mj_makeData(m),mj_deleteData);
    if(!d) throw std::runtime_error("wrist mjData allocation failed");
    mjvCamera view{};
    mjv_defaultCamera(&view);
    view.type=mjCAMERA_FIXED;
    view.fixedcamid=cam;
    mjvOption opts;
    mjv_defaultOption(&opts);
    opts.geomgroup[4]=opts.geomgroup[5]=1;
    std::vector<unsigned char> pixels(W*H*3);
    std::vector<float> z(W*H);
    Image color, range;
    Info intr;
    color.width=range.width=intr.width=W;
    color.height=range.height=intr.height=H;
    color.encoding="rgb8"; range.encoding="32FC1";
    color.step=W*3; range.step=W*4;
    color.data.resize(H*color.step);
    range.data.resize(H*range.step);
    intr.header.frame_id="wrist_camera_optical_frame";
    const double f=.5*H/std::tan(m->cam_fovy[cam]*mjPI/360.);
    intr.k={f,0,319.5,0,f,239.5,0,0,1};
    intr.r={1,0,0,0,1,0,0,0,1};
    intr.p={f,0,319.5,0,0,f,239.5,0,0,0,1,0};
    intr.distortion_model="plumb_bob"; intr.d.assign(5,0.);
    const double near=m->vis.map.znear*m->stat.extent, far=m->vis.map.zfar*m->stat.extent;
    while(true){
      {
        std::unique_lock<std::mutex> lock(mutex);
        ready.wait(lock,[this]{return pending || stop;});
        if(stop) return;
        std::copy(q.begin(),q.end(),d->qpos);
        intr.header.stamp=stamp;
        pending=false;
      }
      mj_fwdPosition(m,d.get());
      mjv_updateScene(m,d.get(),&opts,nullptr,&view,mjCAT_ALL,&gl.scene);
      gl.scene.flags[mjRND_SHADOW]=0;
      gl.scene.flags[mjRND_REFLECTION]=0;
      mjr_render({0,0,W,H},&gl.scene,&gl.render);
      mjr_readPixels(pixels.data(),z.data(),{0,0,W,H},&gl.render);
      for(auto& v:z) v=v>0 ? near/(v+(1.-v)*near/far) : 0.;
      for(int y=0;y<H;++y){
        const int src=(H-1-y)*W;
        std::memcpy(color.data.data()+y*color.step,pixels.data()+3*src,color.step);
        std::memcpy(range.data.data()+y*range.step,z.data()+src,range.step);
      }
      color.header=range.header=intr.header;
      rgb->publish(color); depth->publish(range); info->publish(intr);
      RCLCPP_INFO_ONCE(rclcpp::get_logger("wrist"),"Wrist RGB-D ready: %dx%d via %s",W,H,hidden?"GLFW":"EGL");
    }
  }
public:
  Wrist(rclcpp::Node& node,const mjModel* model,int root):
    m(model),cam(mj_name2id(m,mjOBJ_CAMERA,"wrist_rgbd")),ee(mj_name2id(m,mjOBJ_BODY,"end_effector")),
    base(root),tf(&node),fk(mj_makeData(m),mj_deleteData),q(m->nq){
    if(!fk || cam<0 || ee<0 || m->cam_bodyid[cam]!=ee) throw std::runtime_error("invalid wrist attachment");
    rgb=node.create_publisher<Image>("/camera/wrist/rgb",2);
    depth=node.create_publisher<Image>("/camera/wrist/depth",2);
    info=node.create_publisher<Info>("/camera/wrist/camera_info",2);
    tool=node.create_publisher<geometry_msgs::msg::PoseStamped>("sim/tool_pose",2);
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp=node.now(); t.header.frame_id="end_effector";
    t.child_frame_id="wrist_camera_optical_frame";
    const auto p=m->cam_pos+cam*3;
    auto& a=t.transform.translation;
    a.x=p[0]; a.y=p[1]; a.z=p[2];
    const mjtNum flip[4]={0,1,0,0};
    mjtNum rot[4];
    mju_mulQuat(rot,m->cam_quat+cam*4,flip);
    auto& b=t.transform.rotation;
    b.w=rot[0]; b.x=rot[1]; b.y=rot[2]; b.z=rot[3];
    tf.sendTransform(t);
    // GLFW window creation/destruction belongs to the main thread. The worker
    // has its own unshared GL context, leaving the visible viewer current.
    const bool viewer_open=glfwGetCurrentContext()!=nullptr;
    if(viewer_open || (std::getenv("DISPLAY") && (own_glfw=glfwInit()))){
      glfwWindowHint(GLFW_VISIBLE,GLFW_FALSE);
      hidden=glfwCreateWindow(32,32,"Wrist RGB-D",nullptr,nullptr);
      glfwWindowHint(GLFW_VISIBLE,GLFW_TRUE);
      if(!hidden && own_glfw){ glfwTerminate(); own_glfw=false; }
    }
    worker=std::thread([this,logger=node.get_logger()]{
      try {run();} catch(const std::exception& e){
        RCLCPP_ERROR(logger,"Wrist RGB-D stopped: %s",e.what());
      }
    });
  }
  void sample(const mjData* d,Stamp time,bool expose){
    std::copy_n(d->qpos,m->nq,fk->qpos);
    mj_kinematics(m,fk.get());
    mjtNum pos[3],rot[4];
    mju_negPose(pos,rot,fk->xpos+3*base,fk->xquat+4*base);
    mjtNum rel[3],quat[4];
    mju_mulPose(rel,quat,pos,rot,fk->xpos+3*ee,fk->xquat+4*ee);
    geometry_msgs::msg::PoseStamped msg;
    msg.header.frame_id="base_link"; msg.header.stamp=time;
    auto& a=msg.pose.position; a.x=rel[0]; a.y=rel[1]; a.z=rel[2];
    auto& b=msg.pose.orientation; b.w=quat[0]; b.x=quat[1]; b.y=quat[2]; b.z=quat[3];
    tool->publish(msg);
    if(expose){
      std::lock_guard<std::mutex> lock(mutex);
      std::copy_n(d->qpos,m->nq,q.begin());
      stamp=time; pending=true; ready.notify_one();
    }
  }
  ~Wrist(){
    {std::lock_guard<std::mutex> lock(mutex); stop=true;}
    ready.notify_one();
    worker.join();
    if(hidden) glfwDestroyWindow(hidden);
    if(own_glfw) glfwTerminate();
  }
};
