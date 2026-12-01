#pragma once
// Read-only visualization of the DDS simulator. GLFW/OpenGL stay on the main
// thread; this renderer owns a separate mjData, never the physics mjData.
#include <mujoco/mujoco.h>
#include <algorithm>
#include <array>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>
#ifdef OMNI_HAVE_VIEWER
#include <GLFW/glfw3.h>
#endif

struct ViewSnapshot {
  std::array<mjtNum,36> qpos{};
  std::array<mjtNum,35> qvel{};
  double time=0;
  bool active=false,paused=false;
};

class SimViewer {
public:
  explicit SimViewer(const mjModel* model,bool follow=false):model_(model) {
#ifdef OMNI_HAVE_VIEWER
    follow_=follow;
    glfwSetErrorCallback([](int code,const char* msg){std::cerr<<"GLFW "<<code<<": "<<msg<<'\n';});
    if(!glfwInit()) throw std::runtime_error("Cannot open a desktop display. Run --viewer in a local/remote desktop terminal; plain SSH needs a working graphical session.");
    glfwWindowHint(GLFW_SAMPLES,4);
    window_=glfwCreateWindow(1200,900,"OmniXtreme - G1 29-DoF - DDS Sim2Sim",nullptr,nullptr);
    if(!window_) {glfwTerminate();throw std::runtime_error("Cannot create MuJoCo OpenGL window; check DISPLAY and OpenGL drivers");}
    glfwMakeContextCurrent(window_);glfwSwapInterval(1);
    data_=mj_makeData(model_);
    mjv_defaultCamera(&camera_);mjv_defaultOption(&options_);mjv_defaultScene(&scene_);mjr_defaultContext(&context_);
    mjv_makeScene(model_,&scene_,2000);mjr_makeContext(model_,&context_,mjFONTSCALE_150);
    reset_camera();
    glfwSetWindowUserPointer(window_,this);
    glfwSetKeyCallback(window_,[](GLFWwindow* w,int key,int,int action,int){
      if(action!=GLFW_PRESS)return;
      if(key==GLFW_KEY_ESCAPE)glfwSetWindowShouldClose(w,GLFW_TRUE);
      if(key==GLFW_KEY_R)self(w)->reset_camera();
      if(key==GLFW_KEY_F) {auto* v=self(w);v->follow_=!v->follow_;v->camera_.type=v->follow_?mjCAMERA_TRACKING:mjCAMERA_FREE;}
    });
    glfwSetMouseButtonCallback(window_,[](GLFWwindow* w,int,int,int){
      glfwGetCursorPos(w,&self(w)->last_x_,&self(w)->last_y_);
    });
    glfwSetCursorPosCallback(window_,[](GLFWwindow* w,double x,double y){self(w)->move_mouse(x,y);});
    glfwSetScrollCallback(window_,[](GLFWwindow* w,double,double y){
      auto* v=self(w);mjv_moveCamera(v->model_,mjMOUSE_ZOOM,0,-.05*y,&v->scene_,&v->camera_);
    });
    std::cout<<"VIEWER_READY: native MuJoCo window; read-only state snapshots\n"<<std::flush;
#else
    throw std::runtime_error("Viewer was not built. Install libglfw3-dev libgl1-mesa-dev and run bash scripts/build.sh");
#endif
  }
  ~SimViewer() {
#ifdef OMNI_HAVE_VIEWER
    if(window_) {mjr_freeContext(&context_);mjv_freeScene(&scene_);mj_deleteData(data_);glfwDestroyWindow(window_);glfwTerminate();}
    std::cout<<"VIEWER_FRAMES="<<frames_<<'\n'<<std::flush;
#endif
  }
  SimViewer(const SimViewer&)=delete;
  SimViewer& operator=(const SimViewer&)=delete;
  bool draw(const ViewSnapshot& snapshot,const std::string& capture_path,double capture_at=.1) {
#ifdef OMNI_HAVE_VIEWER
    glfwPollEvents();if(glfwWindowShouldClose(window_))return false;
    std::copy(snapshot.qpos.begin(),snapshot.qpos.end(),data_->qpos);
    std::copy(snapshot.qvel.begin(),snapshot.qvel.end(),data_->qvel);
    data_->time=snapshot.time;
    mj_forward(model_,data_);
    int width,height;glfwGetFramebufferSize(window_,&width,&height);
    if(width==0 || height==0)return true;
    mjrRect viewport{0,0,width,height};
    mjv_updateScene(model_,data_,&options_,nullptr,&camera_,mjCAT_ALL,&scene_);
    mjr_render(viewport,&scene_,&context_);
    std::string status="Physics: "+std::to_string(snapshot.time).substr(0,5)+" s | "+(snapshot.paused?"Control stopped - PHYSICS PAUSED (not balancing)":(snapshot.active?"Policy tracking":"Waiting / damping"));
    mjr_overlay(mjFONT_NORMAL,mjGRID_TOPLEFT,viewport,"OmniXtreme | G1 29-DoF | DDS SIMULATION",status.c_str(),&context_);
    mjr_overlay(mjFONT_NORMAL,mjGRID_BOTTOMLEFT,viewport,"Left drag: rotate | Right drag: move | Scroll: zoom","R: reset camera | F: follow | Esc: stop | One finite trajectory",&context_);
    if(!capture_path.empty() && !captured_ && snapshot.active && snapshot.time>=capture_at) {
      std::vector<unsigned char> rgb(static_cast<size_t>(width)*height*3);
      mjr_readPixels(rgb.data(),nullptr,viewport,&context_);
      std::ofstream image(capture_path,std::ios::binary);
      if(!image)throw std::runtime_error("Cannot write viewer screenshot: "+capture_path);
      image<<"P6\n"<<width<<' '<<height<<"\n255\n";
      for(int row=height-1;row>=0;--row) image.write(reinterpret_cast<const char*>(rgb.data()+static_cast<size_t>(row)*width*3),width*3);
      captured_=true;std::cout<<"VIEWER_CAPTURED="<<capture_path<<'\n'<<std::flush;
    }
    glfwSwapBuffers(window_);++frames_;return true;
#else
    return false;
#endif
  }
private:
  const mjModel* model_;
#ifdef OMNI_HAVE_VIEWER
  static SimViewer* self(GLFWwindow* w){return static_cast<SimViewer*>(glfwGetWindowUserPointer(w));}
  void reset_camera() {
    camera_.type=follow_?mjCAMERA_TRACKING:mjCAMERA_FREE;camera_.trackbodyid=1;
    camera_.lookat[0]=0;camera_.lookat[1]=0;camera_.lookat[2]=.75;
    camera_.distance=2.6;camera_.azimuth=135;camera_.elevation=-18;
  }
  void move_mouse(double x,double y) {
    const double dx=x-last_x_,dy=y-last_y_;last_x_=x;last_y_=y;
    bool left=glfwGetMouseButton(window_,GLFW_MOUSE_BUTTON_LEFT)==GLFW_PRESS;
    bool right=glfwGetMouseButton(window_,GLFW_MOUSE_BUTTON_RIGHT)==GLFW_PRESS;
    bool middle=glfwGetMouseButton(window_,GLFW_MOUSE_BUTTON_MIDDLE)==GLFW_PRESS;
    if(!left && !right && !middle)return;
    int width,height;glfwGetWindowSize(window_,&width,&height);if(height<=0)return;
    bool shift=glfwGetKey(window_,GLFW_KEY_LEFT_SHIFT)==GLFW_PRESS || glfwGetKey(window_,GLFW_KEY_RIGHT_SHIFT)==GLFW_PRESS;
    mjtMouse action=right?(shift?mjMOUSE_MOVE_H:mjMOUSE_MOVE_V):(left?(shift?mjMOUSE_ROTATE_H:mjMOUSE_ROTATE_V):mjMOUSE_ZOOM);
    mjv_moveCamera(model_,action,dx/height,dy/height,&scene_,&camera_);
  }
  GLFWwindow* window_=nullptr;
  mjData* data_=nullptr;
  mjvCamera camera_{};mjvOption options_{};mjvScene scene_{};mjrContext context_{};
  double last_x_=0,last_y_=0;
  size_t frames_=0;
  bool captured_=false,follow_=false;
#endif
};
