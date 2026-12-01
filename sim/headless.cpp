// Headless driver of unitree_mujoco's G1Bridge. The bridge is called by the
// physics thread; optional main-thread viewer owns a separate mjData.
#include "unitree_sdk2_bridge.h"
#include "cnpy.h"
#include "viewer.h"
#include <csignal>
#include <fstream>
#include <thread>
#include <chrono>
static std::atomic<bool> stop_sim{false};
static_assert(std::atomic<bool>::is_always_lock_free,"Signal stop requires a lock-free atomic");
void sim_signal(int){stop_sim.store(true,std::memory_order_relaxed);}
int main(int argc,char** argv) {
  try {
    if(argc<6) throw std::runtime_error("Usage: unitree_mujoco_headless SCENE DEPLOY_YAML MOTION OUTPUT.csv DURATION [friction=1] [drop_after_s=-1] [--viewer [capture.ppm]] [--pause-on-release] [--follow]");
    bool show_viewer=false,pause_on_release=false,follow=false;std::string capture_path;double capture_at=.1;
    for(int i=8;i<argc;++i) {
      std::string option=argv[i];
      if(option=="--viewer")show_viewer=true;
      else if(option=="--pause-on-release")pause_on_release=true;
      else if(option=="--follow")follow=true;
      else if(option=="--capture-at" && i+1<argc)capture_at=std::stod(argv[++i]);
      else if(show_viewer && capture_path.empty() && option.rfind("--",0)!=0)capture_path=option;
      else throw std::runtime_error("Unknown simulator option: "+option);
    }
    // Intentionally no hardware-interface option.
    param::config.robot="g1";param::config.robot_scene=argv[1];param::config.use_joystick=0;param::config.print_scene_information=0;
    char error[2048]{};auto* m=mj_loadXML(argv[1],nullptr,error,sizeof(error));
    if(!m) throw std::runtime_error(error);auto* d=mj_makeData(m);m->opt.timestep=.004;
    if(m->nu!=29 || m->nq!=36 || m->nv!=35) throw std::runtime_error("Requires floating-base G1 29 DoF");
    for(int i=0;i<29;++i) {
      int joint=m->actuator_trnid[2*i];
      if(m->jnt_qposadr[joint]!=7+i || m->jnt_dofadr[joint]!=6+i || m->sensor_objid[i]!=joint || m->sensor_adr[i]!=i)
        throw std::runtime_error("Actuator/sensor order mismatch");
    }
    auto cfg=YAML::LoadFile(argv[2])["omnixtreme"];
    auto kp=cfg["p_gains"].as<std::vector<double>>(),kd=cfg["d_gains"].as<std::vector<double>>();
    auto fs=cfg["friction_fs"].as<std::vector<double>>(),fd=cfg["friction_fd"].as<std::vector<double>>(),va=cfg["friction_va"].as<std::vector<double>>();
    auto motion=cnpy::npz_load(argv[3]);
    const int perm[]={0,3,6,9,13,17,1,4,7,10,14,18,2,5,8,11,15,19,21,23,25,27,12,16,20,22,24,26,28};
    d->qpos[2]=.79;for(int i=0;i<4;++i)d->qpos[3+i]=motion.at("body_quat_w").data<float>()[i];
    for(int i=0;i<29;++i)d->qpos[7+i]=motion.at("joint_pos").data<float>()[perm[i]];
    mj_forward(m,d);
    // Match the official constructor's one initial step towards zero targets.
    for(int i=0;i<29;++i)d->ctrl[i]=-kp[i]*d->qpos[7+i]-kd[i]*d->qvel[6+i]-(fs[i]*std::tanh(d->qvel[6+i]/va[i])+fd[i]*d->qvel[6+i]);
    mj_step(m,d);mj_forward(m,d);
    std::unique_ptr<SimViewer> viewer;
    if(show_viewer)viewer=std::make_unique<SimViewer>(m,follow);
    unitree::robot::ChannelFactory::Instance()->Init(42,"lo");
    auto bridge=std::make_unique<G1Bridge>(m,d);bridge->lowcmd->set_timeout_ms(60);
    bool started=false,physics_paused=false;const bool friction=argc<7 || std::stoi(argv[6])!=0;
    const double drop_after=argc<8?-1:std::stod(argv[7]);
    std::ofstream out(argv[4]);out<<"wall_s,sim_s,root_z,tilt_z,command_active,physics_paused";for(int i=0;i<29;++i)out<<",q"<<i;out<<'\n';
    std::signal(SIGINT,sim_signal);std::signal(SIGTERM,sim_signal);
    using Clock=std::chrono::steady_clock;double duration=std::stod(argv[5]);
    ViewSnapshot snapshot;std::mutex view_mutex;
    auto update_snapshot=[&](bool active) {
      std::lock_guard<std::mutex> lock(view_mutex);
      std::copy_n(d->qpos,36,snapshot.qpos.begin());std::copy_n(d->qvel,35,snapshot.qvel.begin());
      snapshot.time=d->time;snapshot.active=active;snapshot.paused=physics_paused;
    };
    update_snapshot(false);
    std::cout<<"SIM_READY domain=42 interface=lo frozen_until_command=1\n"<<std::flush;
    auto physics=[&] {
    auto begin=Clock::now(),next=begin;
    while(!stop_sim) {
      double elapsed=std::chrono::duration<double>(Clock::now()-begin).count();if(elapsed>duration)break;
      bridge->publish_state_=drop_after<0 || elapsed<drop_after;
      bridge->run();
      bool command_active=false;
      {
        std::lock_guard<std::mutex> lock(bridge->lowcmd->mutex_);
        command_active=bridge->lowcmd->msg_.motor_cmd()[0].kp()>0;
        if(command_active) started=true;
      }
      if(pause_on_release && started && !command_active && !physics_paused) {
        physics_paused=true;
        std::cout<<"CONTROL_RELEASED: simulation physics paused; position control is off, this is not balance control\n"<<std::flush;
      }
      if(started && !physics_paused) {
        if(friction)for(int i=0;i<29;++i)d->ctrl[i]-=fs[i]*std::tanh(d->qvel[6+i]/va[i])+fd[i]*d->qvel[6+i];
        mj_step(m,d);mj_forward(m,d);
      }
      double tilt=1-2*(d->qpos[4]*d->qpos[4]+d->qpos[5]*d->qpos[5]);
      out<<elapsed<<','<<d->time<<','<<d->qpos[2]<<','<<tilt<<','<<command_active<<','<<physics_paused;for(int i=0;i<29;++i)out<<','<<d->qpos[7+i];out<<'\n';
      if(viewer)update_snapshot(command_active);
      next+=std::chrono::milliseconds(4);std::this_thread::sleep_until(next);
    }
    };
    if(viewer) {
      std::atomic<bool> physics_done{false};std::exception_ptr physics_error;
      std::thread worker([&]{try{physics();}catch(...){physics_error=std::current_exception();}physics_done=true;});
      try {
        while(!stop_sim && !physics_done) {
          ViewSnapshot copy;
          {std::lock_guard<std::mutex> lock(view_mutex);copy=snapshot;}
          if(!viewer->draw(copy,capture_path,capture_at)) {std::cout<<"VIEWER_CLOSED\n"<<std::flush;stop_sim=true;}
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
      } catch(...) {stop_sim=true;worker.join();throw;}
      stop_sim=true;worker.join();
      if(physics_error)std::rethrow_exception(physics_error);
    } else physics();
    // SDK publisher destructors stop their communication threads before mjData dies.
    bridge.reset();viewer.reset();mj_deleteData(d);mj_deleteModel(m);return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
