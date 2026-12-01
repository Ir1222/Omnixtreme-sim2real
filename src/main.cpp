#include "FSM/CtrlFSM.h"
#include "FSM/State_Passive.h"
#include "FSM/State_FixStand.h"
#include "State_OmniXtreme.h"
#include <csignal>
#include <fstream>
#include <net/if.h>
#include <sys/file.h>
#include <fcntl.h>
#include <unistd.h>
std::unique_ptr<LowCmd_t> FSMState::lowcmd=nullptr;
std::shared_ptr<LowState_t> FSMState::lowstate=nullptr;
std::shared_ptr<Keyboard> FSMState::keyboard=nullptr;
static volatile std::sig_atomic_t stop_requested=0;
static void on_signal(int) {stop_requested=1;}
int main(int argc,char** argv) {
  try {
    namespace po=boost::program_options;
    po::options_description desc("OmniXtreme guarded controller");
    desc.add_options()("help,h","help")("config",po::value<std::string>()->required(),"independent deployment config")
      ("sim-autostart","simulation only: start finite reference after connection")
      ("hardware-arm","manual hardware mode, requires TTY confirmation and enabled config")
      ("duration",po::value<double>()->default_value(40),"maximum runtime seconds")
      ("trace",po::value<std::string>()->default_value("reports/raw/dds_trace.npz"),"capture state and timing")
      ("inject-stall-ms",po::value<int>()->default_value(0),"reserved simulation fault test");
    po::variables_map vm;po::store(po::parse_command_line(argc,argv,desc),vm);
    if(vm.count("help")){std::cout<<desc<<'\n';return 0;}po::notify(vm);
    auto cfgpath=std::filesystem::absolute(vm["config"].as<std::string>());
    param::proj_dir=cfgpath.parent_path().parent_path(); param::config=YAML::LoadFile(cfgpath.string());
    auto cfg=param::config["deployment"];
    auto mode=cfg["mode"].as<std::string>(),iface=cfg["interface"].as<std::string>();
    int domain=cfg["domain"].as<int>();
    bool sim=mode=="simulation";
    auto full_motion=param::config["FSM"]["OmniXtreme"]["sim_full_motion"];
    if(full_motion && full_motion.as<bool>() && (!sim || cfg["hardware_enabled"].as<bool>()))
      throw std::runtime_error("Full official motion profile is simulation-only; hardware is forbidden");
    if(sim) {
      if(iface!="lo" || domain!=42 || vm.count("hardware-arm")) throw std::runtime_error("Simulation requires lo/domain 42 and forbids hardware arm");
    } else {
      if(mode!="hardware" || !vm.count("hardware-arm") || !cfg["hardware_enabled"].as<bool>() || vm.count("sim-autostart") || !isatty(STDIN_FILENO))
        throw std::runtime_error("Hardware disabled: requires enabled config, --hardware-arm and interactive operator");
      if(iface=="lo" || !if_nametoindex(iface.c_str()) || domain!=0) throw std::runtime_error("Explicit hardware interface/domain required");
      std::cout<<"确认 G1 29-DoF、悬挂/防跌落保护、清空场地、急停可用、另一操作者在场、原厂运动服务已由操作者手动停止。\n"
               <<"首次测试仅低动态轨迹。此程序不会关闭原厂服务。输入 ARM G1 29 后才初始化 DDS: "<<std::flush;
      std::string answer;std::getline(std::cin,answer);
      if(answer!="ARM G1 29") throw std::runtime_error("Operator did not arm hardware");
    }
    if(vm["inject-stall-ms"].as<int>()) {
      if(!sim) throw std::runtime_error("Fault injection forbidden on hardware");
      param::config["FSM"]["OmniXtreme"]["test_stall_ms"]=vm["inject-stall-ms"].as<int>();
    }
    auto lockpath="/tmp/omnixtreme_"+std::to_string(domain)+"_"+iface+".lock";
    int lockfd=open(lockpath.c_str(),O_CREAT|O_RDWR,0600);
    if(lockfd<0 || flock(lockfd,LOCK_EX|LOCK_NB)) throw std::runtime_error("Another controller owns interface/domain");
    unitree::robot::ChannelFactory::Instance()->Init(domain,iface);
    std::atomic<bool> competing{false};
    auto probe=std::make_shared<unitree::robot::ChannelSubscriber<unitree_hg::msg::dds_::LowCmd_>>("rt/lowcmd");
    probe->InitChannel([&](const void*){competing=true;},1);
    std::this_thread::sleep_for(std::chrono::milliseconds(500));
    if(competing) throw std::runtime_error("Existing LowCmd publisher; refusing control");
    probe.reset();
    FSMState::lowstate=std::make_shared<LowState_t>(sim);
    FSMState::lowstate->set_timeout_ms(cfg["dds_timeout_ms"].as<unsigned>());
    FSMState::lowstate->wait_for_connection();
    FSMState::lowcmd=std::make_unique<LowCmd_t>();
    FSMState::lowcmd->msg_.mode_pr()=0;FSMState::lowcmd->msg_.mode_machine()=5;
    auto fsm=std::make_unique<CtrlFSM>(param::config["FSM"]);
    std::shared_ptr<State_OmniXtreme> policy;
    for(auto s:fsm->states) if(s->getStateString()=="OmniXtreme") policy=std::dynamic_pointer_cast<State_OmniXtreme>(s);
    if(!policy) throw std::runtime_error("Missing OmniXtreme state");
    policy->warmup();
    std::signal(SIGINT,on_signal);std::signal(SIGTERM,on_signal);
    std::cout<<"READY: L2+Up -> FixStand (wait >=3 seconds); R1+X -> finite OmniXtreme; L2+B -> latched damping\n"<<std::flush;
    if(sim && vm.count("sim-autostart")) fsm->requestState("OmniXtreme");
    using Clock=std::chrono::steady_clock;
    const auto begin=Clock::now();auto next=begin;
    std::vector<double> publish_ms;
    while(!stop_requested && std::chrono::duration<double>(Clock::now()-begin).count()<vm["duration"].as<double>()) {
      auto t=Clock::now();
      try {fsm->tick();} catch(const std::exception& e) {std::cerr<<"FSM error: "<<e.what()<<'\n';FSMState::fault=true;break;}
      publish_ms.push_back(std::chrono::duration<double,std::milli>(Clock::now()-t).count());
      if(policy->finished() || FSMState::fault) break;
      next+=std::chrono::milliseconds(1);
      if(Clock::now()>next+std::chrono::milliseconds(20)) {FSMState::fault=true;break;}
      std::this_thread::sleep_until(next);
    }
    policy->exit();
    // Continue damping while ORT cancellation completes. Never wait on a model
    // in the publishing loop. A hung driver is terminated after bounded grace.
    auto until=Clock::now()+std::chrono::seconds(2);
    do {FSMState::damping();FSMState::lowcmd->unlockAndPublish();std::this_thread::sleep_for(std::chrono::milliseconds(2));}
      while(Clock::now()<until && (!policy->worker_done() || Clock::now()<until-std::chrono::milliseconds(1500)));
    if(!policy->worker_done()) {std::cerr<<"Inference worker stuck; damping sent, terminating process\n";std::_Exit(3);}
    policy->join_worker();
    auto trace=vm["trace"].as<std::string>();std::filesystem::create_directories(std::filesystem::path(trace).parent_path());
    policy->save_trace(trace);
    std::ofstream timing(trace+".publish.csv");timing<<"publish_ms\n";for(auto x:publish_ms)timing<<x<<'\n';
    std::cout<<"STOP status="<<(FSMState::fault?"FAULT":(policy->finished()?"COMPLETE":"OPERATOR_STOP"))<<'\n';
    return FSMState::fault?2:0;
  } catch(const std::exception& e) {
    if(FSMState::lowcmd) {FSMState::damping();try{FSMState::lowcmd->unlockAndPublish();}catch(...){}}
    std::cerr<<"Refused/stopped: "<<e.what()<<'\n';return 1;
  }
}
