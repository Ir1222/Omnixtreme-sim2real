#include "State_OmniXtreme.h"
#include "cnpy.h"
#include <iostream>
std::unique_ptr<LowCmd_t> FSMState::lowcmd=nullptr;
std::shared_ptr<LowState_t> FSMState::lowstate=nullptr;
std::shared_ptr<Keyboard> FSMState::keyboard=nullptr;
int main(int argc,char** argv) {
  try {
    if(argc!=4) throw std::runtime_error("Usage: omni_replay CONFIG FIXTURE.npz OUTPUT.npz");
    param::proj_dir=std::filesystem::absolute(argv[1]).parent_path().parent_path();
    param::config=YAML::LoadFile(argv[1]);
    FSMStringMap.insert({1,"Passive"});FSMStringMap.insert({3,"OmniXtreme"});
    auto robot=std::make_shared<isaaclab::Articulation>();
    robot->data.root_quat_w=Eigen::Quaternionf::Identity();
    State_OmniXtreme policy(3,"OmniXtreme",robot);
    policy.warmup();
    auto data=cnpy::npz_load(argv[2]);
    const size_t n=data.at("q").shape.at(0);
    auto validate=[&](const std::string& key,size_t width) {
      const auto& a=data.at(key);
      if(a.word_size!=4 || a.fortran_order || a.shape!=std::vector<size_t>{n,width}) throw std::runtime_error("Fixture shape/dtype/layout: "+key);
    };
    for(auto key:{"q","dq","initial_noise"}) validate(key,29);
    validate("quat",4);validate("omega",3);validate("gyro_noise",3);
    std::map<std::string,std::vector<float>> out;
    auto append=[&](std::string key,const auto& v){out[key].insert(out[key].end(),v.begin(),v.end());};
    for(size_t i=0;i<n;++i) {
      State_OmniXtreme::Snapshot s;
      auto copy=[&](std::string key,auto& dst){std::copy_n(data.at(key).data<float>()+i*dst.size(),dst.size(),dst.begin());};
      copy("q",s.q);copy("dq",s.dq);copy("quat",s.quat);copy("omega",s.omega);copy("gyro_noise",s.gyro_noise);copy("initial_noise",s.noise);
      auto r=policy.step(s,i+1);
      append("real_obs",r.real);append("command_obs",r.command);append("history",r.history);append("fk_pos",r.fk_pos);append("fk_rot",r.fk_rot);
      append("base",r.base);append("residual_obs",r.residual_obs);append("residual",r.residual);append("action",r.action);append("scaled",r.scaled);append("target",r.target);append("latency_ms",r.latency_ms);
    }
    bool first=true;
    for(const auto& [key,v]:out) {cnpy::npz_save(argv[3],key,v.data(),{n,v.size()/n},first?"w":"a");first=false;}
    std::cout<<"Replayed "<<n<<" frames without DDS initialization\n";
    return 0;
  } catch(const std::exception& e) {std::cerr<<e.what()<<'\n'; return 1;}
}
