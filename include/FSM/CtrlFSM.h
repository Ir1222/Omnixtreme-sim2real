#pragma once
// Adapted from unitree_cpp_deploy CtrlFSM: same registry and states, single
// scheduling owner, fault priority before publication, no destructor/thread race.
#include "FSM/FSMState.h"
class CtrlFSM {
public:
  explicit CtrlFSM(YAML::Node cfg) {
    for(auto item:cfg["_"]) FSMStringMap.insert({item.second["id"].as<int>(),item.first.as<std::string>()});
    for(auto item:cfg["_"]) {
      auto name=item.first.as<std::string>();
      auto type=item.second["type"]?item.second["type"].as<std::string>():name;
      states.push_back(getFsmMap().at("State_"+type)(item.second["id"].as<int>(),name));
    }
    currentState=states.front(); currentState->enter(); entered_ns_=steady_ns();
  }
  void requestState(const std::string& name) {requested_=FSMStringMap.right.at(name);}
  void tick() {
    currentState->pre_run();
    int next=requested_; requested_=0;
    if(FSMState::lowstate->isTimeout() || FSMState::lowstate->invalid) FSMState::fault=true;
    // L2+B is a latched software emergency stop, independent of current state.
    if(FSMState::lowstate->joystick.LT.pressed && FSMState::lowstate->joystick.B.pressed) FSMState::fault=true;
    if(FSMState::fault) next=FSMStringMap.right.at("Passive");
    else if(!next) for(auto& check:currentState->registered_checks) if(check.first()) {next=check.second;break;}
    if(!FSMState::fault && next==FSMStringMap.right.at("OmniXtreme") && param::config["deployment"]["mode"].as<std::string>()=="hardware") {
      bool ready=currentState->getStateString()=="FixStand" && steady_ns()-entered_ns_>=3000000000LL;
      auto target=param::config["FSM"]["FixStand"]["qs"].as<std::vector<std::vector<float>>>().back();
      for(size_t i=0;i<29;++i) ready=ready && std::abs(FSMState::lowstate->msg_.motor_state()[i].q()-target[i])<.25f && std::abs(FSMState::lowstate->msg_.motor_state()[i].dq())<1.f;
      if(!ready) {spdlog::warn("OmniXtreme entry refused: complete FixStand and reach the reference start pose first");next=0;}
    }
    if(next && next!=currentState->getState()) for(auto& s:states) if(s->isState(next)) {
      currentState->exit(); currentState=s; currentState->enter();entered_ns_=steady_ns();
      spdlog::info("FSM -> {}",currentState->getStateString()); break;
    }
    if(FSMState::fault) FSMState::damping(); else currentState->run();
    currentState->post_run();
  }
  std::string current() const {return currentState->getStateString();}
  void stop() {currentState->exit(); FSMState::damping(); FSMState::lowcmd->unlockAndPublish();}
  std::vector<std::shared_ptr<BaseState>> states;
private:
  int requested_=0;
  int64_t entered_ns_=0;
  std::shared_ptr<BaseState> currentState;
};
