#pragma once
// Adapted from unitree_cpp_deploy/deploy/include/FSM/FSMState.h (MIT).
#include "Types.h"
#include "param.h"
#include "FSM/BaseState.h"
#include "isaaclab/devices/keyboard/keyboard.h"
#include "unitree_joystick_dsl.hpp"
class FSMState : public BaseState {
public:
  FSMState(int state,std::string name):BaseState(state,name) {
    auto transitions=param::config["FSM"][name]["transitions"];
    if(transitions) for(auto item:transitions) {
      auto target=item.first.as<std::string>();
      unitree::common::dsl::Parser parser(item.second.as<std::string>());
      auto ast=parser.Parse(); auto fn=unitree::common::dsl::Compile(*ast);
      registered_checks.emplace_back([fn]{return fn(lowstate->joystick);},FSMStringMap.right.at(target));
    }
  }
  void pre_run() override { lowstate->update(); }
  static void damping() {
    for(size_t i=0;i<lowcmd->msg_.motor_cmd().size();++i) {
      auto& m=lowcmd->msg_.motor_cmd()[i];
      m.mode()=i<29 ? 1:0; m.q()=0; m.dq()=0; m.kp()=0; m.kd()=i<29?2.0f:0; m.tau()=0;
    }
  }
  void post_run() override {
    for(auto& m:lowcmd->msg_.motor_cmd())
      if(!std::isfinite(m.q()) || !std::isfinite(m.dq()) || !std::isfinite(m.kp()) || !std::isfinite(m.kd()) || !std::isfinite(m.tau())) fault=true;
    if(fault || lowstate->isTimeout() || lowstate->invalid) {fault=true; damping();}
    lowcmd->unlockAndPublish();
  }
  static inline std::atomic<bool> fault{false};
  static std::unique_ptr<LowCmd_t> lowcmd;
  static std::shared_ptr<LowState_t> lowstate;
  static std::shared_ptr<Keyboard> keyboard;
};
