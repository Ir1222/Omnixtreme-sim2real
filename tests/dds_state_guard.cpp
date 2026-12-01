#include "Types.h"
#include <iostream>
#include <limits>
// Publishes synthetic LowState only on lo/domain 43. Never publishes LowCmd.
int main() {
  try {
    unitree::robot::ChannelFactory::Instance()->Init(43,"lo");
    LowState_t sub(true);sub.set_timeout_ms(60);
    unitree::robot::ChannelPublisher<LowState_t::MsgType> pub("rt/lowstate");pub.InitChannel();
    LowState_t::MsgType m{};m.imu_state().quaternion()[0]=1;m.mode_machine()=0;m.tick()=1;
    auto send=[&](bool good=true) {
      m.crc()=crc32_core(reinterpret_cast<uint32_t*>(&m),(sizeof(m)>>2)-1);
      if(!good)m.crc()^=1;pub.Write(m,0);
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    };
    for(int i=0;i<300 && !sub.received_count;++i)send();
    if(!sub.received_count || sub.invalid)throw std::runtime_error("Valid state not received");
    for(int i=0;i<20;++i)send();
    if(!sub.isTimeout())throw std::runtime_error("Duplicate tick incorrectly refreshed timeout");
    m.tick()=2;send();
    if(sub.isTimeout())throw std::runtime_error("Fresh tick not accepted");
    m.tick()=3;m.motor_state()[0].q()=std::numeric_limits<float>::quiet_NaN();send();
    if(!sub.invalid)throw std::runtime_error("NaN state accepted");
    sub.invalid=false;m.motor_state()[0].q()=0;m.tick()=4;send(false);
    if(!sub.invalid)throw std::runtime_error("Bad CRC accepted");
    sub.invalid=false;m.tick()=5;m.mode_machine()=5;send();
    if(!sub.invalid)throw std::runtime_error("Hardware mode accepted in simulation");
    std::cout<<"PASS: valid packet, duplicate tick timeout, NaN, CRC, mode mismatch; lo/domain 43 only\n";return 0;
  } catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
}
