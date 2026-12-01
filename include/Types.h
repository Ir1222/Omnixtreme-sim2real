#pragma once
// Narrow, synchronized replacements for the SDK convenience wrappers. Wire types
// and CRC remain Unitree SDK2; no hardware discovery or service switching here.
#include <unitree/robot/channel/channel_subscriber.hpp>
#include <unitree/robot/channel/channel_publisher.hpp>
#include <unitree/idl/hg/LowState_.hpp>
#include <unitree/idl/hg/LowCmd_.hpp>
#include <unitree/dds_wrapper/common/crc.h>
#include <unitree/dds_wrapper/common/unitree_joystick.hpp>
#include <atomic>
#include <chrono>
#include <mutex>
#include <cmath>
#include <cstring>
#include <thread>
#include <stdexcept>
inline int64_t steady_ns() { return std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count(); }
class LowState_t {
public:
  using SharedPtr = std::shared_ptr<LowState_t>;
  using MsgType = unitree_hg::msg::dds_::LowState_;
  MsgType msg_{}; // Updated only by FSM pre_run; readers hold mutex_.
  std::mutex mutex_;
  unitree::common::UnitreeJoystick joystick;
  std::atomic<bool> invalid{false};
  std::atomic<int64_t> received_ns{0};
  std::atomic<uint64_t> received_count{0};
  explicit LowState_t(bool simulation) : simulation_(simulation) {
    sub_ = std::make_shared<unitree::robot::ChannelSubscriber<MsgType>>("rt/lowstate");
    sub_->InitChannel([this](const void* p) {
      const auto& m=*static_cast<const MsgType*>(p);
      auto copy=m;
      const auto crc=crc32_core(reinterpret_cast<uint32_t*>(&copy),(sizeof(copy)>>2)-1);
      if (m.crc()!=crc) { invalid=true; return; }
      double norm=0;
      for (auto v:m.imu_state().quaternion()) { if(!std::isfinite(v)) {invalid=true;return;} norm+=v*v; }
      if(norm<0.9 || norm>1.1 || (simulation_ ? m.mode_machine()!=0 : m.mode_machine()!=5)) {invalid=true;return;}
      for(auto v:m.imu_state().gyroscope()) if(!std::isfinite(v)){invalid=true;return;}
      for(int i=0;i<29;++i) if(!std::isfinite(m.motor_state()[i].q()) || !std::isfinite(m.motor_state()[i].dq())) {invalid=true;return;}
      std::lock_guard<std::mutex> lock(staging_mutex_);
      if(received_count && static_cast<int32_t>(m.tick()-staging_.tick())<=0) return;
      staging_=m;
      received_ns=steady_ns();
      ++received_count;
    },1);
  }
  void update() {
    std::scoped_lock lock(mutex_,staging_mutex_);
    msg_=staging_;
    unitree::common::REMOTE_DATA_RX remote{};
    std::memcpy(&remote,msg_.wireless_remote().data(),40);
    joystick.extract(remote);
  }
  bool isTimeout() const { return received_ns==0 || steady_ns()-received_ns.load()>timeout_ms_*1000000LL; }
  void set_timeout_ms(uint32_t t) {timeout_ms_=t;}
  bool isJoystickTimeout() const { return false; }
  void wait_for_connection() {
    auto until=steady_ns()+5000000000LL;
    while(isTimeout() && steady_ns()<until) std::this_thread::sleep_for(std::chrono::milliseconds(10));
    if(isTimeout() || invalid) throw std::runtime_error("DDS connection timeout or invalid G1 state");
    update();
  }
private:
  bool simulation_;
  uint32_t timeout_ms_=60;
  MsgType staging_{};
  std::mutex staging_mutex_;
  unitree::robot::ChannelSubscriberPtr<MsgType> sub_;
};
class LowCmd_t {
public:
  unitree_hg::msg::dds_::LowCmd_ msg_{}; // Single writer, synchronous snapshot publication.
  LowCmd_t():pub_("rt/lowcmd") {pub_.InitChannel();}
  void unlockAndPublish() {
    msg_.crc()=crc32_core(reinterpret_cast<uint32_t*>(&msg_),(sizeof(msg_)>>2)-1);
    if(!pub_.Write(msg_,0)) throw std::runtime_error("DDS LowCmd write failed");
  }
private:
  unitree::robot::ChannelPublisher<unitree_hg::msg::dds_::LowCmd_> pub_;
};
