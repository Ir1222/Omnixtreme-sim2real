from common import *
import xml.etree.ElementTree as ET
import shutil

def main():
    sim=ROOT/'sim';sim.mkdir(exist_ok=True)
    upstream=ROOT/'vendor/unitree_mujoco/simulate/src'
    shutil.copy2(upstream/'param.h',sim/'param.h')
    c=(upstream/'unitree_sdk2_bridge.h').read_text()
    c=c.replace('        // lowcmd\n','        const bool stale=lowcmd->isTimeout();\n        // lowcmd\n',1)
    c=c.replace('''            for(int i(0); i<num_motor_; i++) {
                auto & m = lowcmd->msg_.motor_cmd()[i];''','''            auto command_copy=lowcmd->msg_;
            bool valid=command_copy.crc()==crc32_core(reinterpret_cast<uint32_t*>(&command_copy),(sizeof(command_copy)>>2)-1);
            for(const auto& motor:command_copy.motor_cmd()) valid=valid && std::isfinite(motor.q()) && std::isfinite(motor.dq()) && std::isfinite(motor.kp()) && std::isfinite(motor.kd()) && std::isfinite(motor.tau());
            for(int i(0); i<num_motor_; i++) {
                auto & m = lowcmd->msg_.motor_cmd()[i];''',1)
    c=c.replace('''                mj_data_->ctrl[i] = m.tau() +''','''                mj_data_->ctrl[i] = stale || !valid || m.mode()==0 ? -2.0*mj_data_->sensordata[i+num_motor_] : m.tau() +''',1)
    c=c.replace('        if(lowstate->trylock()) {','        if(publish_state_ && lowstate->trylock()) {',1)
    c=c.replace('    std::unique_ptr<HighState_t> highstate;','    bool publish_state_=true;\n    std::unique_ptr<HighState_t> highstate;',1)
    c=c.replace('lowstate->msg_.tick() = std::round(mj_data_->time / 1e-3);','static uint32_t tick=0; lowstate->msg_.tick() = ++tick;')
    c=c.replace('scene.find("23") != std::string::npos ? 4 : 5','0 /* explicit simulation marker */')
    # Do not publish secondary convenience topics with an unowned mutex.
    c=c.replace('if(wireless_controller->joystick) {','if(wireless_controller->joystick && wireless_controller->trylock()) {')
    c=c.replace('        bmsstate->unlockAndPublish();','        if(bmsstate->trylock()) bmsstate->unlockAndPublish();')
    (sim/'unitree_sdk2_bridge.h').write_text(c)
    # Fix the SDK timestamp data race in a project-local include overlay.
    header=ROOT/'include/unitree/dds_wrapper/common/Subscription.h';header.parent.mkdir(parents=True,exist_ok=True)
    s=(ROOT/'vendor/unitree_sdk2/include/unitree/dds_wrapper/common/Subscription.h').read_text()
    s=s.replace('''        last_update_time_ = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(mutex_);''','''        std::lock_guard<std::mutex> lock(mutex_);
        last_update_time_ = std::chrono::steady_clock::now();''')
    s=s.replace('''  bool isTimeout() {
    auto now''','''  bool isTimeout() {
    std::lock_guard<std::mutex> lock(mutex_);
    auto now''')
    header.write_text(s)
    # Sensor-only overlay on the official physics model, preserving all dynamics.
    tree=ET.parse(OFFICIAL/'robots/g1/no_hand.xml');root=tree.getroot()
    root.find('compiler').set('meshdir',str(OFFICIAL/'robots/g1/meshes/g1'))
    sensors=root.find('sensor');old=list(sensors);sensors.clear()
    actuators=list(root.find('actuator'))
    for kind in ['jointpos','jointvel','actuatorfrc']:
        for a in actuators:
            attrs={'joint':a.get('joint')} if kind!='actuatorfrc' else {'actuator':a.get('name')}
            attrs['name']=kind+'_'+a.get('name'); ET.SubElement(sensors,kind,attrs)
    for s in old:
        s.set('name',{'base_quat':'imu_quat','base_gyro':'imu_gyro','base_accel':'imu_acc'}.get(s.get('name'),s.get('name')))
        sensors.append(s)
    tree.write(ROOT/'artifacts/sim_official.xml')
    print('Prepared sensor overlay and patched upstream G1Bridge; physics thread owns mjData')
if __name__=='__main__':main()
