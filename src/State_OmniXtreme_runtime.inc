// Runtime and replay boundary for the retained State_OmniXtreme implementation.
// Policy state belongs exclusively to the inference thread. FSM only reads a
// complete, timestamped target under target_mtx_. Faults latch until restart.
#include <fstream>

void State_OmniXtreme::reset_replay() {
    reset_tracking_state(true);
    first_step_=true;
    total_steps_=0;
    initial_yaw_offset_=0;
    trace_states_.clear(); trace_results_.clear();
    trace_states_.reserve(trajectories_[0].ref_joint_pos_frames.size());
    trace_results_.reserve(trajectories_[0].ref_joint_pos_frames.size());
}

State_OmniXtreme::Result State_OmniXtreme::step(const Snapshot& s, size_t frame) {
    using Clock=std::chrono::steady_clock;
    auto start=Clock::now();
    if(frame>=trajectories_.at(0).ref_joint_pos_frames.size()) throw std::runtime_error("Motion ended");
    auto finite=[](const auto& a){ for(auto x:a) if(!std::isfinite(x)) throw std::runtime_error("NaN/Inf input or inference output"); };
    finite(s.q); finite(s.dq); finite(s.quat); finite(s.omega); finite(s.noise); finite(s.gyro_noise);
    Eigen::Quaternionf quat(s.quat[0],s.quat[1],s.quat[2],s.quat[3]);
    if(quat.norm()<0.95f || quat.norm()>1.05f) throw std::runtime_error("Invalid quaternion norm");
    env_->robot->data.joint_pos=Eigen::Map<const Eigen::VectorXf>(s.q.data(),29);
    env_->robot->data.joint_vel=Eigen::Map<const Eigen::VectorXf>(s.dq.data(),29);
    env_->robot->data.root_quat_w=quat.normalized();
    for(int i=0;i<3;++i) env_->robot->data.root_ang_vel_b[i]=s.omega[i]+s.gyro_noise[i];
    step_noise_=s.noise;
    if(first_step_) {
        auto diff=trajectories_[0].ref_root_quat_frames[0]*quat.normalized().conjugate();
        initial_yaw_offset_=-quat_to_yaw(diff);
    }
    Result r;
    r.start_ms=std::chrono::duration<double,std::milli>(start.time_since_epoch()).count();
    auto t=Clock::now();
    r.command=build_command_obs(trajectories_[0],frame);
    auto t1=Clock::now();
    r.fk_pos=fk_pos_; r.fk_rot=fk_rot_;
    r.real=build_real_obs({}); r.history=build_history_obs(r.real);
    auto t2=Clock::now();
    r.base=infer_base_action(r.real,r.command,r.history);
    auto t3=Clock::now();
    finite(r.base);
    r.residual_obs=build_residual_obs(r.real,r.command,r.base);
    auto t4=Clock::now();
    r.residual=infer_residual_action(r.residual_obs);
    auto t5=Clock::now();
    finite(r.residual);
    r.action.resize(29);
    for(int i=0;i<29;++i) r.action[i]=r.base[i]+residual_scale_*r.residual[i];
    r.scaled=compute_q_target(r.action); r.target=r.scaled; r.tau_ff.assign(29,0);
    for(int i=0;i<29;++i) {
        float dq=s.dq[i],v=std::abs(dq),over=std::max(v-x1_[i],0.f);
        float pos=v<=1e-2f?y2_[i]:(dq>=0?y1_[i]:y2_[i]);
        float neg=v<=1e-2f?-y2_[i]:(dq>=0?-y2_[i]:-y1_[i]);
        float denom=std::max(x2_[i]-x1_[i],1e-6f);
        float high=std::max(pos-pos/denom*over,0.f),low=std::min(neg+(-neg)/denom*over,0.f);
        r.target[i]=std::clamp(r.target[i],(low+d_gains_[i]*dq)/p_gains_[i]+s.q[i],(high+d_gains_[i]*dq)/p_gains_[i]+s.q[i]);
        if(sim_friction_) r.tau_ff[i]=-(fs_[i]*std::tanh(dq/va_[i])+fd_[i]*dq);
    }
    finite(r.command); finite(r.fk_pos); finite(r.fk_rot); finite(r.target);
    last_action_=r.action; last_base_action_=r.base; first_step_=false; ++total_steps_;
    auto ms=[](auto a,auto b){return std::chrono::duration<double,std::milli>(b-a).count();};
    r.latency_ms={ms(t,t1),ms(t2,t3),ms(t4,t5),ms(start,Clock::now())};
    return r;
}

void State_OmniXtreme::warmup() {
    Snapshot s;
    const auto& q=trajectories_[0].ref_joint_pos_frames[0];
    std::copy(q.begin(),q.end(),s.q.begin());
    for(int i=0;i<30;++i) {
        std::copy_n(noise_tape_.data()+i*29,29,s.noise.begin());
        step(s,1);
    }
    reset_replay(); // Warmup must not become an observation or previous action.
}

void State_OmniXtreme::enter() {
    if(!worker_done_ || finished_ || FSMState::fault) { FSMState::fault=true; return; }
    join_worker(); reset_replay();
    run_options_.UnsetTerminate();
    env_->robot->update();
    {
        std::lock_guard<std::mutex> lock(target_mtx_);
        latest_q_target_.assign(env_->robot->data.joint_pos.data(),env_->robot->data.joint_pos.data()+29);
        latest_tau_ff_.assign(29,0);
    }
    target_time_ns_=steady_ns();
    worker_done_=false; policy_thread_running_=true;
    policy_thread_=std::thread([this] {
        using Clock=std::chrono::steady_clock;
        auto next=Clock::now();
        try {
            for(size_t frame=1;frame<trajectories_[0].ref_joint_pos_frames.size() && policy_thread_running_;++frame) {
                const auto cycle_start=Clock::now();
                inference_started_ns_=steady_ns();
                if(frame==10 && test_stall_ms_>0) std::this_thread::sleep_for(std::chrono::milliseconds(test_stall_ms_));
                if(FSMState::lowstate->isTimeout() || FSMState::fault) throw std::runtime_error("State timeout/fault before inference");
                env_->robot->update();
                Snapshot s;
                std::copy_n(env_->robot->data.joint_pos.data(),29,s.q.begin());
                std::copy_n(env_->robot->data.joint_vel.data(),29,s.dq.begin());
                std::copy_n(env_->robot->data.root_ang_vel_b.data(),3,s.omega.begin());
                const auto q=env_->robot->data.root_quat_w;
                s.quat={q.w(),q.x(),q.y(),q.z()};
                if(!sim_full_motion_) {
                    if((q*Eigen::Vector3f::UnitZ()).z()<0.54f) throw std::runtime_error("Tilt guard");
                    for(int j=0;j<29;++j) if(s.q[j]<joint_pos_lower_limit_[j]-.15f || s.q[j]>joint_pos_upper_limit_[j]+.15f) throw std::runtime_error("Measured joint limit");
                    for(float v:s.dq) if(std::abs(v)>5.f) throw std::runtime_error("Low-dynamics joint speed guard (5 rad/s)");
                }
                std::copy_n(noise_tape_.data()+frame*29,29,s.noise.begin());
                std::copy_n(gyro_tape_.data()+frame*3,3,s.gyro_noise.begin());
                auto r=step(s,frame);
                r.latency_ms[3]=std::chrono::duration<double,std::milli>(Clock::now()-cycle_start).count();
                if(r.latency_ms[3]>inference_deadline_ms_) {
                    trace_states_.push_back(s);trace_results_.push_back(r);
                    throw std::runtime_error("Inference deadline exceeded; late result discarded");
                }
                if(!policy_thread_running_ || FSMState::fault || FSMState::lowstate->isTimeout()) break;
                {
                    std::lock_guard<std::mutex> lock(target_mtx_);
                    latest_q_target_=r.target; latest_tau_ff_=r.tau_ff;
                    target_time_ns_=steady_ns();
                }
                r.start_ms=std::chrono::duration<double,std::milli>(cycle_start.time_since_epoch()).count();
                r.latency_ms[3]=std::chrono::duration<double,std::milli>(Clock::now()-cycle_start).count();
                trace_states_.push_back(s);trace_results_.push_back(r);
                inference_started_ns_=0;
                next+=std::chrono::milliseconds(20);
                std::this_thread::sleep_until(next);
                if(Clock::now()>next+std::chrono::milliseconds(20)) throw std::runtime_error("Control scheduler overrun");
            }
            if(policy_thread_running_) finished_=true;
        } catch(const std::exception& e) {
            if(policy_thread_running_) {spdlog::error("OmniXtreme stopped: {}",e.what()); FSMState::fault=true;}
        } catch(...) { FSMState::fault=true; }
        inference_started_ns_=0;policy_thread_running_=false; worker_done_=true;
    });
}

void State_OmniXtreme::run() {
    auto inference_start=inference_started_ns_.load();
    if(finished_ || FSMState::fault || steady_ns()-target_time_ns_.load()>40000000LL || (inference_start && steady_ns()-inference_start>static_cast<int64_t>(inference_deadline_ms_*1e6))) {
        if(!finished_) FSMState::fault=true;
        FSMState::damping(); return;
    }
    std::lock_guard<std::mutex> lock(target_mtx_);
    for(size_t i=0;i<29;++i) {
        auto& m=lowcmd->msg_.motor_cmd()[static_cast<int>(env_->robot->data.joint_ids_map[i])];
        m.mode()=1; m.q()=latest_q_target_[i]; m.dq()=0; m.kp()=p_gains_[i]; m.kd()=d_gains_[i]; m.tau()=latest_tau_ff_[i];
    }
}
void State_OmniXtreme::exit() {
    policy_thread_running_=false;
    run_options_.SetTerminate(); // ORT cooperative cancellation; FSM never joins here.
}

void State_OmniXtreme::save_trace(const std::string& path) const {
    if(!worker_done_) throw std::runtime_error("Cannot serialize a live worker trace");
    const size_t n=trace_results_.size();
    if(!n) return;
    auto save=[&](const std::string& name,auto getter,size_t width) {
        std::vector<float> v;v.reserve(n*width);
        for(size_t i=0;i<n;++i) { auto x=getter(i);v.insert(v.end(),x.begin(),x.end()); }
        cnpy::npz_save(path,name,v.data(),{n,width},name=="q"?"w":"a");
    };
    save("q",[&](size_t i){return trace_states_[i].q;},29);
    save("dq",[&](size_t i){return trace_states_[i].dq;},29);
    save("quat",[&](size_t i){return trace_states_[i].quat;},4);
    save("omega",[&](size_t i){return trace_states_[i].omega;},3);
    save("initial_noise",[&](size_t i){return trace_states_[i].noise;},29);
    save("gyro_noise",[&](size_t i){return trace_states_[i].gyro_noise;},3);
    save("target",[&](size_t i){return trace_results_[i].target;},29);
    save("latency_ms",[&](size_t i){return trace_results_[i].latency_ms;},4);
    std::vector<double> starts;for(const auto& r:trace_results_)starts.push_back(r.start_ms);
    cnpy::npz_save(path,"cycle_start_ms",starts.data(),{n},"a");
}
