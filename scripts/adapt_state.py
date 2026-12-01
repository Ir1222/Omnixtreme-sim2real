"""Reproducible adaptation of the pinned third-party State_OmniXtreme.
Run only to regenerate src/State_OmniXtreme.cpp and include/State_OmniXtreme.h.
The observation builders and ONNX execution functions are retained, not reimplemented.
"""
from pathlib import Path
R=Path(__file__).resolve().parents[1]
S=R/'vendor/unitree_cpp_deploy/deploy/robots/g1'
h=(S/'include/State_OmniXtreme.h').read_text()
c=(S/'src/State_OmniXtreme.cpp').read_text()
h=h.replace('std::string state_string);','std::string state_string, std::shared_ptr<isaaclab::Articulation> robot = nullptr);',1)
h=h.replace('    void enter();','''    struct Snapshot {
        std::array<float,29> q{}, dq{}, noise{};
        std::array<float,4> quat{1,0,0,0};
        std::array<float,3> omega{}, gyro_noise{};
    };
    struct Result {
        std::vector<float> real, command, history, fk_pos, fk_rot, residual_obs;
        std::vector<float> base, residual, action, scaled, target, tau_ff;
        std::array<double,4> latency_ms{};
        double start_ms=0;
    };
    Result step(const Snapshot& state, std::size_t frame);
    void reset_replay();
    void warmup();
    void save_trace(const std::string& path) const;
    bool finished() const { return finished_.load(); }
    bool worker_done() const { return worker_done_.load(); }
    void join_worker() { if(policy_thread_.joinable()) policy_thread_.join(); }
    ~State_OmniXtreme() { exit(); join_worker(); }
    void enter();''',1)
h=h.replace('    std::filesystem::path policy_dir_;','''    std::shared_ptr<isaaclab::Articulation> injected_robot_;
    std::array<float,29> step_noise_{};
    std::vector<float> fk_pos_, fk_rot_;
    std::vector<float> noise_tape_, gyro_tape_;
    std::vector<Snapshot> trace_states_;
    std::vector<Result> trace_results_;
    std::atomic<bool> finished_{false}, worker_done_{true};
    std::atomic<int64_t> target_time_ns_{0}, inference_started_ns_{0};
    int test_stall_ms_=0;
    bool first_step_=true, sim_friction_=false, sim_full_motion_=false;
    double inference_deadline_ms_=20;
    Ort::RunOptions run_options_;
    std::filesystem::path policy_dir_;''',1)
c=c.replace('std::string state_string)\n: FSMState(state_mode, state_string)','std::string state_string, std::shared_ptr<isaaclab::Articulation> robot)\n: FSMState(state_mode, state_string), injected_robot_(std::move(robot))',1)
c=c.replace('std::make_shared<unitree::BaseArticulation<LowState_t::SharedPtr>>(FSMState::lowstate)','injected_robot_ ? injected_robot_ : std::make_shared<unitree::BaseArticulation<LowState_t::SharedPtr>>(FSMState::lowstate)',1)
c=c.replace('    load_policy_and_env(cfg);','''    sim_full_motion_=cfg["sim_full_motion"] ? cfg["sim_full_motion"].as<bool>() : false;
    if(sim_full_motion_) {
        const auto deployment=param::config["deployment"];
        if(deployment["mode"].as<std::string>()!="simulation" || deployment["interface"].as<std::string>()!="lo" ||
           deployment["domain"].as<int>()!=42 || deployment["hardware_enabled"].as<bool>())
            throw std::runtime_error("Full official motion profile is simulation-only; hardware is forbidden");
        spdlog::warn("SIMULATION ONLY: full reference permits fast/inverted poses; hardware low-dynamics guards remain unchanged");
    }
    load_policy_and_env(cfg);''',1)
c=c.replace('    load_key_config(cfg);','''    // No trajectory mutation from a concurrent gamepad thread; one finite run.
    auto noise=cnpy::npz_load((param::proj_dir/cfg["noise_file"].as<std::string>()).string());
    noise_tape_=to_float_vector(noise.at("initial_noise"));
    gyro_tape_=to_float_vector(noise.at("gyro_noise"));
    if(noise_tape_.size()/29 < trajectories_[0].ref_joint_pos_frames.size() || gyro_tape_.size()/3 < trajectories_[0].ref_joint_pos_frames.size())
        throw std::runtime_error("Noise tape is shorter than motion");
    sim_friction_=cfg["sim_friction"].as<bool>();
    test_stall_ms_=cfg["test_stall_ms"] ? cfg["test_stall_ms"].as<int>() : 0;
    if(test_stall_ms_ && param::config["deployment"]["mode"].as<std::string>()!="simulation") throw std::runtime_error("Fault injection is simulation-only");
    inference_deadline_ms_=cfg["inference_deadline_ms"].as<double>();
    registered_checks.insert(registered_checks.begin(), { [this]{return finished_.load() || FSMState::fault.load();}, FSMStringMap.right.at("Passive") });''',1)
# Explicit backend; never silently fall back when CUDA was requested.
c=c.replace('''        OrtCUDAProviderOptions cuda_options{};
        cuda_options.device_id = device_id;
        status = api.SessionOptionsAppendExecutionProvider_CUDA(options, &cuda_options);''','''        OrtCUDAProviderOptionsV2* cuda_options=nullptr;
        Ort::ThrowOnError(api.CreateCUDAProviderOptions(&cuda_options));
        const auto device=std::to_string(device_id);
        const char* keys[]={"device_id","use_tf32","arena_extend_strategy"};
        const char* values[]={device.c_str(),"0","kSameAsRequested"};
        Ort::ThrowOnError(api.UpdateCUDAProviderOptions(cuda_options,keys,values,3));
        status=api.SessionOptionsAppendExecutionProvider_CUDA_V2(options,cuda_options);
        api.ReleaseCUDAProviderOptions(cuda_options);''')
c=c.replace('    base_session_options_.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED);','''    base_session_options_.SetIntraOpNumThreads(1);
    base_session_options_.SetInterOpNumThreads(1);
    residual_session_options_.SetIntraOpNumThreads(1);
    residual_session_options_.SetInterOpNumThreads(1);
    base_session_options_.SetGraphOptimizationLevel(ORT_ENABLE_ALL);''',1)
c=c.replace('residual_session_options_.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED)','residual_session_options_.SetGraphOptimizationLevel(ORT_ENABLE_ALL)')
c=c.replace('    fk_session_options.SetGraphOptimizationLevel(ORT_ENABLE_EXTENDED);','''    fk_session_options.SetIntraOpNumThreads(1);
    fk_session_options.SetInterOpNumThreads(1);
    fk_session_options.SetGraphOptimizationLevel(ORT_ENABLE_ALL);''')
c=c.replace('    const auto base_model_path =','''    if(prefer_cuda && (base_provider==OnnxExecProvider::CPU || residual_provider==OnnxExecProvider::CPU || fk_provider==OnnxExecProvider::CPU))
        throw std::runtime_error("Requested GPU execution provider is unavailable");
    const auto base_model_path =''',1)
# Explicit upstream checkpoint directory, independent of motion/PD resources.
c=c.replace('    const auto deploy_rel =', '''    // Resource directory (motion/PD config) is separate from upstream checkpoints.
    const bool explicit_checkpoints=static_cast<bool>(cfg["checkpoint_dir"]);
    const auto checkpoint_dir=explicit_checkpoints ? param::proj_dir/cfg["checkpoint_dir"].as<std::string>() : policy_dir_;
    const auto deploy_rel =''',1)
for name in ['base_policy_trt.onnx','residual_policy.onnx','fk_trt.onnx']:
    c=c.replace(f': "exported/{name}";',f': (explicit_checkpoints ? "{name}" : "exported/{name}");',1)
for role in ['base','residual','fk']:
    c=c.replace(f'(policy_dir_ / {role}_model_rel).string()',f'std::filesystem::canonical(checkpoint_dir / {role}_model_rel).string()',1)
# Correct history shape validation (fixed official models).
c=c.replace('    history_length_ = std::max', '''    if(dof_!=29 || real_obs_dim_!=90 || command_obs_dim_!=64 || history_obs_dim_!=1350)
        throw std::runtime_error("Unsupported model semantics: require 29/90/64/15x90");
    if(base_input_names_str_!=std::vector<std::string>{"real_obs","command_obs","real_historical_obs_raw","initial_noise"} ||
       base_output_names_str_!=std::vector<std::string>{"action"} || residual_input_name_!="obs" ||
       residual_output_names_str_!=std::vector<std::string>{"actions"} || fk_output_names_str_!=std::vector<std::string>{"pos","rot"})
        throw std::runtime_error("Unexpected ONNX input/output contract");
    history_length_ = std::max''',1)
c=c.replace('    loop_trajectory_ = cfg["loop_trajectory"] ? cfg["loop_trajectory"].as<bool>() : true;', '''    loop_trajectory_ = false;
    if(cfg["loop_trajectory"] && cfg["loop_trajectory"].as<bool>()) throw std::runtime_error("Loop playback disabled");
    if(q_target_lpf_alpha_!=1 || tau_ff_lpf_alpha_!=1 || waist_q_target_lpf_alpha_!=1 || waist_tau_ff_lpf_alpha_!=1)
        throw std::runtime_error("LPF changes parity; this deployment requires alpha=1");''')
c=c.replace('    last_action_.assign(dof_, 0.0f);','''    if(dof_!=29 || residual_scale_!=1.f || std::abs(env_->step_dt-.02f)>1e-7f) throw std::runtime_error("Only official 29 DoF/50 Hz/residual gain 1 semantics supported");
    for(size_t i=0;i<dof_;++i) {
        if(env_->robot->data.joint_ids_map[i]!=float(i)) throw std::runtime_error("Require verified URDF-to-SDK identity mapping");
        // Preserve the known official X1 ordering anomaly, including X2<X1 at
        // index 7. The official formula explicitly floors that denominator.
        if(!(p_gains_[i]>0) || !(d_gains_[i]>=0) || !(x2_[i]>0) || !(x1_[i]>=0) || !(va_[i]>0) || !(joint_pos_lower_limit_[i]<joint_pos_upper_limit_[i])) throw std::runtime_error("Invalid actuator parameters");
    }
    last_action_.assign(dof_, 0.0f);''',1)
c=c.replace('    return values;','    for(auto v:values) if(!std::isfinite(v)) throw std::runtime_error("Nonfinite config parameter");\n    return values;',1)
c=c.replace('        const auto frame_count = joint_pos_shape[0];','''        const auto frame_count = joint_pos_shape[0];
        if(frame_count<2 || joint_vel_shape[0]!=frame_count || body_quat_shape[0]!=frame_count)
            throw std::runtime_error("Inconsistent/empty motion frame counts");''',1)
# Remove unsafe lifecycle and warmup; append audited implementation from separate source.
start=c.index('void State_OmniXtreme::enter()')
end=c.index('std::vector<float> State_OmniXtreme::build_real_obs',start)
c=c[:start]+c[end:]
# FK yaw offset follows official quaternion-difference calibration, including its first-cycle behavior.
c=c.replace('quat_to_yaw(env_->robot->data.root_quat_w.normalized()) - initial_yaw_offset_', 'quat_to_yaw(env_->robot->data.root_quat_w.normalized()) - (first_step_ ? 0.0f : initial_yaw_offset_)')
c=c.replace('    const float* rot_data = fk_outputs[1].GetTensorMutableData<float>();','''    fk_pos_.assign(fk_outputs[0].GetTensorData<float>(),fk_outputs[0].GetTensorData<float>()+3);
    fk_rot_.assign(fk_outputs[1].GetTensorData<float>(),fk_outputs[1].GetTensorData<float>()+4);
    const float* rot_data = fk_outputs[1].GetTensorMutableData<float>();''')
c=c.replace('''            for (auto& v : input_buffers.back())
            {
                v = normal_dist_(rng_);
            }''','''            if(dim!=29) throw std::runtime_error("initial_noise shape mismatch");
            std::copy(step_noise_.begin(),step_noise_.end(),input_buffers.back().begin());''')
c=c.replace('Ort::RunOptions{nullptr}', 'run_options_')
# Joint position clipping was a third-party modification. Envelope remains in step.
c=c.replace('    return clamp_vec(q, joint_pos_lower_limit_, joint_pos_upper_limit_);','    return q;')
start=c.index('void State_OmniXtreme::handle_gamepad_events()')
end=c.index('std::vector<float> State_OmniXtreme::to_float_vector',start)
c=c[:start]+c[end:]
c=c.replace('    return std::vector<float>(data_ptr, data_ptr + count);','''    std::vector<float> result(data_ptr,data_ptr+count);
    if(array.fortran_order) throw std::runtime_error("Require C-contiguous NPZ arrays; use import_motion.py");
    for(auto v:result) if(!std::isfinite(v)) throw std::runtime_error("Nonfinite NPZ data");
    return result;''')
c+='\n#include "State_OmniXtreme_runtime.inc"\n'
(R/'include/State_OmniXtreme.h').write_text(h)
(R/'src/State_OmniXtreme.cpp').write_text(c)
