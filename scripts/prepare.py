"""Generate independent configs, deterministic noise tape and a static smoke motion.
Official model bytes and official sources are never written by this script.
"""
from common import *
import argparse, subprocess, yaml, mujoco
from verify_assets import verify

def prepare(frames=1001):
    verify()
    repos=json.loads((ROOT/'repos.lock.json').read_text())
    for name,entry in repos.items():
        actual=subprocess.check_output(['git','-C',str(ROOT/'vendor'/name),'rev-parse','HEAD'],text=True).strip()
        if actual!=entry['commit']:raise RuntimeError('Repository revision mismatch: '+name)
    policy=ROOT/'artifacts/policy'; (policy/'exported').mkdir(parents=True,exist_ok=True)
    (policy/'params').mkdir(exist_ok=True)
    # Checkpoints are loaded directly from vendor/OmniXtreme/policy. Only motion
    # and runtime parameters are generated here; no model copy/export is needed.
    m=mujoco.MjModel.from_xml_path(str(OFFICIAL/'robots/g1/no_hand.xml')); d=mujoco.MjData(m)
    d.qpos[2]=.79; d.qpos[3]=1; d.qpos[7:]=official.PD_BIAS_JOINT_POS
    mujoco.mj_forward(m,d)
    positions=np.zeros((30,3),np.float32); quats=np.zeros((30,4),np.float32)
    positions[0]=d.qpos[:3];quats[0]=d.qpos[3:7]
    for i in range(29):
        body=m.jnt_bodyid[i+1]; slot=1+official.PERM[i]
        positions[slot]=d.xpos[body];quats[slot]=d.xquat[body]
    np.savez(policy/'exported/standing_smoke.npz',
        joint_pos=np.tile(official.PD_BIAS_JOINT_POS[official.INV_PERM].astype(np.float32),(frames,1)),
        joint_vel=np.zeros((frames,29),np.float32),body_pos_w=np.tile(positions,(frames,1,1)),
        body_quat_w=np.tile(quats,(frames,1,1)),fps=np.array([50],np.float32))
    rng=np.random.default_rng(20261130)
    np.savez(ROOT/'artifacts/noise.npz',initial_noise=rng.standard_normal((frames,29)).astype(np.float32),
        gyro_noise=rng.uniform(-.1,.1,(frames,3)).astype(np.float32))
    def arr(x): return np.asarray(x).reshape(-1).astype(float).tolist()
    omni=dict(action_scale=arr(official.ACTION_SCALE),pd_bias_joint_pos=arr(official.PD_BIAS_JOINT_POS),
        p_gains=arr(official.P_GAINS),d_gains=arr(official.D_GAINS),
        envelope_x1=official.X1_list,envelope_x2=official.X2_list,envelope_y1=official.Y1_list,envelope_y2=official.Y2_list,
        friction_va=official.Va_list,friction_fs=official.Fs_list,friction_fd=official.Fd_list)
    deploy=dict(step_dt=.02,joint_ids_map=list(range(29)),default_joint_pos=arr(official.PD_BIAS_JOINT_POS),
        stiffness=arr(official.P_GAINS),damping=arr(official.D_GAINS),actions={},observations={},omnixtreme=omni)
    (policy/'params/deploy.yaml').write_text(yaml.safe_dump(deploy,sort_keys=False))
    bias=arr(official.PD_BIAS_JOINT_POS)
    cfg=dict(deployment=dict(mode='simulation',interface='lo',domain=42,dds_timeout_ms=60,connect_timeout_s=5,
        auto_start=False,loop=False,hardware_enabled=False),FSM={
        '_':{'Passive':{'id':1},'FixStand':{'id':2},'OmniXtreme':{'id':3}},
        'Passive':{'mode':[1]*29,'kd':[2]*29,'transitions':{'FixStand':'LT + up.on_pressed'}},
        'FixStand':{'kp':arr(official.P_GAINS),'kd':arr(official.D_GAINS),'ts':[0.,3.], 'qs':[bias,bias],
            'transitions':{'Passive':'LT + B.on_pressed','OmniXtreme':'RB + X.on_pressed'}},
        'OmniXtreme':dict(policy_dir='artifacts/policy',checkpoint_dir='vendor/OmniXtreme/policy',
            base_model='base_policy_trt.onnx',residual_model='residual_policy.onnx',fk_model='fk_trt.onnx',
            motion_files=['exported/standing_smoke.npz'],
            noise_file='artifacts/noise.npz',onnx_cuda=True,onnx_tensorrt=False,onnx_trt_fp16=False,
            onnx_trt_cache_dir='',q_target_lpf_alpha=1.,tau_ff_lpf_alpha=1.,waist_q_target_lpf_alpha=1.,
            waist_tau_ff_lpf_alpha=1.,residual_scale=1.,loop_trajectory=False,root_body_index=0,anchor_body_index=9,
            sim_friction=False,inference_deadline_ms=20.,
            joint_pos_lower_limit=arr(m.jnt_range[1:,0]),joint_pos_upper_limit=arr(m.jnt_range[1:,1]),
            transitions={'Passive':'LT + B.on_pressed'})})
    for name,backend,mode in [('x86_gpu',True,'simulation'),('x86_cpu',False,'simulation'),('jetson_orin_nx',True,'simulation'),('sim2real',True,'hardware')]:
        cfg['FSM']['OmniXtreme']['onnx_cuda']=backend
        cfg['deployment']['mode']=mode
        cfg['deployment']['interface']='lo' if mode=='simulation' else 'OPERATOR_MUST_SET_INTERFACE'
        cfg['deployment']['domain']=42 if mode=='simulation' else 0
        (ROOT/f'configs/{name}.yaml').write_text(yaml.safe_dump(cfg,sort_keys=False))
    (ROOT/'artifacts/manifest.json').write_text(json.dumps(dict(**metadata(),motion=sha(policy/'exported/standing_smoke.npz'),
        noise=sha(ROOT/'artifacts/noise.npz'),motion_provenance='Synthetic static PD-bias pose, 50 Hz. Smoke test only; not a released curated motion.'),indent=2)+'\n')
    print('Configured direct official checkpoints; prepared runtime params, static reference and noise tape')

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--frames',type=int,default=1001);a=p.parse_args();prepare(a.frames)
