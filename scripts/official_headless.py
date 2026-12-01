"""Official observations, actions and friction PD, with a headless finite driver."""
from common import *
from oracle import Oracle
import argparse, mujoco, yaml,time
from verify_assets import verify_config,announce

def main():
    p=argparse.ArgumentParser();p.add_argument('--model',choices=['official','unitree'],default='official')
    p.add_argument('--provider',choices=['cpu','cuda'],default='cuda');p.add_argument('--frames',type=int)
    p.add_argument('--motion',choices=['official'],help='Use the downloaded original motion from frame 0')
    p.add_argument('--viewer',action='store_true');a=p.parse_args()
    config=yaml.safe_load((ROOT/'configs/x86_gpu.yaml').read_text());cfg=config['FSM']['OmniXtreme']
    if a.motion:
        from prepare_official_motion import prepare
        _,config,_=prepare(config,a.frames);cfg=config['FSM']['OmniXtreme']
    announce(verify_config(config))
    motion=ROOT/cfg['policy_dir']/cfg['motion_files'][0]
    scene=OFFICIAL/'robots/g1/no_hand.xml' if a.model=='official' else ROOT/'vendor/unitree_mujoco/unitree_robots/g1/scene_29dof.xml'
    m=mujoco.MjModel.from_xml_path(str(scene));m.opt.timestep=.004;d=mujoco.MjData(m)
    ref=np.load(motion);noise=np.load(ROOT/cfg['noise_file'])
    n=min(a.frames or len(ref['joint_pos'])-1,len(ref['joint_pos'])-1);d.qpos[2]=.79;d.qpos[3:7]=ref['body_quat_w'][0,0]
    d.qpos[7:]=ref['joint_pos'][0,official.PERM];mujoco.mj_forward(m,d)
    d.ctrl[:]=official.pd_control_friction(np.zeros(29),d.qpos[7:],official.P_GAINS,np.zeros(29),d.qvel[6:],official.D_GAINS)
    mujoco.mj_step(m,d)
    o=Oracle(motion,a.provider);states=[];targets=[];heights=[];tilts=[]
    viewer=None
    if a.viewer:
        from mujoco import viewer as mj_viewer
        viewer=mj_viewer.launch_passive(m,d)
    try:
        next_frame=time.monotonic()
        for i in range(n):
            if viewer and not viewer.is_running():break
            s=dict(q=d.qpos[7:].astype(np.float32),dq=d.qvel[6:].astype(np.float32),quat=d.qpos[3:7].astype(np.float32),omega=d.qvel[3:6].astype(np.float32),initial_noise=noise['initial_noise'][i+1],gyro_noise=noise['gyro_noise'][i+1])
            r=o.step(s);states.append(d.qpos.copy());targets.append(r['target'])
            for _ in range(5):
                d.ctrl[:]=official.pd_control_friction(r['target'],d.qpos[7:],official.P_GAINS,np.zeros(29),d.qvel[6:],official.D_GAINS)
                mujoco.mj_step(m,d)
            heights.append(d.qpos[2]);tilts.append(1-2*(d.qpos[4]**2+d.qpos[5]**2))
            if viewer:
                viewer.sync();next_frame+=.02;time.sleep(max(0,next_frame-time.monotonic()))
    finally:
        if viewer:viewer.close()
    raw=ROOT/'reports/raw';raw.mkdir(exist_ok=True)
    name=('official_full_' if a.motion else 'official_')+a.model
    np.savez(raw/f'{name}.npz',qpos=states,target=targets,root_height=heights,tilt_z=tilts)
    result=dict(frames=len(states),model=a.model,root_height_min=float(min(heights)),tilt_z_min=float(min(tilts)),finite=bool(np.isfinite(states).all()),
        joint_tracking_rmse_rad=float(np.sqrt(np.mean((np.asarray(states)[:,7:]-ref['joint_pos'][1:len(states)+1,official.PERM])**2))),
        observed_joint_excursion_rad=float(np.ptp(np.asarray(states)[:,7:],axis=0).max()),
        no_fall=bool(min(heights)>.5 and min(tilts)>.54),metadata=metadata())
    result['final_root_height']=float(heights[-1]);result['final_tilt_z']=float(tilts[-1])
    if a.motion:
        result['qualification_scope']='simulation baseline; low height/inversion can be intentional, no dynamic certification'
        result['upright_only_criterion_pass']=result.pop('no_fall')
    (ROOT/f'reports/{name}.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
if __name__=='__main__':main()
