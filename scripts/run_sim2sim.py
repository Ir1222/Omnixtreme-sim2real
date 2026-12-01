"""Launch only loopback DDS simulation; clean up only our own child processes."""
from common import *
import argparse, subprocess, time, signal, yaml
from oracle import run
from parity import compare
from verify_assets import verify_config,announce

def main():
    p=argparse.ArgumentParser();p.add_argument('--scene','--model',dest='model',choices=['official','unitree'],default='official',
        help='MuJoCo physical scene only; both choices use the same official OmniXtreme checkpoints (--model is a legacy alias)')
    p.add_argument('--config',type=Path,default=ROOT/'configs/x86_gpu.yaml')
    p.add_argument('--name');p.add_argument('--drop-after',type=float,default=-1);p.add_argument('--skip-replay',action='store_true')
    p.add_argument('--inject-stall-ms',type=int,default=0)
    p.add_argument('--motion',choices=['official'],help='Use the downloaded official motion from frame 0, simulation only; default remains the configured quiet clip')
    p.add_argument('--steps',type=int,help='Optional finite prefix of --motion official; otherwise run all 7467 control steps')
    p.add_argument('--viewer',action='store_true',help='Show the live C++ DDS simulation in a native MuJoCo window')
    p.add_argument('--show-damping',action='store_true',help='Continue GUI physics after control stops, showing the unpowered fall; default GUI pauses explicitly at release')
    p.add_argument('--viewer-screenshot',type=Path,help='Save one active-tracking viewer frame as a PPM image (requires --viewer)')
    p.add_argument('--capture-at',type=float,default=.1,help='Simulation seconds at which to capture --viewer-screenshot')
    a=p.parse_args();name=a.name or ('sim2sim_viewer_' if a.viewer else 'sim2sim_')+a.model
    if a.viewer_screenshot and not a.viewer:p.error('--viewer-screenshot requires --viewer')
    if not np.isfinite(a.capture_at) or a.capture_at<0:p.error('--capture-at must be finite and nonnegative')
    if a.steps is not None and not a.motion:p.error('--steps requires --motion official')
    if a.viewer and not (os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY')):
        p.error('--viewer needs a desktop display. Use a local desktop or remote desktop terminal; plain SSH has no graphical display. Omit --viewer for headless execution.')
    config=yaml.safe_load(a.config.read_text());dep=config['deployment'];pcfg=config['FSM']['OmniXtreme']
    if dep['mode']!='simulation' or dep['interface']!='lo' or dep['domain']!=42:raise SystemExit('Simulation config must use lo/domain 42')
    if a.motion:
        from prepare_official_motion import prepare
        a.config,config,_=prepare(config,a.steps);dep=config['deployment'];pcfg=config['FSM']['OmniXtreme']
    full_motion=bool(pcfg.get('sim_full_motion',False))
    if full_motion and not a.name:name='sim2sim_official_motion_'+('viewer_' if a.viewer else '')+a.model
    provenance=verify_config(config);announce(provenance)
    policy=ROOT/pcfg['policy_dir'];motion=policy/pcfg['motion_files'][0];n=len(np.load(motion)['joint_pos'])-1
    reference=np.load(motion);reference_quat=reference['body_quat_w'][:,0]
    print(f'MuJoCo scene: {a.model} (does not select policy weights)\nReference motion: {motion.resolve()} | {n} finite control steps at 50 Hz',flush=True)
    scene=ROOT/'artifacts/sim_official.xml' if a.model=='official' else ROOT/'vendor/unitree_mujoco/unitree_robots/g1/scene_29dof.xml'
    raw=ROOT/'reports/raw';raw.mkdir(parents=True,exist_ok=True)
    trace=raw/f'{name}.npz';simlog=raw/f'{name}_sim.log';ctrllog=raw/f'{name}_ctrl.log';csv=raw/f'{name}_physics.csv'
    trace.unlink(missing_ok=True);Path(str(trace)+'.publish.csv').unlink(missing_ok=True)
    sim=None;ctrl=None
    sim_args=[str(ROOT/'build/unitree_mujoco_headless'),str(scene),str(policy/'params/deploy.yaml'),str(motion),str(csv),str(n/50+30),'1',str(a.drop_after)]
    if a.viewer:
        sim_args+=['--viewer']
        if a.viewer_screenshot:
            a.viewer_screenshot.parent.mkdir(parents=True,exist_ok=True)
            sim_args+=[str(a.viewer_screenshot.resolve()),'--capture-at',str(a.capture_at)]
        if not a.show_damping:sim_args+=['--pause-on-release']
        if full_motion:sim_args+=['--follow']
        print(f'Opening DDS Sim2Sim window. One finite trajectory: {n/50:.2f} s. Esc/close stops the simulation.',flush=True)
    try:
        with simlog.open('w') as f,ctrllog.open('w') as g:
            sim=subprocess.Popen(sim_args,stdout=f,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+10
            while 'SIM_READY' not in simlog.read_text():
                if sim.poll() is not None or time.monotonic()>deadline:raise RuntimeError('Simulator did not start: '+simlog.read_text())
                time.sleep(.05)
            ctrl=subprocess.Popen([str(ROOT/'build/omni_ctrl'),'--config',str(a.config),'--sim-autostart','--duration',str(n/50+10),'--trace',str(trace),'--inject-stall-ms',str(a.inject_stall_ms)],stdout=g,stderr=subprocess.STDOUT)
            deadline=time.monotonic()+n/50+30
            while ctrl.poll() is None:
                if sim.poll() is not None:
                    ctrl.terminate();break
                if time.monotonic()>deadline:raise TimeoutError('Controller exceeded finite simulation runtime')
                time.sleep(.05)
            status=ctrl.wait(timeout=5)
    except KeyboardInterrupt:
        print('Stop requested; sending termination to this simulator and controller only.',flush=True)
        raise SystemExit(130)
    finally:
        for child in (ctrl,sim):
            if child and child.poll() is None:
                child.terminate()
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:child.kill();child.wait()
    log=ctrllog.read_text();print(log[-5000:])
    result=dict(controller_exit=status,completed='STOP status=COMPLETE' in log,model=a.model,viewer=a.viewer,metadata=metadata(),checkpoint_provenance=provenance,
        full_official_motion_profile=full_motion,qualification_scope='simulation execution and numerical parity only' if full_motion else 'low-dynamics deployment qualification',
        runtime_fingerprint=runtime_fingerprint(config),
        motion_sha256=sha(motion),scene_sha256=sha(scene),config_sha256=sha(a.config),noise_sha256=sha(ROOT/pcfg['noise_file']),
        controller_sha256=sha(ROOT/'build/omni_ctrl'),expected_frames=n)
    result['reference_joint_excursion_rad']=float(np.ptp(reference['joint_pos'],axis=0).max())
    result['reference_tilt_z_min']=float((1-2*(reference_quat[:,1]**2+reference_quat[:,2]**2)).min())
    if trace.exists():
        capture=np.load(trace);count=len(capture['q']);result['frames']=count
        ref_q=np.load(motion)['joint_pos'][1:count+1,official.PERM]
        result['joint_tracking_rmse_rad']=float(np.sqrt(np.mean((capture['q']-ref_q)**2)))
        result['observed_joint_excursion_rad']=float(np.ptp(capture['q'],axis=0).max())
        result['latency_ms']={k:stats(capture['latency_ms'][:,i]) for i,k in enumerate(['FK','Base','Residual','control_cycle'])}
        result['measured_50hz_compute_budget_pass']=bool(np.all(capture['latency_ms'][:,3]<=20))
        if count>1:
            period=np.diff(capture['cycle_start_ms'])
            result['policy_start_period_ms']=stats(period)
            result['observed_policy_hz']=float(1000/period.mean())
        if not a.skip_replay:
            expected=run(capture,motion,'cuda' if pcfg['onnx_cuda'] else 'cpu')
            result['online_targets_match_official_python'],result['online_target_check']=compare({'target':expected['target']},{'target':capture['target']})
            np.savez(raw/f'{name}_oracle.npz',**expected)
        pub=np.loadtxt(str(trace)+'.publish.csv',skiprows=1)
        result['dds_publish_cycle_ms']=stats(np.atleast_1d(pub))
    physics=np.genfromtxt(csv,delimiter=',',names=True)
    active=physics['command_active']>0
    if active.any():
        result['root_height_min']=float(physics['root_z'][active].min());result['tilt_z_min']=float(physics['tilt_z'][active].min())
        result['active_final_root_height']=float(physics['root_z'][active][-1]);result['active_final_tilt_z']=float(physics['tilt_z'][active][-1])
        result['active_tracking_no_fall']=result['root_height_min']>.5 and result['tilt_z_min']>.54
    if 'physics_paused' in physics.dtype.names:result['physics_paused_after_control']=bool((physics['physics_paused']>0).any())
    if full_motion:
        result['dynamic_tracking_certified']=False # Low root height/inversion can be intentional; no blanket stability claim.
        result['upright_only_criterion_pass']=result.pop('active_tracking_no_fall',False)
    result['passed']=bool(result['completed'] and result.get('frames')==n and (full_motion or result.get('active_tracking_no_fall')) and result.get('online_targets_match_official_python',False) and result.get('measured_50hz_compute_budget_pass'))
    (ROOT/f'reports/{name}.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    if status or not result['passed']:raise SystemExit(1)
if __name__=='__main__':main()
