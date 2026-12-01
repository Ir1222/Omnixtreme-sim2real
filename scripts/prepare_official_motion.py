"""Select the downloaded official motion for an explicitly simulation-only run."""
from common import *
from import_motion import validate_motion
import argparse,yaml,copy,tempfile

def atomic_npz(path,**arrays):
    with tempfile.NamedTemporaryFile(suffix='.npz',dir=path.parent,delete=False) as f:temporary=Path(f.name)
    try:
        np.savez(temporary,**arrays);temporary.replace(path)
    finally:temporary.unlink(missing_ok=True)

def prepare(base_config=None,steps=None):
    source=ROOT/'artifacts/official_motion_download'
    lock=json.loads((ROOT/'motion.lock.json').read_text())
    if not source.exists() or sha(source)!=lock['sha256']:
        raise RuntimeError('Official motion missing or changed; run .venv/bin/python scripts/fetch_motion.py')
    data=dict(np.load(source,allow_pickle=False));total=validate_motion(data)
    if steps is not None and steps<30:raise ValueError('Use at least 30 control steps')
    n=total if steps is None else min(steps+1,total)
    cfg=copy.deepcopy(base_config or yaml.safe_load((ROOT/'configs/x86_gpu.yaml').read_text()))
    dep=cfg['deployment']
    if dep['mode']!='simulation' or dep['interface']!='lo' or dep['domain']!=42 or dep['hardware_enabled']:
        raise ValueError('Full motion profile requires simulation, lo/domain 42 and hardware disabled')
    tag='full' if n==total else f'{n-1}steps'
    motion=ROOT/f'artifacts/policy/exported/official_demo_{tag}.npz'
    out={k:np.ascontiguousarray(v[:n] if v.ndim and len(v)==total else v,dtype=np.float32) for k,v in data.items()}
    atomic_npz(motion,**out)
    rng=np.random.default_rng(20261130)
    noise=ROOT/f'artifacts/noise_official_demo_{tag}.npz'
    atomic_npz(noise,initial_noise=rng.standard_normal((n,29)).astype(np.float32),gyro_noise=rng.uniform(-.1,.1,(n,3)).astype(np.float32))
    c=cfg['FSM']['OmniXtreme'];c['motion_files']=[f'exported/official_demo_{tag}.npz'];c['noise_file']=str(noise.relative_to(ROOT))
    c['sim_full_motion']=True;c['loop_trajectory']=False
    cfg['FSM']['FixStand']['qs'][-1]=out['joint_pos'][0,official.PERM].astype(float).tolist()
    path=ROOT/f'configs/sim_official_motion_{tag}.yaml';path.write_text(yaml.safe_dump(cfg,sort_keys=False))
    record=dict(source=str(source),source_sha256=sha(source),output_sha256=sha(motion),start_frame=0,end_frame_exclusive=n,
        full_motion=n==total,resampled=False,fps=50,max_abs_joint_velocity=float(abs(out['joint_vel']).max()),
        max_joint_excursion=float(np.ptp(out['joint_pos'],axis=0).max()),simulation_only=True)
    motion.with_suffix('.json').write_text(json.dumps(record,indent=2)+'\n')
    return path,cfg,record

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--steps',type=int);a=p.parse_args()
    path,_,record=prepare(steps=a.steps);print(path);print(json.dumps(record,indent=2))
