"""Validate motion layout and optionally select an unchanged quiet excerpt."""
from common import *
import argparse, yaml, shutil

def validate_motion(data):
    for key in ['joint_pos','joint_vel','body_pos_w','body_quat_w','fps']:
        if key not in data:raise ValueError('Missing '+key)
    if float(np.asarray(data['fps']).reshape(-1)[0])!=50:raise ValueError('Motion must already be 50 Hz; automatic resampling is forbidden')
    n=len(data['joint_pos'])
    for key,shape in [('joint_pos',(n,29)),('joint_vel',(n,29)),('body_pos_w',(n,30,3)),('body_quat_w',(n,30,4))]:
        if data[key].shape!=shape or not np.isfinite(data[key]).all():raise ValueError('Invalid '+key)
    if n<2:raise ValueError('Need at least two frames')
    norm=np.linalg.norm(data['body_quat_w'],axis=-1)
    if not np.allclose(norm,1,atol=.005):raise ValueError('Quaternions must be normalized; no silent repair')
    return n

def main():
    p=argparse.ArgumentParser();p.add_argument('input',type=Path);p.add_argument('--name',default='official_quiet')
    p.add_argument('--quiet',action='store_true');p.add_argument('--frames',type=int,default=251);p.add_argument('--start',type=int,default=0)
    p.add_argument('--set-default',action='store_true');a=p.parse_args()
    if not a.name.replace('_','').isalnum():raise ValueError('Name must contain only letters, digits or underscores')
    data=dict(np.load(a.input,allow_pickle=False));n=validate_motion(data);w=min(a.frames,n)
    start=a.start
    if a.quiet:
        v=np.max(np.abs(data['joint_vel']),axis=1)
        omega=np.linalg.norm(data.get('body_ang_vel_w',np.zeros((n,30,3)))[:,0],axis=1)
        h=data['body_pos_w'][:,0,2];q=data['body_quat_w'][:,0];tilt=1-2*(q[:,1]**2+q[:,2]**2)
        win=np.lib.stride_tricks.sliding_window_view
        score=win(v,w).max(1)+2*win(omega,w).max(1)
        score[(win(h,w).min(1)<.65)|(win(tilt,w).min(1)<.9)]=np.inf
        start=int(score.argmin())
        if not np.isfinite(score[start]) or v[start:start+w].max()>1 or omega[start:start+w].max()>.5:
            raise ValueError('No sufficiently quiet excerpt; retain synthetic smoke default')
    if start<0 or start+w>n:raise ValueError('Excerpt out of bounds')
    out={k:np.ascontiguousarray((v[start:start+w] if v.ndim and len(v)==n else v),dtype=np.float32) for k,v in data.items()}
    target=ROOT/f'artifacts/policy/exported/{a.name}.npz';np.savez(target,**out)
    provenance=dict(source=str(a.input.resolve()),source_sha256=sha(a.input),output_sha256=sha(target),start_frame=start,end_frame_exclusive=start+w,fps=50,
        resampled=False,max_abs_joint_velocity=float(np.abs(out['joint_vel']).max()))
    target.with_suffix('.json').write_text(json.dumps(provenance,indent=2)+'\n')
    if a.set_default:
        for name in ['x86_gpu','x86_cpu','jetson_orin_nx','sim2real']:
            path=ROOT/f'configs/{name}.yaml'
            backup=ROOT/f'configs/smoke_{name}.yaml'
            if not backup.exists():shutil.copy2(path,backup)
            cfg=yaml.safe_load(path.read_text());cfg['FSM']['OmniXtreme']['motion_files']=[f'exported/{a.name}.npz']
            cfg['FSM']['FixStand']['qs'][-1]=out['joint_pos'][0,official.PERM].astype(float).tolist()
            path.write_text(yaml.safe_dump(cfg,sort_keys=False))
    print(json.dumps(provenance,indent=2))
if __name__=='__main__':main()
