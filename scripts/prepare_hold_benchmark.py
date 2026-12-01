"""Create a finite synthetic hold for timing; never replace the default motion."""
from common import *
import yaml

def main():
    config=yaml.safe_load((ROOT/'configs/x86_gpu.yaml').read_text())
    source=ROOT/config['FSM']['OmniXtreme']['policy_dir']/config['FSM']['OmniXtreme']['motion_files'][0]
    data=dict(np.load(source,allow_pickle=False));n=len(data['joint_pos']);frames=1001
    hold={k:np.ascontiguousarray(np.repeat(v[:1],frames,axis=0) if v.ndim and len(v)==n else v,dtype=np.float32) for k,v in data.items()}
    for k in ['joint_vel','body_lin_vel_w','body_ang_vel_w']:
        if k in hold:hold[k].fill(0)
    target=ROOT/'artifacts/policy/exported/quiet_hold_benchmark.npz'
    np.savez(target,**hold)
    provenance=dict(synthetic=True,purpose='finite 20 second timing benchmark, not the default motion',
        source_sha256=sha(source),output_sha256=sha(target),frames=frames,fps=50,
        construction='Repeat first reference pose, set reference velocities to zero; no loop playback')
    target.with_suffix('.json').write_text(json.dumps(provenance,indent=2)+'\n')
    config['FSM']['OmniXtreme']['motion_files']=['exported/quiet_hold_benchmark.npz']
    (ROOT/'configs/benchmark_hold.yaml').write_text(yaml.safe_dump(config,sort_keys=False))
    print(json.dumps(provenance,indent=2))

if __name__=='__main__':main()
