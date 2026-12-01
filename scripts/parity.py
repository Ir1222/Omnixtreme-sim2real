from common import *
from oracle import run
import argparse, subprocess, yaml
from scipy.spatial.transform import Rotation as R
from verify_assets import verify_config

def compare(expected,actual,atol=2e-4,rtol=2e-4):
    result={};ok=True
    for k,a in expected.items():
        b=actual[k]
        error=np.abs(a-b)
        passed=a.shape==b.shape and np.isfinite(b).all() and np.allclose(a,b,atol=atol,rtol=rtol)
        result[k]=dict(shape=list(a.shape),max_abs=float(error.max()),mean_abs=float(error.mean()),pass_=bool(passed))
        ok &= passed
    return bool(ok),result

def main():
    p=argparse.ArgumentParser();p.add_argument('--provider',choices=['cpu','cuda'],default='cpu')
    p.add_argument('--frames',type=int,default=256);p.add_argument('--fixture',type=Path);p.add_argument('--config',type=Path)
    p.add_argument('--output',type=Path);a=p.parse_args()
    raw=ROOT/'reports/raw';raw.mkdir(parents=True,exist_ok=True)
    cfg=a.config or ROOT/f'configs/x86_{"gpu" if a.provider=="cuda" else "cpu"}.yaml'
    config=yaml.safe_load(cfg.read_text());c=config['FSM']['OmniXtreme']
    provenance=verify_config(config)
    motion=ROOT/c['policy_dir']/c['motion_files'][0]
    stem=(a.output or ROOT/f'reports/parity_{a.provider}.json')
    path=a.fixture or raw/f'{stem.stem}_inputs.npz'
    if not a.fixture:
        n=min(a.frames,len(np.load(motion)['joint_pos'])-1);rng=np.random.default_rng(82919)
        q=np.tile(official.PD_BIAS_JOINT_POS,(n,1))+rng.normal(0,.15,(n,29))
        dq=rng.normal(0,2,(n,29))
        # Envelope boundary coverage, including the official X1 mapping anomaly.
        boundaries=[0,.009999,.010001,14.5,22.63,30.86,35.52,40.13,50,-50]
        for i,x in enumerate(boundaries):dq[i,:]=x
        quat=R.from_euler('xyz',rng.uniform([-.3,-.3,-3.1],[.3,.3,3.1],(n,3))).as_quat()[:,[3,0,1,2]]
        np.savez(path,q=q.astype(np.float32),dq=dq.astype(np.float32),quat=np.ascontiguousarray(quat,dtype=np.float32),
            omega=rng.normal(0,.4,(n,3)).astype(np.float32),initial_noise=rng.standard_normal((n,29)).astype(np.float32),
            gyro_noise=rng.uniform(-.1,.1,(n,3)).astype(np.float32))
    data=np.load(path);expected=run(data,motion,a.provider)
    cpp=raw/f'{stem.stem}_cpp.npz';py=raw/f'{stem.stem}_python.npz'
    np.savez(py,**expected)
    subprocess.run([str(ROOT/'build/omni_replay'),str(cfg),str(path),str(cpp)],check=True)
    actual=np.load(cpp);ok,checks=compare(expected,actual)
    timing={k:stats(actual['latency_ms'][:,i]) for i,k in enumerate(['FK','Base','Residual','control_cycle'])}
    report=dict(passed=ok,provider=a.provider,tolerance=dict(atol=2e-4,rtol=2e-4),fixture_file=str(path),fixture_sha256=sha(path),
        motion_sha256=sha(motion),metadata=metadata(),checkpoint_provenance=provenance,checks=checks,latency_ms=timing,
        oracle='Unmodified official lowlevel_state_mujoco + compute_observations; envelope extracted from official main_loop AST; identical ONNX bytes; supplied noise arrays')
    stem.write_text(json.dumps(report,indent=2)+'\n');print(json.dumps(dict(passed=ok,checks=checks,latency_ms=timing),indent=2))
    if not ok:raise SystemExit(1)
if __name__=='__main__':main()
