from pathlib import Path
import sys, os, hashlib, json, platform, subprocess, functools
ROOT=Path(__file__).resolve().parents[1]
OFFICIAL=ROOT/'vendor/OmniXtreme'
sys.path.insert(0,str(OFFICIAL))
import numpy as np
import torch
import onnxruntime as ort
import deploy_mujoco as official
import mujoco
from verify_assets import checkpoint_paths

def session(path, provider='cpu'):
    opts=ort.SessionOptions()
    opts.intra_op_num_threads=1
    opts.inter_op_num_threads=1
    opts.graph_optimization_level=ort.GraphOptimizationLevel.ORT_ENABLE_ALL
    providers=['CPUExecutionProvider']
    if provider=='cuda':
        ort.preload_dlls()
        providers=[('CUDAExecutionProvider',{'use_tf32':'0'}),'CPUExecutionProvider']
    s=ort.InferenceSession(str(path),sess_options=opts,providers=providers)
    if provider=='cuda' and s.get_providers()[0]!='CUDAExecutionProvider':
        raise RuntimeError('Requested CUDA provider did not load')
    return s

def sha(path): return hashlib.sha256(Path(path).read_bytes()).hexdigest()
@functools.lru_cache(maxsize=1)
def driver_version():
    try:
        return subprocess.check_output(['nvidia-smi','--query-gpu=driver_version','--format=csv,noheader'],text=True,stderr=subprocess.DEVNULL).strip()
    except (OSError,subprocess.CalledProcessError):
        path=Path('/etc/nv_tegra_release')
        return path.read_text().strip() if path.exists() else None

def metadata():
    return dict(python=sys.version,torch=torch.__version__,numpy=np.__version__,onnxruntime=ort.__version__,mujoco=mujoco.__version__,driver=driver_version(),architecture=platform.machine(),gpu=torch.cuda.get_device_name(0) if torch.cuda.is_available() else None,
        models={p.name:sha(p) for p in (OFFICIAL/'policy').glob('*.onnx')})

def runtime_fingerprint(config):
    c=config['FSM']['OmniXtreme'].copy()
    policy=ROOT/c.pop('policy_dir');noise=ROOT/c.pop('noise_file')
    motions=c.pop('motion_files')
    record=dict(parameters=c,fixstand=config['FSM']['FixStand'],passive=config['FSM']['Passive'],
        dds_timeout_ms=config['deployment']['dds_timeout_ms'],deploy_sha256=sha(policy/'params/deploy.yaml'),
        checkpoint_sha256={role:sha(path) for role,path in checkpoint_paths(config).items()},
        motion_sha256=[sha(policy/f) for f in motions],noise_sha256=sha(noise))
    return hashlib.sha256(json.dumps(record,sort_keys=True).encode()).hexdigest()

def stats(a):
    a=np.asarray(a)
    return dict(n=len(a),mean=float(a.mean()),p95=float(np.percentile(a,95)),p99=float(np.percentile(a,99)),max=float(a.max()),over_20ms=int((a>20).sum()))
