"""Changing reference motion coverage; this offline config cannot initialize DDS."""
from common import *
from import_motion import validate_motion
import yaml,subprocess

source=ROOT/'artifacts/official_motion_download'
data=dict(np.load(source));n=validate_motion(data)
path=ROOT/'artifacts/policy/exported/official_full.npz'
np.savez(path,**{k:np.ascontiguousarray(v,dtype=np.float32) for k,v in data.items()})
rng=np.random.default_rng(20261130)
np.savez(ROOT/'artifacts/noise_full.npz',initial_noise=rng.standard_normal((n,29)).astype(np.float32),gyro_noise=rng.uniform(-.1,.1,(n,3)).astype(np.float32))
cfg=yaml.safe_load((ROOT/'configs/x86_gpu.yaml').read_text());cfg['deployment']['mode']='offline'
cfg['FSM']['OmniXtreme']['motion_files']=['exported/official_full.npz'];cfg['FSM']['OmniXtreme']['noise_file']='artifacts/noise_full.npz'
config=ROOT/'configs/parity_motion.yaml';config.write_text(yaml.safe_dump(cfg,sort_keys=False))
subprocess.run([sys.executable,str(ROOT/'scripts/parity.py'),'--provider','cuda','--frames','1000','--config',str(config),
    '--output',str(ROOT/'reports/parity_changing_reference.json')],check=True)
