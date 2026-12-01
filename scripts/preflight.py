from common import *
from verify_assets import verify_config,announce
import argparse,yaml

def main():
    p=argparse.ArgumentParser();p.add_argument('--config',type=Path,default=ROOT/'configs/sim2real.yaml');p.add_argument('--hardware',action='store_true');a=p.parse_args()
    cfg=yaml.safe_load(a.config.read_text());announce(verify_config(cfg));current=metadata()
    if a.hardware:
        if cfg['deployment']['mode']!='hardware' or not cfg['deployment']['hardware_enabled']:
            raise RuntimeError('Hardware remains disabled. Operator must explicitly edit configs/sim2real.yaml after reading docs/SIM2REAL.md')
    for filename in ['parity_cuda.json','sim2sim_official.json','sim2sim_unitree.json','fault_tests.json']:
        path=ROOT/'reports'/filename
        if not path.exists():raise RuntimeError('Missing target-machine qualification: '+filename)
        r=json.loads(path.read_text())
        if not r['passed']:raise RuntimeError('Qualification failed: '+filename)
        for key in ['architecture','gpu','driver','onnxruntime','mujoco','python','torch','numpy','models']:
            if r['metadata'].get(key)!=current[key]:raise RuntimeError('Qualification belongs to a different environment/model: '+filename+' '+key)
        if 'controller_sha256' in r and r['controller_sha256']!=sha(ROOT/'build/omni_ctrl'):
            raise RuntimeError('Controller changed since qualification: '+filename)
        if 'runtime_fingerprint' in r and r['runtime_fingerprint']!=runtime_fingerprint(cfg):
            raise RuntimeError('Motion/noise/actuator/runtime config changed since qualification: '+filename)
    print('Model, target-machine parity, both DDS scenes, finite execution and watchdog qualifications match. This is not a physical-robot validation.')
if __name__=='__main__':main()
