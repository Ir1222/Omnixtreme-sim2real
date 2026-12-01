"""Verify both the pinned upstream files and the files selected by the controller."""
from pathlib import Path
import argparse,json,hashlib,subprocess
R=Path(__file__).resolve().parents[1]
MODELS={'base_model':'base_policy_trt.onnx','residual_model':'residual_policy.onnx','fk_model':'fk_trt.onnx'}

def digest(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''):h.update(block)
    return h.hexdigest()

def verify():
    expected=json.loads((R/'models.lock.json').read_text())
    repo=json.loads((R/'repos.lock.json').read_text())['OmniXtreme']
    head=subprocess.check_output(['git','-C',str(R/'vendor/OmniXtreme'),'rev-parse','HEAD'],text=True).strip()
    if head!=repo['commit']:raise RuntimeError('Official repository commit differs from repos.lock.json')
    for name,value in expected['models'].items():
        if digest(R/'vendor/OmniXtreme/policy'/name)!=value:raise RuntimeError('Official checkpoint hash mismatch: '+name)
    for name,value in expected['official_sources'].items():
        if digest(R/'vendor/OmniXtreme'/name)!=value:raise RuntimeError('Official oracle source hash mismatch: '+name)
    return expected

def checkpoint_paths(config):
    c=config['FSM']['OmniXtreme']
    explicit='checkpoint_dir' in c
    directory=R/(c['checkpoint_dir'] if explicit else c['policy_dir'])
    return {role:directory/c.get(role,name if explicit else 'exported/'+name) for role,name in MODELS.items()}

def verify_config(config):
    expected=verify();records={}
    for role,path in checkpoint_paths(config).items():
        name=MODELS[role];official=(R/'vendor/OmniXtreme/policy'/name).resolve(strict=True)
        actual=path.resolve(strict=True)
        # Check the selected file, not merely an unrelated correct file in vendor/.
        if actual!=official:
            raise RuntimeError(f'{role} does not point to the official repository checkpoint: {actual}; expected {official}')
        value=digest(actual)
        if value!=expected['models'][name]:raise RuntimeError('Selected checkpoint hash mismatch: '+str(actual))
        records[role]=dict(file=name,path=str(actual),sha256=value,bytes=actual.stat().st_size)
    repo=json.loads((R/'repos.lock.json').read_text())['OmniXtreme']
    return dict(verified=True,repository=repo['url'],commit=repo['commit'],checkpoints=records)

def announce(provenance):
    print(f'Official checkpoints: {provenance["repository"]} @ {provenance["commit"]}',flush=True)
    for role,record in provenance['checkpoints'].items():
        print(f'  {role}: {record["path"]}\n    SHA256 {record["sha256"]}',flush=True)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--models-only',action='store_true')
    p.add_argument('--config',type=Path);p.add_argument('--report',type=Path);a=p.parse_args()
    if a.config:
        import yaml
        report=verify_config(yaml.safe_load(a.config.read_text()));announce(report)
        if a.report:
            a.report.parent.mkdir(parents=True,exist_ok=True);a.report.write_text(json.dumps(report,indent=2)+'\n')
    else:
        if a.report:p.error('--report requires --config')
        verify();print('Official models, oracle sources and repository commit match pinned hashes')
