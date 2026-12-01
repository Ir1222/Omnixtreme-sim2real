"""A correct vendor model must not mask an incorrectly selected model."""
from pathlib import Path
import sys,subprocess
import pytest,yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from verify_assets import verify_config,MODELS

@pytest.fixture
def config():
    return yaml.safe_load((ROOT/'configs/x86_gpu.yaml').read_text())

def test_direct_repository_checkpoints(config):
    p=verify_config(config)
    assert p['verified']
    for role,name in MODELS.items():
        assert Path(p['checkpoints'][role]['path'])==(ROOT/'vendor/OmniXtreme/policy'/name).resolve()

@pytest.mark.parametrize('role',list(MODELS))
def test_actual_model_override_rejected(config,tmp_path,role):
    fake=tmp_path/'replacement.onnx';fake.write_bytes(b'not the released checkpoint')
    config['FSM']['OmniXtreme'][role]=str(fake)
    with pytest.raises(RuntimeError,match='does not point to the official repository checkpoint'):
        verify_config(config)

def test_legacy_alias_resolves_to_same_upstream(config,tmp_path):
    current=verify_config(config)
    c=config['FSM']['OmniXtreme'];c.pop('checkpoint_dir');c['policy_dir']=str(tmp_path)
    (tmp_path/'exported').mkdir()
    for role,name in MODELS.items():
        c.pop(role);(tmp_path/'exported'/name).symlink_to(ROOT/'vendor/OmniXtreme/policy'/name)
    assert verify_config(config)==current

def test_launcher_rejects_override_before_dds(config,tmp_path):
    fake=tmp_path/'wrong.onnx';fake.write_bytes(b'wrong checkpoint')
    config['FSM']['OmniXtreme']['base_model']=str(fake)
    path=tmp_path/'config.yaml';path.write_text(yaml.safe_dump(config))
    name='reject_checkpoint_'+tmp_path.name
    r=subprocess.run([sys.executable,str(ROOT/'scripts/run_sim2sim.py'),'--config',str(path),'--name',name],
        capture_output=True,text=True,timeout=20)
    assert r.returncode!=0 and 'does not point to the official repository checkpoint' in r.stderr
    assert not (ROOT/'reports/raw'/f'{name}_sim.log').exists()
