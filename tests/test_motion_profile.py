"""The full-motion demo must never weaken hardware entry checks."""
from pathlib import Path
import sys,subprocess,tempfile
import pytest,yaml

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from prepare_official_motion import prepare

def test_full_motion_preparation_rejects_hardware():
    cfg=yaml.safe_load((ROOT/'configs/sim2real.yaml').read_text())
    with pytest.raises(ValueError,match='simulation, lo/domain 42'):
        prepare(cfg,steps=50)

def test_full_motion_hardware_rejected_before_dds():
    cfg=yaml.safe_load((ROOT/'configs/sim2real.yaml').read_text())
    cfg['FSM']['OmniXtreme']['sim_full_motion']=True
    cfg['deployment']['hardware_enabled']=True
    with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml',dir=ROOT/'configs') as f:
        yaml.safe_dump(cfg,f);f.flush()
        r=subprocess.run([str(ROOT/'build/omni_ctrl'),'--config',f.name,'--hardware-arm'],capture_output=True,text=True,timeout=3)
    assert r.returncode!=0 and 'simulation-only; hardware is forbidden' in r.stderr
    assert 'selected interface' not in r.stderr and 'ARM G1 29' not in r.stdout
