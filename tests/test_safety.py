import os, sys, subprocess, tempfile
from pathlib import Path
import numpy as np
import pytest, yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from import_motion import validate_motion

def invoke(data,tmp_path,config=None):
    source=tmp_path/'in.npz';np.savez(source,**data)
    return subprocess.run([str(ROOT/'build/omni_replay'),str(config or ROOT/'configs/x86_cpu.yaml'),str(source),str(tmp_path/'out.npz')],capture_output=True,text=True,timeout=15)

@pytest.fixture
def fixture():
    # Safety tests must also run before parity.py on a fresh checkout. Build
    # finite, reproducible inputs here instead of relying on a previous report.
    cfg=yaml.safe_load((ROOT/'configs/x86_cpu.yaml').read_text())
    q=np.asarray(cfg['FSM']['FixStand']['qs'][-1],dtype=np.float32)
    rng=np.random.default_rng(82919)
    return dict(q=np.tile(q,(2,1)),dq=np.zeros((2,29),np.float32),
        quat=np.tile(np.array([1,0,0,0],np.float32),(2,1)),
        omega=np.zeros((2,3),np.float32),
        initial_noise=rng.standard_normal((2,29)).astype(np.float32),
        gyro_noise=rng.uniform(-.1,.1,(2,3)).astype(np.float32))

@pytest.mark.parametrize('key,value',[('q',np.nan),('dq',np.inf),('omega',np.nan),('initial_noise',np.inf),('gyro_noise',np.nan)])
def test_nonfinite_never_returns_targets(fixture,tmp_path,key,value):
    fixture[key][0,0]=value;r=invoke(fixture,tmp_path)
    assert r.returncode!=0 and 'NaN/Inf' in r.stderr
    assert not (tmp_path/'out.npz').exists()

def test_zero_quaternion(fixture,tmp_path):
    fixture['quat'][0]=0;r=invoke(fixture,tmp_path)
    assert r.returncode!=0 and 'quaternion' in r.stderr

def test_fortran_layout_rejected(fixture,tmp_path):
    fixture['quat']=np.asfortranarray(fixture['quat']);r=invoke(fixture,tmp_path)
    assert r.returncode!=0 and 'layout' in r.stderr

def test_malformed_shape(fixture,tmp_path):
    fixture['q']=fixture['q'][:,:28];r=invoke(fixture,tmp_path)
    assert r.returncode!=0 and 'shape' in r.stderr

def test_hardware_disabled_before_dds():
    r=subprocess.run([str(ROOT/'build/omni_ctrl'),'--config',str(ROOT/'configs/sim2real.yaml')],capture_output=True,text=True,timeout=3)
    assert r.returncode!=0 and 'Hardware disabled' in r.stderr
    assert 'selected interface' not in r.stderr

def test_loop_and_lpf_refused(fixture,tmp_path):
    for key,value,expected in [('loop_trajectory',True,'Loop playback'),('q_target_lpf_alpha',.8,'LPF changes parity')]:
        cfg=yaml.safe_load((ROOT/'configs/x86_cpu.yaml').read_text());cfg['FSM']['OmniXtreme'][key]=value
        with tempfile.NamedTemporaryFile(mode='w',suffix='.yaml',dir=ROOT/'configs') as f:
            yaml.safe_dump(cfg,f);f.flush();r=invoke(fixture,tmp_path,f.name)
            assert r.returncode!=0 and expected in r.stderr

def test_reference_fps_and_norm_rejected():
    d=dict(np.load(ROOT/'artifacts/policy/exported/official_quiet.npz'));d['fps']=np.array([60])
    with pytest.raises(ValueError,match='50 Hz'):validate_motion(d)
    d['fps']=np.array([50]);d['body_quat_w'][0,9]=0
    with pytest.raises(ValueError,match='normalized'):validate_motion(d)
