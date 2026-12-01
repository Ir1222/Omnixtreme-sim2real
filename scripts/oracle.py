"""Exercise the unmodified official Python observation functions.

Only I/O, viewer and RNG are injected. The envelope is compiled directly from the
official main_loop AST, so this test cannot accidentally validate two rewrites.
"""
from common import *
import ast, copy, contextlib, io, types
from scipy.spatial.transform import Rotation as R
from omegaconf import OmegaConf

def extract_envelope():
    tree=ast.parse((OFFICIAL/'deploy_mujoco.py').read_text())
    cls=next(n for n in tree.body if isinstance(n,ast.ClassDef) and n.name=='DeployNode')
    loop=next(n for n in cls.body if isinstance(n,ast.FunctionDef) and n.name=='main_loop')
    lines=(OFFICIAL/'deploy_mujoco.py').read_text().splitlines()
    start=next(i for i,l in enumerate(lines) if 'actions_scaled = whole_body_action' in l)
    end=next(i for i in range(start,len(lines)) if 'self.angles = angles.cpu().numpy()' in lines[i])
    body='\n'.join(l[16:] for l in lines[start:end+1])
    source='def envelope(self, whole_body_action):\n'+ '\n'.join('    '+l for l in body.splitlines())+'\n    return actions_scaled, angles\n'
    ns=dict(torch=torch,np=np)
    exec(compile(source,'<official deploy_mujoco.py envelope>','exec'),ns)
    return ns['envelope']

class Recorder:
    def __init__(self,s):self.s=s;self.last=None
    def run(self,*args,**kwargs):self.last=self.s.run(*args,**kwargs);return self.last

class Oracle:
    def __init__(self,motion,provider='cpu'):
        self.node=official.DeployNode.__new__(official.DeployNode)
        n=self.node;n.device='cpu';n.start_policy=True;n.initial_yaw=0.;n.bm_anchor_id=9
        n.quat_xyzw_r=np.array([0.,0.,0.,1.]);n.quat_wxyz_r=np.array([1.,0.,0.,0.])
        n.config=OmegaConf.load(OFFICIAL/'configs/config.yaml')
        n.motion_res_buf=official.get_npz_motion(str(motion),'cpu')
        n.prev_action=torch.zeros(29);n.prev_base_action=torch.zeros(29);n._last_base_action_env=torch.zeros(1,29)
        n.history_data=torch.zeros(15,90)
        n.obs_dict=dict(real_obs=torch.zeros(1,90),command_obs=torch.zeros(1,64),residual_obs=torch.zeros(1,183),real_historical_obs_raw=n.history_data[None])
        n.residual_policy=True
        n.env=types.SimpleNamespace(num_actions=29,default_dof_pos=torch.tensor(official.PD_BIAS_JOINT_POS,dtype=torch.float32)[None],
            action_scale=official.ACTION_SCALE.clone(),mj_data=types.SimpleNamespace(qpos=np.zeros(36),qvel=np.zeros(35)),
            X1=torch.tensor(official.X1_list),X2=torch.tensor(official.X2_list),Y1=torch.tensor(official.Y1_list),Y2=torch.tensor(official.Y2_list),
            v_eps=.01,p_gains_tensor=torch.tensor(official.P_GAINS,dtype=torch.float32),d_gains_tensor=torch.tensor(official.D_GAINS,dtype=torch.float32))
        n.clip_mode='envelope'
        self.fk=Recorder(session(OFFICIAL/'policy/fk_trt.onnx',provider));n.fk_quat_session=self.fk
        self.base=session(OFFICIAL/'policy/base_policy_trt.onnx',provider)
        self.residual=session(OFFICIAL/'policy/residual_policy.onnx',provider)
        self.envelope=extract_envelope();self.i=0
    def step(self,s):
        n=self.node;i=self.i
        n.env.mj_data.qpos[3:7]=s['quat'];n.env.mj_data.qpos[7:]=s['q']
        n.env.mj_data.qvel[3:6]=s['omega'];n.env.mj_data.qvel[6:]=s['dq']
        n.episode_length_buf=torch.tensor([i])
        rand_like,randn=torch.rand_like,torch.randn
        def supplied_uniform(t,*a,**kw):
            if t.numel()==3:return torch.as_tensor((s['gyro_noise']/.1+1)/2,dtype=t.dtype).reshape(t.shape)
            return torch.full_like(t,.5)
        try:
            torch.rand_like=supplied_uniform
            torch.randn=lambda *a,**kw: torch.from_numpy(s['initial_noise'].copy())[None]
            n.lowlevel_state_mujoco()
            if i==0:
                ref=n.motion_res_buf[0]['rg_rot_t'][0][0].numpy()
                diff=(R.from_quat(ref)*R.from_quat(n.quat_xyzw_r).inv()).as_euler('xyz')
                n.initial_yaw=-diff[2]
            n.compute_observations()
        finally:torch.rand_like=rand_like;torch.randn=randn
        feed={k:n.obs_dict[k].numpy().reshape(1,-1).astype(np.float32) for k in ('real_obs','command_obs','real_historical_obs_raw','initial_noise')}
        a_base=self.base.run(None,feed)[0]
        n._last_base_action_env=torch.from_numpy(a_base.copy())
        n.obs_dict['residual_obs'][:,-29:]=n._last_base_action_env[:,official.INV_PERM]
        res_obs=n.obs_dict['residual_obs'].numpy().copy()
        res=self.residual.run(None,{'obs':res_obs})[0][:,official.PERM]
        action=a_base+res
        n.prev_action=torch.from_numpy(action[0].copy());n.prev_base_action=torch.from_numpy(a_base[0].copy())
        with contextlib.redirect_stdout(io.StringIO()):scaled,target=self.envelope(n,n.prev_action)
        self.i+=1
        return dict(real_obs=feed['real_obs'][0],command_obs=feed['command_obs'][0],history=feed['real_historical_obs_raw'][0],
            fk_pos=self.fk.last[0].reshape(-1),fk_rot=self.fk.last[1].reshape(-1),base=a_base[0],
            residual_obs=res_obs[0],residual=res[0],action=action[0],scaled=scaled.numpy().reshape(-1),target=target.numpy().reshape(-1))

def run(fixture,motion,provider):
    o=Oracle(motion,provider);out={}
    for i in range(len(fixture['q'])):
        r=o.step({k:fixture[k][i] for k in ['q','dq','quat','omega','initial_noise','gyro_noise']})
        for k,v in r.items():out.setdefault(k,[]).append(v)
    return {k:np.array(v,dtype=np.float32) for k,v in out.items()}
