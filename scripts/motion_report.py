"""Rebuild the motion diagnosis from preserved measurements, without DDS."""
from pathlib import Path
import hashlib,json
from datetime import datetime
import numpy as np

ROOT=Path(__file__).resolve().parents[1]

def main():
    reports=ROOT/'reports'
    old=np.genfromtxt(reports/'motion_diagnosis_before_fix/sim2sim_viewer_official_physics.csv',delimiter=',',names=True)
    active=old['command_active']>0
    end=float(old['wall_s'][active][-1]);tail=old['wall_s']>end
    below=old['wall_s'][(old['root_z']<.5)&tail]
    source=ROOT/'artifacts/official_motion_download';ref=np.load(source,allow_pickle=False)
    quat=ref['body_quat_w'][:,0];tilt=1-2*(quat[:,1]**2+quat[:,2]**2)
    cpp=json.loads((reports/'official_motion_full.json').read_text())
    py=json.loads((reports/'official_full_official.json').read_text())
    record={
        'generated_at':datetime.now().astimezone().isoformat(),
        'official_motion':{
            'url':'https://drive.google.com/file/d/1-LXEmUfW80BXYQ0tAZx341PzY8u14Z9Q/view',
            'path':str(source),'bytes':source.stat().st_size,
            'sha256':hashlib.sha256(source.read_bytes()).hexdigest(),
            'frames':len(ref['joint_pos']),'fps':50,
            'max_abs_joint_velocity':float(abs(ref['joint_vel']).max()),
            'max_joint_excursion_rad':float(np.ptp(ref['joint_pos'],axis=0).max()),
            'reference_root_height_min':float(ref['body_pos_w'][:,0,2].min()),
            'reference_root_height_final':float(ref['body_pos_w'][-1,0,2]),
            'reference_tilt_z_min':float(tilt.min()),'reference_tilt_z_final':float(tilt[-1])},
        'preserved_user_run':{
            'active_start_wall_s':float(old['wall_s'][active][0]),'active_end_wall_s':end,
            'active_root_height_min':float(old['root_z'][active].min()),
            'active_tilt_z_min':float(old['tilt_z'][active].min()),
            'after_release_root_height_min':float(old['root_z'][tail].min()),
            'seconds_from_last_active_sample_to_below_0_5m':float(below[0]-end) if len(below) else None},
        'full_cpp_report':'official_motion_full.json','full_python_report':'official_full_official.json',
        'dynamic_tracking_certified':False,'real_robot_tested':False,
    }
    (reports/'MOTION_DIAGNOSIS.json').write_text(json.dumps(record,indent=2)+'\n')
    s=record['official_motion'];u=record['preserved_user_run'];lat=cpp['latency_ms']
    rows='\n'.join(f"| {stage} | {v['mean']:.3f} | {v['p95']:.3f} | {v['p99']:.3f} | {v['max']:.3f} | {v['over_20ms']} |" for stage,v in lat.items())
    text=f'''# 为什么看到站立后摔倒，以及如何运行完整官方 motion

生成时间：{record['generated_at']}。数据来自保留的用户运行日志和本轮重新执行，不连接真实机器人。

## 结论与原始证据

没有漏下载 motion，也没有替换成站立 checkpoint。作者 [README 的 Set motion path](https://github.com/Perkins729/OmniXtreme/blob/6f2716d1b1d1132d513d86beb2193f5b18f11fcd/README.md) 链接的 [motion.npz]({s['url']}) 已保存为 `artifacts/official_motion_download`；本轮也重新打开下载页，HTTP 200，标题为 `motion.npz - Google Drive`。

原文件 {s['bytes']} bytes、{s['frames']} 帧、50 Hz，SHA256 为 `{s['sha256']}`。最大 reference 关节速度 {s['max_abs_joint_velocity']:.3f} rad/s，最大关节位置跨度 {s['max_joint_excursion_rad']:.3f} rad，包含倒立和低位动作。因此它并不是一条只有站立的 motion。

此前默认选择的是该文件的 `[6738,6989)` 静止片段，250 个控制周期、5 秒。这样满足最初的低动态默认要求，但先前文档没有把这个选择和完整动作入口解释清楚。

用户看到的那次运行已完整保存在 [motion_diagnosis_before_fix](motion_diagnosis_before_fix/)：

- controller 日志在 15:33:44.610 进入 OmniXtreme，15:33:49.610 转 Passive，最终 `STOP status=COMPLETE`。
- 位置控制期间 pelvis 最低 {u['active_root_height_min']:.6f} m，最低 tilt_z 为 {u['active_tilt_z_min']:.6f}，处于直立状态。
- 控制停止后只剩阻尼；约 {u['seconds_from_last_active_sample_to_below_0_5m']:.3f} 秒后高度低于 0.5 m，记录最低 {u['after_release_root_height_min']:.6f} m。因而画面中的下落发生在跟踪结束之后。

![原运行的控制阶段和释放后下落](raw/motion_diagnosis.png)

## 现在直接使用的命令

在图形桌面或远程桌面的终端，从工程根目录执行：

```bash
cd /home/han/pyx/omnixtreme_deploy
# 完整官方 motion：从第 0 帧开始，7467 周期，约 149 秒，单次执行
bash scripts/launch_sim2sim.sh --scene official --motion official --viewer

# 同一入口，仅执行前 10 秒，便于快速观察动作；单独执行
bash scripts/launch_sim2sim.sh --scene official --motion official --steps 500 --viewer
```

`--scene` 选择物理模型，`--motion official` 选择完整 reference，官方 checkpoint 不变。省略 `--motion` 仍使用原来的 5 秒静止片段。没有图形桌面时去掉 `--viewer`，即可无窗口运行。完整 motion 在启动时自动准备，无需再次下载或编辑 YAML。

GUI 现在在释放位置控制时暂停物理，明确显示 `Control stopped - PHYSICS PAUSED (not balancing)`，随后关闭。暂停不代表机器人仍在自主平衡；故障释放同样暂停，但 controller 日志仍记录 FAULT。`--show-damping` 可以查看原来的释放后下落。headless 默认保留阻尼演化。

## 完整官方动作实测

本机 x86-64、RTX 4090 D、ORT CUDA FP32。C++ DDS 仿真和官方 Python 基线使用相同原始 motion、噪声 tape、checkpoint；Python 基线调用未修改的官方 observation 方法和 PD/envelope。独立闭环受 DDS 采样时刻影响，不要求轨迹逐位一致。

| 测量 | 官方 reference | 官方 Python 基线 | C++ DDS + GUI |
|---|---:|---:|---:|
| 控制周期 | 7467 | {py['frames']} | {cpp['frames']} |
| 相对 reference 的关节 RMSE rad | — | {py['joint_tracking_rmse_rad']:.6f} | {cpp['joint_tracking_rmse_rad']:.6f} |
| 最大关节跨度 rad | {s['max_joint_excursion_rad']:.3f} | {py['observed_joint_excursion_rad']:.3f} | {cpp['observed_joint_excursion_rad']:.3f} |
| 最低 pelvis 高度 m | {s['reference_root_height_min']:.6f} | {py['root_height_min']:.6f} | {cpp['root_height_min']:.6f} |
| 末帧 pelvis 高度 m | {s['reference_root_height_final']:.6f} | {py['final_root_height']:.6f} | {cpp['active_final_root_height']:.6f} |
| 末帧 tilt_z | {s['reference_tilt_z_final']:.6f} | {py['final_tilt_z']:.6f} | {cpp['active_final_tilt_z']:.6f} |

reference 本身也接近地面并发生翻转，最后一帧也不是直立站姿。因此“全程 pelvis >0.5 m、tilt_z >0.54”的静止判据不适用于此 motion。以上是实测跟踪误差及姿态证据，不是对每个高动态接触动作的安全认证。

对录制的同一组 C++ 在线状态重新运行官方 Python，7467 帧最终 target 最大绝对误差为 **{cpp['online_target_check']['target']['max_abs']:.8g} rad**。C++ 实测平均频率 {cpp['observed_policy_hz']:.6f} Hz，计算周期没有超过 20 ms。

| 阶段 | mean ms | P95 ms | P99 ms | max ms | 超过 20 ms |
|---|---:|---:|---:|---:|---:|
{rows}

[C++ 完整记录](official_motion_full.json) · [Python 完整记录](official_full_official.json) · [实际动态截图](raw/official_motion_inverted.png)

## 仿真与硬件边界

完整 motion 使用独立的 `sim_full_motion: true` 配置，仅允许 `simulation / lo / domain 42 / hardware_enabled: false`。它跳过倾角、5 rad/s 实测速度和实测关节位置三项低动态停止阈值，以允许官方 reference 的翻转和快速动作；有限值、CRC、通信/推理超时、官方 torque-speed envelope 仍保留。原默认配置与实机配置的保护不变。

完整动作 JSON 的 `passed` 仅表示 `qualification_scope` 所声明的执行完成、数值对齐、计算预算通过；`dynamic_tracking_certified: false`。它不授予高动态实机资格，实机入口强制拒绝这个 profile。不要把前 10 秒的截断末姿态当作安全实机停止姿态。

回归结果见 [TEST_REPORT](TEST_REPORT.md)、[pytest](pytest.log)、[GUI 回归](VIEWER_TEST_REPORT.md)：19 项 pytest、DDS 数据包测试、通信超时和推理卡顿注入通过；默认两套物理场景和 1000 周期保持通过。`launch_real.sh` 只完成离线准入检查，未初始化实机 DDS。Jetson 和真实 G1 未实测。
'''
    (reports/'MOTION_DIAGNOSIS.md').write_text(text)
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    physics=np.genfromtxt(reports/'raw/official_motion_full_physics.csv',delimiter=',',names=True)
    baseline=np.load(reports/'raw/official_full_official.npz')
    fig,axes=plt.subplots(2,1,figsize=(11,7),layout='constrained')
    ax=axes[0];ax.plot(old['wall_s'],old['root_z'],label='Recorded pelvis height',color='#2463ad')
    ax.axvspan(float(old['wall_s'][active][0]),end,color='#67b87e',alpha=.18,label='Position control active')
    ax.axvspan(end,float(old['wall_s'][-1]),color='#ed7b64',alpha=.22,label='Control released: damping only')
    ax.set(title='Original 5-second quiet demo: descent starts after control release',xlabel='Wall time (s)',ylabel='Pelvis height (m)');ax.legend(loc='lower left')
    ax=axes[1];a=physics['command_active']>0
    ax.plot(np.arange(len(ref['joint_pos']))/50,ref['body_pos_w'][:,0,2],label='Official reference',lw=1.5,color='#333333')
    ax.plot((np.arange(py['frames'])+1)/50,baseline['root_height'],label='Official Python baseline',alpha=.7,lw=.8,color='#db8838')
    ax.plot(physics['sim_s'][a][::5],physics['root_z'][a][::5],label='C++ DDS',alpha=.7,lw=.8,color='#2463ad')
    ax.set(title='Full official motion: low poses are also present in the reference',xlabel='Motion / simulation time (s)',ylabel='Pelvis height (m)');ax.legend(loc='upper right')
    for ax in axes:ax.grid(alpha=.2)
    fig.savefig(reports/'raw/motion_diagnosis.png',dpi=160);plt.close(fig)
    print('Wrote reports/MOTION_DIAGNOSIS.md, .json and raw/motion_diagnosis.png')

if __name__=='__main__':main()
