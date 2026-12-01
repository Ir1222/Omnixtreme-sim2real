from common import *
import datetime

def read(name):
    path=ROOT/'reports'/f'{name}.json'
    return json.loads(path.read_text()) if path.exists() else None

def main():
    names=['parity_cpu','parity_cuda','parity_changing_reference','sim2sim_official','sim2sim_unitree','benchmark_sim2sim_unitree','fault_tests']
    data={name:read(name) for name in names}
    lines=['# Deployment 测试报告','',f'生成时间：{datetime.datetime.now().astimezone().isoformat()}','',
        '本报告由保存的 JSON/NPZ/CSV 自动汇总。所有网络执行仅使用 loopback，未连接 Jetson 或真实机器人。图形功能的追加验证见 [VIEWER_TEST_REPORT](VIEWER_TEST_REPORT.md)。',
        '', '## 验收结果','', '| 实验 | 状态 | 样本/周期 |','|---|---|---|']
    for name,r in data.items():
        count=r.get('frames',r.get('checks',{}).get('target',{}).get('shape',['—'])[0]) if r else '—'
        lines.append(f'| [{name}]({name}.json) | {"PASS" if r and r.get("passed") else "未通过/未运行"} | {count} |')
    lines+=['','离线安全测试：见 [pytest.log](pytest.log)。DDS packet 层测试：见 [ctest.log](ctest.log)。',
        '', '## 数值对齐最大绝对误差','', '| 张量 | CPU | CUDA FP32 | 变化 reference 1000 帧 |','|---|---|---|---|']
    if data['parity_cuda']:
        for key in data['parity_cuda']['checks']:
            vals=[]
            for name in ['parity_cpu','parity_cuda','parity_changing_reference']:
                r=data[name];vals.append(f'{r["checks"][key]["max_abs"]:.7g}' if r else '未测')
            lines.append('| '+key+' | '+' | '.join(vals)+' |')
    lines+=['','阈值为 atol=2e-4、rtol=2e-4；quaternion 使用共同 wxyz 约定直接比较。',
        '', '## 延迟（毫秒）','', '| 实验 | 阶段 | n | mean | P95 | P99 | max | >20 ms |','|---|---|---|---|---|---|---|---|']
    for name in names:
        r=data[name]
        if not r:continue
        for stage,t in r.get('latency_ms',{}).items():
            lines.append(f'| {name} | {stage} | {t["n"]} | {t["mean"]:.3f} | {t["p95"]:.3f} | {t["p99"]:.3f} | {t["max"]:.3f} | {t["over_20ms"]} |')
    lines+=['','30 次 warmup 排除。GPU 输出已回到 host 后计时。control_cycle 是计算到 target 提交的耗时；独立 DDS publish 和 policy start 周期见对应 JSON，不是实际电机响应延迟。',
        '', '## 闭环行为与官方 Python baseline','', '| 模型 | DDS 最低 root 高度 m | DDS 最低 tilt_z | Python 最低 root 高度 m | 独立闭环 joint RMSE rad | 在线 target parity 最大误差 rad | 实测 Hz |','|---|---|---|---|---|---|---|']
    comparisons={}
    for model in ['official','unitree']:
        r=data['sim2sim_'+model];py=read('official_'+model)
        if not r or not py:continue
        a=np.load(ROOT/f'reports/raw/sim2sim_{model}.npz')['q'];b=np.load(ROOT/f'reports/raw/official_{model}.npz')['qpos'][:,7:]
        n=min(len(a),len(b));rmse=float(np.sqrt(np.mean((a[:n]-b[:n])**2)))
        comparisons[model]=dict(n=n,joint_rmse=rmse)
        lines.append(f'| {model} | {r["root_height_min"]:.6f} | {r["tilt_z_min"]:.6f} | {py["root_height_min"]:.6f} | {rmse:.7f} | {r["online_target_check"]["target"]["max_abs"]:.7g} | {r["observed_policy_hz"]:.5f} |')
    lines+=['','稳定性只统计 command_active 阶段。正常结束转入阻尼后，未机械支撑的仿真机器人可能下落；这不属于继续跟踪，实机必须安排防跌落支撑。独立闭环 RMSE 受 DDS 采样和调度影响，不能用来代替共同输入的 parity。',
        '', '## 安全注入','']
    if data['fault_tests']:
        for name,r in data['fault_tests']['checks'].items():lines.append(f'- {name}: fault_latched={r["fault_latched"]}, damping_after_fault={r["damping_after_fault"]}, passed={r["passed"]}。')
    lines+=['', '## 保留的失败实验','',
        'PD-bias 合成站姿 `standing_smoke.npz` 在 Unitree 原生场景的初始零 target PD 步之后触发 **5 rad/s 关节速度保护**，控制器在第一个 inference 前进入 FAULT。见 [原始控制器日志](raw/synthetic_bias_guard_rejection_ctrl.log) 和 [失败结果](synthetic_bias_guard_rejection.json)。没有放宽保护阈值。这说明随意选择的合成初态不等于已验收的静止姿态。',
        '',
        '长时 benchmark 改用 `quiet_hold_benchmark.npz`：明确标注的合成 20 秒保持轨迹，重复官方低动态片段的首帧姿态，reference 速度设零；文件有限长、不循环。它独立于默认的未经重采样官方片段，用来增加延迟样本量，不用于证明高动态跟踪能力。',
        '', '## 可得出的结论与尚未验证的部分','',
        '- 本机 CUDA FP32 的共同输入 parity 和已列出的有限 DDS Sim2Sim 用例按数据判定。每次运行都保留超时统计；普通 Linux 上有限采样不证明硬实时最坏界。',
        '- CPU 可用于诊断和 parity；若表中 max 或任一样本超过 20 ms，即不满足该次测量的严格 50 Hz 计算预算。',
        '- 没有测试 Jetson Orin NX 的功耗/热状态与时延，也没有测试真实 G1、真实固件通信 watchdog、真实摩擦/延迟/接触。',
        '- 没有重新训练、导出或修改官方 checkpoint。官方 X1 顺序异常保留在 parity 基线，高动态硬件曲线未验收。',
        '- 默认 hardware_enabled=false。实机必须重新确认目标环境、通过 preflight，并由操作者人工启动。',
        '', '## 复现','', '```bash','bash scripts/validate.sh',
        '# 更长的 1000 周期 Unitree 场景采样：合成静止工程轨迹，不是默认官方片段',
        '.venv/bin/python scripts/prepare_hold_benchmark.py',
        'bash scripts/launch_sim2sim.sh --model unitree --config configs/benchmark_hold.yaml --name benchmark_sim2sim_unitree',
        '.venv/bin/python scripts/report.py','```','']
    (ROOT/'reports/TEST_REPORT.md').write_text('\n'.join(lines))
    (ROOT/'reports/closed_loop_comparison.json').write_text(json.dumps(comparisons,indent=2)+'\n')
    print('Wrote reports/TEST_REPORT.md')
if __name__=='__main__':main()
