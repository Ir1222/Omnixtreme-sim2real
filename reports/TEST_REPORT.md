# Deployment 测试报告

生成时间：2026-12-01T16:04:50.052048+08:00

本报告由保存的 JSON/NPZ/CSV 自动汇总。所有网络执行仅使用 loopback，未连接 Jetson 或真实机器人。图形功能的追加验证见 [VIEWER_TEST_REPORT](VIEWER_TEST_REPORT.md)。

## 验收结果

| 实验 | 状态 | 样本/周期 |
|---|---|---|
| [parity_cpu](parity_cpu.json) | PASS | 250 |
| [parity_cuda](parity_cuda.json) | PASS | 250 |
| [parity_changing_reference](parity_changing_reference.json) | PASS | 1000 |
| [sim2sim_official](sim2sim_official.json) | PASS | 250 |
| [sim2sim_unitree](sim2sim_unitree.json) | PASS | 250 |
| [benchmark_sim2sim_unitree](benchmark_sim2sim_unitree.json) | PASS | 1000 |
| [fault_tests](fault_tests.json) | PASS | — |

离线安全测试：见 [pytest.log](pytest.log)。DDS packet 层测试：见 [ctest.log](ctest.log)。

## 数值对齐最大绝对误差

| 张量 | CPU | CUDA FP32 | 变化 reference 1000 帧 |
|---|---|---|---|
| real_obs | 0.0005187988 | 0.0009098053 | 0.0001478195 |
| command_obs | 5.215406e-07 | 5.215406e-07 | 5.960464e-07 |
| history | 0.0005187988 | 0.0009098053 | 0.0001478195 |
| fk_pos | 6.519258e-09 | 6.519258e-09 | 5.960464e-08 |
| fk_rot | 1.788139e-07 | 1.788139e-07 | 2.384186e-07 |
| base | 0.0005187988 | 0.0009098053 | 0.0001478195 |
| residual_obs | 0.0005187988 | 0.0009098053 | 0.0001478195 |
| residual | 0.0002470016 | 0.0004262924 | 9.202957e-05 |
| action | 0.00041008 | 0.000705719 | 0.0001311302 |
| scaled | 0.0001444817 | 0.0002493858 | 4.029274e-05 |
| target | 5.996227e-05 | 0.0001008511 | 2.300739e-05 |

阈值为 atol=2e-4、rtol=2e-4；quaternion 使用共同 wxyz 约定直接比较。

## 延迟（毫秒）

| 实验 | 阶段 | n | mean | P95 | P99 | max | >20 ms |
|---|---|---|---|---|---|---|---|
| parity_cpu | FK | 250 | 0.124 | 0.142 | 0.150 | 0.160 | 0 |
| parity_cpu | Base | 250 | 15.137 | 16.858 | 17.916 | 28.190 | 1 |
| parity_cpu | Residual | 250 | 0.175 | 0.223 | 0.239 | 0.250 | 0 |
| parity_cpu | control_cycle | 250 | 15.443 | 17.158 | 18.236 | 28.481 | 1 |
| parity_cuda | FK | 250 | 0.358 | 0.401 | 0.428 | 0.579 | 0 |
| parity_cuda | Base | 250 | 0.908 | 0.940 | 0.960 | 1.297 | 0 |
| parity_cuda | Residual | 250 | 0.060 | 0.067 | 0.076 | 0.115 | 0 |
| parity_cuda | control_cycle | 250 | 1.330 | 1.398 | 1.493 | 1.693 | 0 |
| parity_changing_reference | FK | 1000 | 0.357 | 0.424 | 0.504 | 0.679 | 0 |
| parity_changing_reference | Base | 1000 | 0.899 | 0.961 | 1.055 | 2.387 | 0 |
| parity_changing_reference | Residual | 1000 | 0.059 | 0.069 | 0.083 | 0.345 | 0 |
| parity_changing_reference | control_cycle | 1000 | 1.320 | 1.455 | 1.619 | 2.925 | 0 |
| sim2sim_official | FK | 250 | 0.656 | 1.048 | 1.209 | 1.226 | 0 |
| sim2sim_official | Base | 250 | 1.064 | 1.520 | 1.720 | 1.944 | 0 |
| sim2sim_official | Residual | 250 | 0.077 | 0.090 | 0.175 | 0.203 | 0 |
| sim2sim_official | control_cycle | 250 | 1.806 | 2.657 | 3.062 | 3.196 | 0 |
| sim2sim_unitree | FK | 250 | 0.677 | 0.886 | 1.174 | 1.339 | 0 |
| sim2sim_unitree | Base | 250 | 1.059 | 1.167 | 1.848 | 2.540 | 0 |
| sim2sim_unitree | Residual | 250 | 0.080 | 0.112 | 0.190 | 0.248 | 0 |
| sim2sim_unitree | control_cycle | 250 | 1.825 | 2.181 | 3.146 | 3.408 | 0 |
| benchmark_sim2sim_unitree | FK | 1000 | 0.664 | 0.832 | 1.024 | 2.273 | 0 |
| benchmark_sim2sim_unitree | Base | 1000 | 1.040 | 1.123 | 1.540 | 2.400 | 0 |
| benchmark_sim2sim_unitree | Residual | 1000 | 0.081 | 0.120 | 0.157 | 0.231 | 0 |
| benchmark_sim2sim_unitree | control_cycle | 1000 | 1.795 | 2.070 | 2.708 | 3.793 | 0 |

30 次 warmup 排除。GPU 输出已回到 host 后计时。control_cycle 是计算到 target 提交的耗时；独立 DDS publish 和 policy start 周期见对应 JSON，不是实际电机响应延迟。

## 闭环行为与官方 Python baseline

| 模型 | DDS 最低 root 高度 m | DDS 最低 tilt_z | Python 最低 root 高度 m | 独立闭环 joint RMSE rad | 在线 target parity 最大误差 rad | 实测 Hz |
|---|---|---|---|---|---|---|
| official | 0.779604 | 0.999781 | 0.779660 | 0.0025670 | 1.251698e-06 | 49.99943 |
| unitree | 0.777347 | 0.999627 | 0.777483 | 0.0027414 | 7.152557e-07 | 49.99942 |

稳定性只统计 command_active 阶段。正常结束转入阻尼后，未机械支撑的仿真机器人可能下落；这不属于继续跟踪，实机必须安排防跌落支撑。独立闭环 RMSE 受 DDS 采样和调度影响，不能用来代替共同输入的 parity。

## 安全注入

- dds_timeout: fault_latched=True, damping_after_fault=True, passed=True。
- inference_stall: fault_latched=True, damping_after_fault=True, passed=True。

## 保留的失败实验

PD-bias 合成站姿 `standing_smoke.npz` 在 Unitree 原生场景的初始零 target PD 步之后触发 **5 rad/s 关节速度保护**，控制器在第一个 inference 前进入 FAULT。见 [原始控制器日志](raw/synthetic_bias_guard_rejection_ctrl.log) 和 [失败结果](synthetic_bias_guard_rejection.json)。没有放宽保护阈值。这说明随意选择的合成初态不等于已验收的静止姿态。

长时 benchmark 改用 `quiet_hold_benchmark.npz`：明确标注的合成 20 秒保持轨迹，重复官方低动态片段的首帧姿态，reference 速度设零；文件有限长、不循环。它独立于默认的未经重采样官方片段，用来增加延迟样本量，不用于证明高动态跟踪能力。

## 可得出的结论与尚未验证的部分

- 本机 CUDA FP32 的共同输入 parity 和已列出的有限 DDS Sim2Sim 用例按数据判定。每次运行都保留超时统计；普通 Linux 上有限采样不证明硬实时最坏界。
- CPU 可用于诊断和 parity；若表中 max 或任一样本超过 20 ms，即不满足该次测量的严格 50 Hz 计算预算。
- 没有测试 Jetson Orin NX 的功耗/热状态与时延，也没有测试真实 G1、真实固件通信 watchdog、真实摩擦/延迟/接触。
- 没有重新训练、导出或修改官方 checkpoint。官方 X1 顺序异常保留在 parity 基线，高动态硬件曲线未验收。
- 默认 hardware_enabled=false。实机必须重新确认目标环境、通过 preflight，并由操作者人工启动。

## 复现

```bash
bash scripts/validate.sh
# 更长的 1000 周期 Unitree 场景采样：合成静止工程轨迹，不是默认官方片段
.venv/bin/python scripts/prepare_hold_benchmark.py
bash scripts/launch_sim2sim.sh --model unitree --config configs/benchmark_hold.yaml --name benchmark_sim2sim_unitree
.venv/bin/python scripts/report.py
```
