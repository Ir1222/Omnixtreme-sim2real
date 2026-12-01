# 为什么看到站立后摔倒，以及如何运行完整官方 motion

生成时间：2026-12-01T16:09:11.128003+08:00。数据来自保留的用户运行日志和本轮重新执行，不连接真实机器人。

## 结论与原始证据

没有漏下载 motion，也没有替换成站立 checkpoint。作者 [README 的 Set motion path](https://github.com/Perkins729/OmniXtreme/blob/6f2716d1b1d1132d513d86beb2193f5b18f11fcd/README.md) 链接的 [motion.npz](https://drive.google.com/file/d/1-LXEmUfW80BXYQ0tAZx341PzY8u14Z9Q/view) 已保存为 `artifacts/official_motion_download`；本轮也重新打开下载页，HTTP 200，标题为 `motion.npz - Google Drive`。

原文件 13384450 bytes、7468 帧、50 Hz，SHA256 为 `efc8f7fa86df93f00c371d3e9d7d4183d4c72e8dfd08056bd4ddea69fd6d4155`。最大 reference 关节速度 23.732 rad/s，最大关节位置跨度 4.098 rad，包含倒立和低位动作。因此它并不是一条只有站立的 motion。

此前默认选择的是该文件的 `[6738,6989)` 静止片段，250 个控制周期、5 秒。这样满足最初的低动态默认要求，但先前文档没有把这个选择和完整动作入口解释清楚。

用户看到的那次运行已完整保存在 [motion_diagnosis_before_fix](motion_diagnosis_before_fix/)：

- controller 日志在 15:33:44.610 进入 OmniXtreme，15:33:49.610 转 Passive，最终 `STOP status=COMPLETE`。
- 位置控制期间 pelvis 最低 0.779177 m，最低 tilt_z 为 0.999763，处于直立状态。
- 控制停止后只剩阻尼；约 0.548 秒后高度低于 0.5 m，记录最低 0.433806 m。因而画面中的下落发生在跟踪结束之后。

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
| 控制周期 | 7467 | 7467 | 7467 |
| 相对 reference 的关节 RMSE rad | — | 0.101155 | 0.105929 |
| 最大关节跨度 rad | 4.098 | 4.299 | 4.229 |
| 最低 pelvis 高度 m | 0.061088 | 0.057398 | 0.056345 |
| 末帧 pelvis 高度 m | 0.312094 | 0.314131 | 0.313232 |
| 末帧 tilt_z | 0.591114 | 0.603024 | 0.608740 |

reference 本身也接近地面并发生翻转，最后一帧也不是直立站姿。因此“全程 pelvis >0.5 m、tilt_z >0.54”的静止判据不适用于此 motion。以上是实测跟踪误差及姿态证据，不是对每个高动态接触动作的安全认证。

对录制的同一组 C++ 在线状态重新运行官方 Python，7467 帧最终 target 最大绝对误差为 **7.0091337e-06 rad**。C++ 实测平均频率 49.999980 Hz，计算周期没有超过 20 ms。

| 阶段 | mean ms | P95 ms | P99 ms | max ms | 超过 20 ms |
|---|---:|---:|---:|---:|---:|
| FK | 0.676 | 0.796 | 0.889 | 1.282 | 0 |
| Base | 1.065 | 1.172 | 1.250 | 1.954 | 0 |
| Residual | 0.079 | 0.099 | 0.126 | 0.251 | 0 |
| control_cycle | 1.829 | 2.045 | 2.169 | 3.205 | 0 |

[C++ 完整记录](official_motion_full.json) · [Python 完整记录](official_full_official.json) · [实际动态截图](raw/official_motion_inverted.png)

## 仿真与硬件边界

完整 motion 使用独立的 `sim_full_motion: true` 配置，仅允许 `simulation / lo / domain 42 / hardware_enabled: false`。它跳过倾角、5 rad/s 实测速度和实测关节位置三项低动态停止阈值，以允许官方 reference 的翻转和快速动作；有限值、CRC、通信/推理超时、官方 torque-speed envelope 仍保留。原默认配置与实机配置的保护不变。

完整动作 JSON 的 `passed` 仅表示 `qualification_scope` 所声明的执行完成、数值对齐、计算预算通过；`dynamic_tracking_certified: false`。它不授予高动态实机资格，实机入口强制拒绝这个 profile。不要把前 10 秒的截断末姿态当作安全实机停止姿态。

回归结果见 [TEST_REPORT](TEST_REPORT.md)、[pytest](pytest.log)、[GUI 回归](VIEWER_TEST_REPORT.md)：19 项 pytest、DDS 数据包测试、通信超时和推理卡顿注入通过；默认两套物理场景和 1000 周期保持通过。`launch_real.sh` 只完成离线准入检查，未初始化实机 DDS。Jetson 和真实 G1 未实测。
