# 源码审计与兼容性决策

所有结论针对 `repos.lock.json` 的固定版本。主要来源：

- [官方 deploy_mujoco.py](https://github.com/Perkins729/OmniXtreme/blob/6f2716d1b1d1132d513d86beb2193f5b18f11fcd/deploy_mujoco.py)
- [第三方 State_OmniXtreme.cpp](https://github.com/lekangwan/unitree_cpp_deploy/blob/fd27ca1156ced9be3828cbf6c3f50d78e9665908/deploy/robots/g1/src/State_OmniXtreme.cpp)
- [官方 Unitree RL Lab](https://github.com/unitreerobotics/unitree_rl_lab/tree/4960b84732b0c2ec593dccbfe963fda1bcd7b1e3/deploy)
- [Unitree MuJoCo G1Bridge](https://github.com/unitreerobotics/unitree_mujoco/blob/1eb6642e3f3fdfb7fb13a9794fd6a2dd93ea0e7d/simulate/src/unitree_sdk2_bridge.h)

2026-12-01 重新审计确认：本项目此前的 exported ONNX 是官方权重的软链接，三个文件与官方 Git commit 内的 blob SHA256 一致；该 commit 也与查询时的官方远端 HEAD 一致。现在已增加显式 `checkpoint_dir: vendor/OmniXtreme/policy`，C++ 直接加载官方原文件。另修复了原校验只检查 vendor 正确文件、没有检查配置实际选择文件的缺口；配置指向其他文件会在启动 DDS 前拒绝。见 [checkpoint 来源证据](../reports/checkpoint_source_audit.json)。

## Policy 输入输出合同

| 项目 | 官方含义与审计结论 | 本工程处理 |
|---|---|---|
| real_obs `[1,90]` | `[q-bias(29), dq(29), gyro_body(3), previous_base_action(29)]`，URDF 顺序 | 保留第三方 build_real_obs；不能把 previous_final_action 放入最后 29 维 |
| command `[1,64]` | `[ref_q(29), ref_dq(29), relative_anchor_rotation_6d(6)]` | 同一 motion 帧与 FK |
| history `[1,1350]` | 15×90，初始全零，每步先移除最旧帧再追加当前帧，最旧到最新，flatten C-order | 禁止用 warmup 污染初始历史；启动执行前清零 |
| FK | 输入 waist joints URDF `[12,13,14]`、base_pos `[0,0,.79]`、wxyz root quaternion；reference anchor 为 body 9 | 直接执行官方 `fk_trt.onnx`，记录 position 与 quaternion |
| rotation 6D | `R_relative[:,:2].reshape(6)` 是逐行交错 `[R00,R01,R10,R11,R20,R21]` | 原 C++ 实现此处正确，保留 |
| yaw | 官方使用 `-yaw(q_ref0 * inverse(q_current0))`，随后替换 root Euler yaw；第一帧在标定前已经计算 adjusted quaternion | 修复第三方简单 yaw 相减，并保留官方第一帧行为；随机 roll/pitch/yaw 覆盖 |
| residual `[1,183]` | `[ref_q_proto(29), ref_dq_proto(29), anchor6(6), gyro(3), qrel_proto(29), dq_proto(29), previous_final_proto(29), current_base_proto(29)]` | 当前 base 必须先推理，然后写入 residual 最后 29 维 |
| initial_noise `[1,29]` | 每步独立标准正态；PyTorch 与 std::normal_distribution 的 seed 相同也不能确保同一序列 | 共享序列化 float32 noise tape；不依赖跨语言 RNG 一致性 |
| IMU 噪声 | 官方 YAML 注释称零噪声，但实际 `base_ang_vel=0.1` | tape 另外保存 U(-0.1,0.1) gyro_noise。按官方位置加入，独立于 initial_noise |
| 其他 noise/scales | 官方对 ref_q/ref_dq 和 dof_vel 计算了部分中间变量，但后续实际使用的是原始值；默认其他噪声为 0、实际 scales 为 1 | 以执行路径为准，不根据变量名添加缩放/噪声 |
| base/residual | Base 为 URDF 顺序，Residual 为 proto 顺序；`final=base+residual[PERM]`，gain=1 | 无 tanh、无 action clip。第三方 `action_clip_` 本身并未用于此执行路径 |
| scale/bias/PD | 29 个独立值；`q_des=bias+action*scale`；kp/kd 是 URDF 顺序 | 从官方常量生成独立 deploy.yaml，保留官方数值 |
| envelope | 根据 dq 正负、abs(dq)<=.01、X1/X2/Y1/Y2 得到 torque bounds，再反解 position bounds | C++ 和官方 AST 逐项对齐；不在 policy action 历史中写入 clipped target |

PERM（proto → URDF 的索引选择）为：

```text
[0,3,6,9,13,17,1,4,7,10,14,18,2,5,8,11,15,19,21,23,25,27,12,16,20,22,24,26,28]
INV_PERM = argsort(PERM)
```

reference 原文件的 quaternion 是 wxyz；官方 loader 内部转 xyzw；FK 输出又是 wxyz。本工程在边界明确转换，禁止将 SDK wxyz 直接当作 SciPy xyzw。

## 官方 envelope 的已知异常

官方 `X1_list` 实际排列为「左腿、腰、右腿、双臂」，而 X2/Y1/Y2、PD、scale 是「左腿、右腿、腰、双臂」。因此索引 **6、7、8、10、11、12** 的 X1 与对应电机类型不一致。索引 7 甚至出现 X1=30.86、X2=22.7，官方代码通过 `max(X2-X1,1e-6)` 继续计算。

这里保留该行为作为 numerical parity 的基线，并在正/负高速 fixture 中验证。没有默默修正官方物理模型，也不能将这个基线解释为经实机验证的完整电机曲线。在线低动态保护限制测得关节速度为 5 rad/s，低于这些阈值。若后续验证高动态动作，应单独修正 X1 为对应电机顺序，保存新的 actuator profile，重新测量和验收；这会改变高速 actuation，不能沿用本报告的最终 target parity。

## 第三方新增行为

| 修改 | 与官方差异 | 默认决策 |
|---|---|---|
| q LPF α=.8、waist tau LPF α=.5 | 在 envelope 后平滑，可能将 target 移出当前速度下允许的范围 | 强制所有 α=1；其他值启动拒绝 |
| friction feedforward | 第三方在 50 Hz LowCmd 加负摩擦 torque；官方在每个 4 ms 物理步从 PD torque 扣摩擦，是仿真损失模型 | 控制器 `sim_friction=false`；仿真器每物理步计算摩擦。实机不额外叠加负摩擦损失 |
| joint target clamp | 第三方在 envelope 前夹 joint position；官方无这一步 | parity 不夹 target；线上检测实测关节越界并转阻尼，不悄悄改变动作 |
| actuator mapping | q/tau 使用 joint_ids_map，但 enter() 的 gains 按原索引写入 | 所有命令字段一致映射；当前只接受经验证的 URDF/SDK identity mapping |
| warmup | 原 warmup 写 last action、history 和实际 target；执行被“暂停”时还持续推理首帧 | warmup 只在发命令之前执行，随后清空历史；不保留暂停推理模式 |
| reference switch/reset | 手柄线程和策略线程同时修改 trajectory/frame/history | 线上只执行配置中的单条有限轨迹；退出不在 FSM 线程 join 推理线程 |
| trajectory end | 原非循环模式停在末帧，但继续产生动作；循环默认 true | 默认 false，最后一帧执行后转 Passive/阻尼，进程结束，不自动重启 |

## 同步与保护

原 DDS convenience publisher 的 `unlockAndPublish()` 需要先 `trylock()`，第三方 FSM 并未遵守。这里的控制器改为一个线程拥有 LowCmd、同步复制发布；LowState callback 写 staging，FSM 取得完整快照，策略线程通过锁读取。修补 SDK 通用订阅 timestamp 的读写竞态供仿真器使用。

原仿真 bridge 与 physics thread 并发访问 mjData。本工程调用原 G1Bridge 的 run()，但由 physics thread 调度；DDS callback 不直接修改 mjData。补充命令 CRC、finite、mode 和 60 ms timeout 检查；接收失效时使用阻尼。

控制器验证 state CRC、29-DoF mode（实机 5，项目仿真标记 0）、finite、quaternion norm 和递增 tick；重复/倒退 tick 不刷新 freshness。online 持续检查 tilt、关节范围、5 rad/s 速度、20 ms inference deadline、40 ms target freshness、60 ms DDS timeout。故障 latch，不能按键重新激活，需结束进程后人工检查。

完整官方 motion 演示另外使用显式的 `sim_full_motion: true`：仅在 `simulation / lo / domain 42 / hardware_enabled: false` 下跳过上述 tilt、实测关节范围和 5 rad/s 三项低动态保护，以允许 reference 本身的倒立与快速动作。不会改动 ONNX、observation 或 envelope，其余异常/超时保护保留。默认配置和硬件入口继续使用全部低动态保护；C++ 在初始化硬件 DDS 前拒绝 `sim_full_motion`。该仿真演示不是高动态实机准入测试，报告单独标明范围。

模型超时由独立发布周期发现；ORT 使用 cooperative termination。主线程持续发布阻尼，等待最长 2 秒后强制终止仍卡住的进程。不能保证主机/内核/网络完全失效时还会发出任何命令，因此实机必须有独立急停和机械防跌落保护。阻尼状态不保证自由站立。

## 可复用证据与限制

`scripts/adapt_state.py` 从固定第三方源再生保留的 observation、history、FK 和推理函数；`src/State_OmniXtreme_runtime.inc` 增加共同 step/replay 与线程保护。`include/FSM` 延续原状态注册机制、Passive/FixStand 和状态切换。`sim/unitree_sdk2_bridge.h` 从上游桥接器生成，补丁生成器为 `scripts/prepare_sim.py`。原始仓库保持不变。

本工程只构建所需部署组件，没有安装 IsaacLab、训练依赖或其他 locomotion policies。保留各上游许可证，见 `THIRD_PARTY_NOTICES.md`。
