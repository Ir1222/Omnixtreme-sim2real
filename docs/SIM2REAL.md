# 操作者手动启动实机

从命令、网卡检查、配置编辑到每一步手柄操作的完整使用流程，现在集中在 [README 第 5 节](../README.md#sim2real-steps)。本页保留实现与故障退出细节；首次操作按 README 的顺序执行。

当前交付没有连接或控制任何真实机器人。本流程提供可执行的实机入口，但**仍需在目标机器人上逐步验收**。不要把 x86 MuJoCo 通过解释为实机通过。默认只允许低动态动作；本机和 Jetson 都必须先完成自己环境下的数值与仿真测试。

`launch_real.sh` 固定读取 `configs/sim2real.yaml`，仅支持不带参数的离线检查和 `--arm` 人工启动，不转发仿真用的 `--motion`、`--viewer`、`--config`。当前实机 motion 是 5 秒 `official_quiet.npz`；149 秒完整官方 motion 的 `sim_full_motion` profile 仅限仿真，C++ 硬件入口会拒绝它。GUI 的结束暂停不会发生在实机上。

实机配置与仿真配置的 `checkpoint_dir` 都是 `vendor/OmniXtreme/policy`，使用相同的官方 Base/Residual/FK ONNX。启动前校验实际被配置选中的模型路径与 SHA256；详细来源见 [官方 checkpoint pipeline](OFFICIAL_CHECKPOINT_PIPELINE.md)。官方仓库未发布原生 C++ 实机部署程序，本工程提供 DDS/安全状态适配层。

## 1. 先在控制计算机离线验收

```bash
cd /path/to/omnixtreme_deploy
bash scripts/validate.sh
bash scripts/launch_real.sh
```

第二条只做 preflight，不初始化 DDS。它检查官方模型/source SHA、CUDA parity、两套物理模型 DDS 测试、timeout 注入，以及 CPU 架构、GPU 型号/驱动、Python/Torch/NumPy/ORT/MuJoCo 版本、controller 二进制、motion、噪声、PD/scale/envelope、阻尼状态、DDS timeout 和 runtime 参数是否与验收报告一致。修改后需要重新验收。不同 Jetson 不得直接使用 x86 报告。

## 2. 现场准备

1. 确认机器人是支持低层开发的 **G1 29-DoF**，与本程序要求的 `LowState.mode_machine=5` 兼容。它不同于逐电机的 `motor_cmd.mode`。23-DoF、H1 或不同机械结构不可使用。
2. 首次实机测试必须使用可靠悬挂/防跌落装置，脚下有支撑，场地清空；操作者和急停操作者分工明确。轨迹结束和故障都会转入阻尼，阻尼不会保持自由站立。
3. 先验证独立急停、供电、关节温度/故障状态、网络连接和撤离路径。确认当前关节位置适合缓慢进入 reference 首帧。
4. **由操作者**按该机器人版本的 Unitree 官方操作流程进入允许低层控制的模式并停止原厂运动服务。此程序不会调用服务关闭接口，也不会自动抢占控制权。检测到已有 LowCmd publisher 会拒绝启动。
5. 使用 `ip link` 确认专用有线网卡名称，禁止填空字符串或依赖自动选网卡。机器人网段/IP 的配置按该台设备的官方说明执行，不在脚本内猜测地址。

## 3. 明确修改实机配置

编辑 `configs/sim2real.yaml`，只先修改：

```yaml
deployment:
  mode: hardware
  interface: enp3s0       # 替换为操作者核实过的实际网卡
  domain: 0
  hardware_enabled: true
```

保持 `loop_trajectory: false`、LPF 系数全部 1、residual_scale=1、sim_friction=false、默认低动态 motion。不要为通过准入而修改报告或把 CUDA 选项改成 CPU。

## 4. 现场人工启动

```bash
bash scripts/launch_real.sh --arm
```

必须在交互终端执行。preflight 通过后，C++ 程序再次检查配置，并要求输入准确字符串 `ARM G1 29`。**输入之前不会初始化实机 DDS。** 输入后订阅状态，5 秒没有有效状态即退出；CRC 错误、模式不匹配、非法 quaternion/关节状态会拒绝控制。首批命令是 Passive 阻尼。

手柄操作顺序：

1. `L2 + ↑`：进入 FixStand，3 秒从当前关节角平滑到 reference 首帧。这里 L2 对应代码中的 LT。
2. 保持机械保护，至少等待 3 秒，并确认机器人姿态正常。软件要求各关节距离目标 <0.25 rad、速度 <1 rad/s。
3. `R1 + X`：进入 OmniXtreme。代码中的 R1 对应 RB。默认只执行 250 个控制周期，约 5 秒。
4. `L2 + B`：锁存软件停止，进入阻尼并通常记录为 `FAULT`。`Ctrl+C` 也请求退出并发送阻尼，通常记录为 `OPERATOR_STOP`。独立硬件急停始终由操作者掌控。

不提供 B 键循环/暂停/重置或自动切换 motion。结束后控制器发送一段阻尼并退出；再次执行需重新人工启动。若报告 FAULT，不允许在当前进程中重新激活。

`READY` 后的进程上限为 300 秒，包括等待按键和 FixStand；到时也会退出。正常退出一般继续发送约 0.5 秒阻尼，随后不再持续发命令。不要将阻尼退出理解为保持站立。

## 5. 每轮检查

保留 `reports/raw/manual_hardware.npz` 和 `.publish.csv`，运行后立即将其复制到独立、带时间/设备编号的目录，避免下一轮覆盖。检查：

- 实际姿态、关节速度、是否达到 joint/tilt guard；有任何异常先排查。
- FK/Base/Residual/完整计算周期延迟、50 Hz 起始周期、DDS 状态丢失情况。
- reference 首帧与实际启动姿态，yaw 标定是否符合预期；第一帧沿用官方计算顺序。
- 最终 target 与同一状态的 Python oracle 是否仍保持数值对齐。

硬件命令的 friction feedforward 默认关闭：官方的负摩擦项是仿真损失模型，真实电机已经有摩擦。实际电机惯量、延迟、限流和固件 PD 仍需现场测量。20 ms 采样时刻的 envelope 不等于对整个采样间隔内瞬时 torque 的硬件保证。

## 6. 已实现的退出路径

| 触发 | 行为 |
|---|---|
| 状态无更新 >60 ms，重复 tick 不算更新 | 锁存故障、阻尼，退出 |
| 单次推理 >20 ms，或 target 已过期 >40 ms | 发布线程独立触发阻尼，丢弃晚到结果 |
| NaN/Inf、坏 CRC、无效 quaternion、实机 mode 非 5 | 拒绝使用数据，阻尼/退出 |
| 实测关节超上下限 0.15 rad、速度 >5 rad/s、倾斜 >约57° | 阻尼/退出；这些是低动态工程阈值，不是硬件额定极限 |
| 正常轨迹结束 | Passive/阻尼，单次退出 |
| 推理驱动无法取消 | 持续尝试阻尼，2 秒宽限后终止进程 |

主机死机、进程被 SIGKILL、网线断开、DDS 层或内核永久阻塞时，软件不能保证阻尼消息送达。机械保护、机器人侧 watchdog 和独立急停必须独立有效。本次未测试真实固件在通信完全丢失时的行为。
