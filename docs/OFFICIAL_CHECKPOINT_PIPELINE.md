# 直接使用 OmniXtreme 官方 checkpoint 的完整入口

当前 Sim2Sim 和 Sim2Real 使用的都是 [Perkins729/OmniXtreme](https://github.com/Perkins729/OmniXtreme) 发布的同一套模型。没有训练替代策略，没有重新导出模型，没有切换成 Unitree 的站立或行走 policy。

## 1. 三份官方文件是什么

固定提交：`6f2716d1b1d1132d513d86beb2193f5b18f11fcd`。2026-12-01 重新查询时，它与官方远端 HEAD 一致。

| 官方仓库文件 | 用途 | 本地直接加载路径 |
|---|---|---|
| `policy/base_policy_trt.onnx` | Base policy，输入状态、reference、15 帧历史及 initial noise | `vendor/OmniXtreme/policy/base_policy_trt.onnx` |
| `policy/residual_policy.onnx` | Residual policy，修正 base action | `vendor/OmniXtreme/policy/residual_policy.onnx` |
| `policy/fk_trt.onnx` | FK，提供 observation 中 anchor 对齐所需的位姿 | `vendor/OmniXtreme/policy/fk_trt.onnx` |

这些 ONNX 就是该仓库公开、供 `deploy_mujoco.py` 加载的推理权重；不需要再找一个额外的 `.pt`，也不需要重新训练或转换 checkpoint。文件名带 `_trt` 不代表本工程启用了 TensorRT：当前使用 ONNX Runtime CUDA FP32。

旧版本的 `artifacts/policy/exported/*.onnx` 是指向这些原文件的软链接，核对结果为字节完全相同。现在标准配置已直接指向 `vendor/OmniXtreme/policy`；旧链接仅为历史兼容保留，标准入口不再依赖它们。

## 2. 三个容易混淆的概念

| 项目 | 决定什么 | 本工程默认值 |
|---|---|---|
| checkpoint | 机器人如何根据输入生成动作 | 上述官方 Base + Residual，配合官方 FK |
| reference motion | 希望机器人跟踪哪一段动作 | 官方下载 motion 的低动态片段 `[6738,6989)`，约 5 秒 |
| MuJoCo scene | 仿真的机器人几何、惯量、接触等物理模型 | `official` 或 `unitree` |

**`--scene official` 和 `--scene unitree` 都使用同一套官方 checkpoint。** 旧参数 `--model` 保留为 `--scene` 的兼容别名，它从未用来选择 policy 权重。

默认画面近似站立，是 reference 选了官方 motion 中的静止片段，并不是换成了“站立 checkpoint”。这样保留了最初要求的低动态、单次执行默认值。改变 reference 不等于改变 checkpoint；高动态 motion 也不能直接沿用低动态实机验收。

## 3. 当前电脑：Sim2Sim

在工程目录执行。图形命令要在 Ubuntu 桌面或远程桌面的终端运行。

```bash
cd /home/han/pyx/omnixtreme_deploy

# 可选：单独打印并校验真正被配置选中的官方权重
.venv/bin/python scripts/verify_assets.py --config configs/x86_gpu.yaml

# 官方 checkpoint + 官方 MuJoCo 物理模型 + C++ DDS controller
bash scripts/launch_sim2sim.sh --scene official --viewer

# 同一 checkpoint + 作者下载链接中的完整 motion，约 149 秒，单次执行
bash scripts/launch_sim2sim.sh --scene official --motion official --viewer

# 官方 checkpoint + Unitree 原生 MuJoCo 物理模型 + 同一个 C++ controller
bash scripts/launch_sim2sim.sh --scene unitree --viewer
```

每次启动都会先显示官方仓库 URL、固定 commit、三份模型的绝对路径及完整 SHA256，然后显示 reference motion。两个命令分开执行。没有桌面时去掉 `--viewer`。

C++ 日志中的三个 `loading ... model` 路径应直接落在 `vendor/OmniXtreme/policy/`。正常结束为 `STOP status=COMPLETE`，JSON 的 `passed` 为 true。报告包含 `checkpoint_provenance`，可直接追踪这次测试到底加载了什么。

完整 motion 并没有漏下载：原文件位于 `artifacts/official_motion_download`，7468 帧、50 Hz；默认只选其中 `[6738,6989)` 的静止片段。`--motion official` 会从第 0 帧开始，自动准备独立仿真配置。它包含倒立和高速度动作，仅允许 loopback 仿真，不授予高动态实机资格。完整 motion 报告的通过范围为执行完成、在线 target parity 和 20 ms 计算预算，`dynamic_tracking_certified` 仍为 false。详见[本次完整运行与原先摔倒的诊断](../reports/MOTION_DIAGNOSIS.md)。

GUI 在位置控制结束时明确暂停物理并标记 `not balancing`；这防止把控制释放后的下落误读为跟踪失败。用 `--show-damping` 可继续观察真实阻尼阶段。实机结束仍必须依靠操作者的机械保护，仿真暂停不会被搬到实机上。

## 4. 当前电脑：Sim2Real

实机与 Sim2Sim 使用相同的三份官方文件和同一个 C++ policy 实现。只有 I/O 从 MuJoCo DDS 切换为真实 G1 DDS。

首先离线验收：

```bash
cd /home/han/pyx/omnixtreme_deploy
bash scripts/validate.sh
bash scripts/launch_real.sh
```

不带 `--arm` 只校验 checkpoint 和本机测试资格，不初始化机器人 DDS。

由操作者完成 G1 29-DoF 的防跌落支撑、急停、网络和低层控制模式准备后，在 `configs/sim2real.yaml` 中设置实际有线网卡及 `hardware_enabled: true`，其他参数先保留。然后：

```bash
bash scripts/launch_real.sh --arm
```

交互输入 `ARM G1 29` 后才初始化实机 DDS。连接后先进入阻尼；手柄 `L2 + ↑` 进入准备姿态，至少等 3 秒且姿态正常，再按 `R1 + X` 执行一次默认约 5 秒 motion。`L2 + B` 或 `Ctrl+C` 请求阻尼退出。阻尼不保证自由站立。

**没有在本次工作中连接或实测真实 G1，实机默认仍禁用。** 完整现场步骤见 [SIM2REAL.md](SIM2REAL.md)。不要将仿真结果视为真实电机、固件与通信 watchdog 的验收。

## 5. 实际负责加载 checkpoint 的代码

两份主要配置都显式使用同一组字段：

```yaml
FSM:
  OmniXtreme:
    policy_dir: artifacts/policy          # motion 和 PD 等资源
    checkpoint_dir: vendor/OmniXtreme/policy
    base_model: base_policy_trt.onnx
    residual_model: residual_policy.onnx
    fk_model: fk_trt.onnx
    motion_files:
      - exported/official_quiet.npz
```

- [Sim2Sim 配置](../configs/x86_gpu.yaml)、[Sim2Real 配置](../configs/sim2real.yaml)、[Jetson 配置](../configs/jetson_orin_nx.yaml)。
- [State_OmniXtreme.cpp](../src/State_OmniXtreme.cpp)：`load_policy_and_env()` 将 `checkpoint_dir` 与文件名组成规范化路径，直接创建三个 `Ort::Session`；原有 observation/FK/base/residual 执行路径保留。
- [State_OmniXtreme_runtime.inc](../src/State_OmniXtreme_runtime.inc)：统一的 policy step、最终 target、在线控制周期和安全状态。
- [verify_assets.py](../scripts/verify_assets.py)：不仅校验 vendor 中存在正确文件，还校验配置实际选中的每个文件。如果指向其他 checkpoint，启动脚本在创建 DDS 子进程前拒绝。
- [run_sim2sim.py](../scripts/run_sim2sim.py)、[launch_real.sh](../scripts/launch_real.sh)：两条运行入口。实机入口仍要求操作者交互确认。

## 6. 官方发布范围与本工程适配范围

重新检查的[官方 README](https://github.com/Perkins729/OmniXtreme/blob/6f2716d1b1d1132d513d86beb2193f5b18f11fcd/README.md)明确发布 checkpoint 和 MuJoCo Sim2Sim，并将 C++ 实机部署代码列入计划发布项。因此，本工程提供的是：

```text
官方 checkpoint + 官方 reference motion
               ↓
保留官方 observation/action 含义的 State_OmniXtreme 适配
               ↓
        Unitree LowState / LowCmd DDS
               ↓
   MuJoCo（Sim2Sim）或操作者手动启用的 G1（Sim2Real）
```

不能把本项目的实机适配层称为作者已公开的原生实机代码。第三方仓库在这里提供部署框架，而没有替代官方 policy 权重。

## 7. 如何独立核实

```bash
.venv/bin/python scripts/verify_assets.py --config configs/x86_gpu.yaml \
  --report reports/checkpoint_provenance.json
sha256sum vendor/OmniXtreme/policy/*.onnx
```

完整 SHA256 位于 [models.lock.json](../models.lock.json)。[来源审计](../reports/checkpoint_source_audit.json)另外逐个比较了官方 Git commit 中的 blob、工作区原始模型和配置选中的文件，并核实远端 HEAD。后续 [TEST_REPORT](../reports/TEST_REPORT.md)提供共同输入 parity、DDS 实测和延迟；没有仅凭文件名判断“用了官方模型”。

新机器从 [README 安装流程](../README.md)开始；Jetson 还需完成[目标板原生构建与重新验收](JETSON.md)。
