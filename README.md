# OmniXtreme / Unitree G1 29-DoF 部署工程

本工程复用 `lekangwan/unitree_cpp_deploy` 的 **State_OmniXtreme.cpp、FSM 和 observation builders**，并使用官方 RL Lab 的 G1 articulation、Unitree SDK2 和 `unitree_mujoco` 的 G1Bridge。没有训练模型，没有修改官方 ONNX checkpoint，没有改变 policy observation 的含义。

仓库地址：[Ir1222/Omnixtreme-sim2real](https://github.com/Ir1222/Omnixtreme-sim2real)。第三方来源与许可见 [THIRD_PARTY_NOTICES](THIRD_PARTY_NOTICES.md) 和 [licenses/](licenses/)。

本机目录：`/home/han/pyx/omnixtreme_deploy`。本机 x86-64 / RTX 4090 D 已完成 Python/C++ 数值对齐及 DDS Sim2Sim；准确结果见 [测试报告](reports/TEST_REPORT.md)。**Jetson Orin NX 和真实 G1 尚未实测；实机入口默认禁用。** 提供的是可编译、可验证、有人工准入检查的实机部署路径，不是实机安全认证。

**首次从 GitHub 获取：**

```bash
git clone https://github.com/Ir1222/Omnixtreme-sim2real.git
cd Omnixtreme-sim2real
```

随后按第 3 节安装系统依赖，再执行 `bash scripts/bootstrap_x86.sh` 和 `bash scripts/validate.sh`；Jetson 按 [单独的构建说明](docs/JETSON.md)。仓库不包含 `.venv`、`build`、上游仓库、checkpoint 或 motion 二进制；bootstrap 按 lock 文件下载原始资源、核对 SHA256 并构建，不会连接机器人。以下绝对路径是已验证机器的位置；新 clone 请改用自己的工程目录，所有脚本均从仓库根目录解析资源。

Git 中的报告是已记录实验的历史证据，不能替代新机器自己的验收。原始 NPZ/CSV、实机记录和本地打包文件不随 Git 上传，范围见 [报告说明](reports/README.md)。后续提交、更新和回退见 [Git 使用说明](docs/GIT_WORKFLOW.md)。

**模型来源是 OmniXtreme 官方公开 checkpoint。** Sim2Sim 和 Sim2Real 的配置均直接读取 `vendor/OmniXtreme/policy/` 下的 `base_policy_trt.onnx`、`residual_policy.onnx`、`fk_trt.onnx`。每次启动会打印真实路径和 SHA256，并拒绝指向其他模型的配置。完整解释与两条部署路径见 [官方 checkpoint pipeline](docs/OFFICIAL_CHECKPOINT_PIPELINE.md)。

`--scene official/unitree` 只切换 MuJoCo 物理场景，两个选择使用完全相同的官方权重；原来的 `--model` 是它的兼容别名。默认站立表现由低动态 reference motion 决定，不是另外一份站立 policy。

**要直接看作者公开 motion 的完整动态动作，在图形桌面的终端运行：**

```bash
cd /home/han/pyx/omnixtreme_deploy
bash scripts/launch_sim2sim.sh --scene official --motion official --viewer
```

这会使用已下载并校验的官方 `motion.npz`，从第 0 帧开始，单次运行约 149 秒，不循环。`--motion official` 选择完整 reference；省略它仍是默认 5 秒静止片段。完整动作只开放给本机仿真，不允许用于实机入口。详见 [站立与结束后摔倒的诊断](reports/MOTION_DIAGNOSIS.md)。

直接跳转：[Sim2Sim 常用命令](#sim2sim-commands) · [Sim2Real 逐步操作](#sim2real-steps) · [实机手柄顺序](#hardware-gamepad) · [实机排错](#hardware-troubleshooting)。

<a id="sim2sim-commands"></a>

## 1. Sim2Sim：在当前已经配置好的机器上使用

### 1.1 完整官方动作，以及前 10 秒快速查看

这条命令运行已验证的 **官方 checkpoint + 官方完整 motion + C++ controller + DDS + MuJoCo 窗口**。在本机 Ubuntu 桌面或远程桌面的终端执行：

```bash
cd /home/han/pyx/omnixtreme_deploy
bash scripts/launch_sim2sim.sh --scene official --motion official --viewer
```

模型加载时暂时静止，随后从 reference 第 0 帧开始，执行 7467 个控制周期，约 149 秒，然后退出，不循环。只有末尾的在线 Python 对齐检查完成后，终端才会打印完整 JSON 报告。报告默认保存为 `reports/sim2sim_official_motion_viewer_official.json`。

只看前 10 秒时，单独执行这一条：

```bash
bash scripts/launch_sim2sim.sh --scene official --motion official --steps 500 --viewer
```

`--steps 500` 表示 500 个 20 ms 的控制周期；可能截断在动作中途。完整运行和短运行默认使用同一个报告名，需要同时保留时分别加 `--name my_full_run`、`--name my_10s_run`。

没有图形桌面、只想跑完整动作并得到报告时：

```bash
bash scripts/launch_sim2sim.sh --scene official --motion official
```

这三条命令每次只运行一条；不能同时启动两套使用相同 DDS domain 42 的仿真。

| 参数 | 实际作用 |
|---|---|
| `--scene official` | 使用官方 MuJoCo 物理场景；不选择 checkpoint |
| `--scene unitree` | 使用 Unitree 原生物理场景；仍加载相同 checkpoint |
| `--motion official` | 从原始官方 motion 开始执行完整动态动作 |
| 不加 `--motion` | 使用已验收的默认 5 秒低动态静止片段 |
| `--viewer` | 打开实际 DDS 闭环的图形窗口 |
| `--steps 500` | 配合 `--motion official`，只执行前 10 秒 |
| `--show-damping` | GUI 结束后继续模拟阻尼释放，而非暂停物理 |

`--model official` 是 `--scene official` 的旧别名，**它不等于选择完整 motion**。完整动态动作目前已在 `official` 场景完成实测；`unitree` 场景已有的部署资格对应下面的低动态片段，不能把两者的报告混用。

### 1.2 默认低动态检查与 Unitree 场景

所有命令从工程根目录执行，不需要 root：

```bash
cd /home/han/pyx/omnixtreme_deploy

# 检查原始模型和 oracle 源码，没有网络连接
.venv/bin/python scripts/verify_assets.py
.venv/bin/python scripts/verify_assets.py --config configs/x86_gpu.yaml

# 一键仿真：默认官方 5 秒静止片段，lo / DDS domain 42，结束后阻尼退出
bash scripts/launch_sim2sim.sh --scene official

# 使用 Unitree 仓库原生 G1 29-DoF 物理模型
bash scripts/launch_sim2sim.sh --scene unitree
```

两条启动命令均启动两个独立 C++ 进程，通过真实 DDS `rt/lowstate` / `rt/lowcmd` 交换信息；不是 Python 调 C++ 的替代演示。仿真器初始冻结，收到有效控制命令后推进物理。两种场景都不连接真实网卡。

上面两条命令默认是 **headless（无窗口）**，适合远程服务器。要看到同一套 C++ controller + DDS 仿真的图形界面，加上 `--viewer`：

```bash
bash scripts/launch_sim2sim.sh --scene official --viewer
# 或使用 Unitree 原生模型
bash scripts/launch_sim2sim.sh --scene unitree --viewer
```

脚本自动启动 MuJoCo 窗口和 C++ 控制器，无需第二个终端。窗口显示实际 DDS 闭环的状态；默认是约 5 秒的低动态站立片段。位置控制结束时，GUI 自动暂停物理并显示 `Control stopped - PHYSICS PAUSED (not balancing)`，随后关闭窗口、输出报告。这是仿真暂停，不能理解为机器人失去位置控制后仍能站立。加 `--show-damping` 可观察释放位置控制后的下落；headless 保留真实的阻尼退出过程。左键拖动旋转、右键拖动平移、滚轮缩放，`R` 恢复镜头，`F` 切换跟随镜头，`Esc` 或关闭窗口会停止仿真。

**必须在有图形桌面的终端运行**，例如本机 Ubuntu 桌面或远程桌面。普通 SSH 终端没有桌面窗口；先进入服务器的远程桌面，再打开终端执行同一命令。`echo "$DISPLAY"` 可以检查 X11 显示变量，但不要随意填写 `DISPLAY=:0`；有变量也不代表能访问那一会话。详见 [图形界面与排错](docs/VIEWER.md)。

如果只是单独查看官方 Python baseline，也保留以下入口：

```bash
source scripts/env.sh
.venv/bin/python scripts/official_headless.py --model official --viewer
# 使用完整官方 motion 的 Python 基线（不经过 DDS）
.venv/bin/python scripts/official_headless.py --motion official --viewer
```

这个 Python baseline 入口不使用 DDS。需要桌面显示环境；它保留官方 observation、ONNX、envelope、摩擦 PD 和 4 ms 物理步进，省略官方 viewer 主循环的无关交互。验证 C++ DDS 部署时使用上面的 `launch_sim2sim.sh --viewer`。

## 2. 完整验证

```bash
bash scripts/validate.sh
```

顺序执行：模型 hash → CPU/CUDA parity → 1000 帧变化 reference parity → 两套模型 DDS → 两种官方 Python baseline → 1000 周期长时静止保持 → 离线安全测试及 DDS packet 检查 → DDS 超时/推理卡顿注入 → 生成报告。执行期间不要启动另一套 domain 42 仿真。日志和原始数组位于 `reports/`、`reports/raw/`。

单独执行数值对齐：

```bash
source scripts/env.sh
.venv/bin/python scripts/parity.py --provider cuda
# 使用已录制的 DDS 状态作为共同输入重新对齐
.venv/bin/python scripts/parity.py --provider cuda \
  --fixture reports/raw/sim2sim_unitree.npz \
  --output reports/parity_dds_replay.json
```

比较 real observation、command、15×90 history、FK position/quaternion、base action、residual observation/action、合成 action、缩放 target、envelope 后最终 target。Python 端调用未修改的官方方法，双方读取同一 motion 和噪声数组。详见 [测试说明](docs/TESTING.md)。

## 3. 在另一台 x86-64 GPU 机器安装

推荐 Ubuntu 24.04、Python 3.12、支持 CUDA 12 的 NVIDIA 驱动。这里使用 ORT 1.22.0、PyTorch 2.7.1/cu126、MuJoCo 3.8.1；没有照搬官方较旧且相互约束的 Python 3.8 依赖清单。**物理与运行时版本更换必须重跑验收，不能沿用报告。**

系统依赖由操作者安装：

```bash
sudo apt-get update
sudo apt-get install -y git build-essential cmake python3-venv python3-dev \
  libeigen3-dev libyaml-cpp-dev libboost-program-options-dev libspdlog-dev zlib1g-dev \
  libgl1 libglfw3 libglfw3-dev libgl1-mesa-dev
```

从上面的仓库地址 clone 本工程，进入仓库目录，然后：

```bash
bash scripts/bootstrap_x86.sh
bash scripts/validate.sh
```

bootstrap 固定下载 `repos.lock.json` 中的五个仓库版本，建立 `.venv`，安装依赖，下载官方 motion，生成独立资源，构建控制器和仿真器。不会启动控制器或连接机器人。已经存在但版本不符的 vendor 仓库会报错，不会 reset 用户修改。首次模型/依赖下载需要网络；之后仿真和测试可离线运行。

官方 motion 通过 `motion.lock.json` 固定 SHA256，下载先写临时文件，校验后才启用。资源准备不会改写仓库 lock 文件。

本次配置为了复用本机已安装的 PyTorch，使用了 `--system-site-packages` venv；实际依赖快照在 `reports/environment.freeze.txt`。全新安装脚本创建普通隔离 venv。不要把当前 `.venv` 或 `build/` 直接搬到另一台机器。

## 4. 默认 motion 与更换轨迹

默认 `official_quiet.npz` 来自官方链接的完整 motion，截取帧 `[6738, 6989)`，原始采样率 50 Hz，**不重采样，不循环**。截取记录、源/目标 SHA256 在 `artifacts/policy/exported/official_quiet.json`。长时 benchmark 使用另行生成的 `quiet_hold_benchmark.npz`，重复该片段首帧姿态并将 reference 速度置零，明确标注为合成工程轨迹；对应 `configs/benchmark_hold.yaml`。

作者 README 的 “2. Set motion path” 所链接的 [motion.npz](https://drive.google.com/file/d/1-LXEmUfW80BXYQ0tAZx341PzY8u14Z9Q/view) 已保存为 `artifacts/official_motion_download`。它有 7468 帧，并非站立数据。`--motion official` 自动生成独立的 `configs/sim_official_motion_full.yaml` 和 float32 motion/noise 文件，不改写默认或实机配置，不修改 checkpoint。只看前 10 秒可加 `--steps 500`；截断可能结束在动作中途，不能作为实机停止姿态。

完整 motion 含倒立和较快关节运动，因此仿真专用配置不使用低动态的倾角、5 rad/s 速度和实测关节位置三项停止阈值；仍保留有限值、CRC、通信/推理超时及官方 torque-speed envelope。C++ 强制要求 `simulation + lo + domain 42 + hardware_enabled: false`，实机入口拒绝这个配置。该演示的运行完成、数值对齐与时延通过不等同于高动态实机资格。

早期合成 PD-bias 站姿 `standing_smoke.npz` / `configs/smoke_*.yaml` 在 Unitree 原生场景触发了初始关节速度保护，**不作为可用部署轨迹**，只保留用于复现失败。原始记录见测试报告。不要将任意固定关节角自动视为稳定初态。

导入另一条兼容轨迹：

```bash
source scripts/env.sh
.venv/bin/python scripts/import_motion.py /absolute/path/motion.npz \
  --name my_quiet --quiet --frames 251
```

输入必须为 BeyondMimic 顺序的 29 joints、30 bodies、wxyz quaternion、50 Hz，且包含 joint_pos、joint_vel、body_pos_w、body_quat_w、fps。脚本验证维度、有限值和 quaternion norm，转成 C-contiguous float32；不会猜测关节顺序或自动重采样。随后在所用 YAML 的 `motion_files` 中明确选择这个文件，同时设置 FixStand 最后一个姿态为该轨迹首帧的 URDF 关节角，确保 `noise.npz` 长度足够，重新执行全部验收。任何 runtime/motion/config 变化使实机准入报告失效。

`--set-default` 可将导入轨迹同步设为四份标准配置的默认值，并更新 FixStand 目标。该选项会修改这些独立配置，不修改官方仓库。默认低动态入口和实机入口强制关节速度不超过 5 rad/s，只面向低动态首阶段部署；高动态实机动作需另行制定和验证保护阈值。

<a id="sim2real-steps"></a>

## 5. Sim2Real：从离线检查到人工启动

**当前实机入口使用同一套官方 checkpoint，但首轮 reference 是 `official_quiet.npz`，约 5 秒低动态片段。149 秒完整动作仍是仿真专用，当前没有允许它直接上实机的命令。** `launch_real.sh` 不转发 `--motion`、`--viewer` 或 `--config` 参数；附加这些参数不会选择其他动作或配置，它固定读取 `configs/sim2real.yaml`。不要把 `sim_official_motion_full.yaml` 改成硬件配置：C++ 会拒绝这个 profile。

以下是在已有代码上逐步开展实机验收的流程；真实 G1 和 Jetson 尚未实测。实机结束后没有“暂停物理”，正常完成、故障和软件停止都会撤掉位置控制、进入阻尼，**不会继续自主站立**。机械支撑要从接管前一直保持到程序退出后。

### 步骤 1：选定真正运行控制器的计算机

所有安装、验收和启动命令，都在**最终通过有线网卡直接与 G1 通信的那台计算机**上执行。

| 控制器位置 | 先做什么 |
|---|---|
| 当前 x86-64 / NVIDIA GPU 电脑 | 使用当前工程与 `.venv`；环境未改动时先运行步骤 2 的离线检查 |
| 另一台 x86-64 GPU 电脑 | 先按第 3 节安装、编译，在该机执行 `validate.sh` |
| G1 上或旁边的 Jetson Orin NX | 先完成 [Jetson 原生构建和验收](docs/JETSON.md)，再回到步骤 2；不能复制 x86 的 `build/`、`.venv/` 或测试资格 |

远程操作时，可以通过 SSH 登录这台控制计算机，再在其交互终端运行；控制程序本身必须运行在该机上。不要使用没有终端的 `ssh host command`、后台作业或计划任务启动实机。实机无需 MuJoCo 窗口，也无需 `DISPLAY`。

### 步骤 2：离线检查，暂不启用硬件

从工程根目录执行：

```bash
cd /home/han/pyx/omnixtreme_deploy
bash scripts/launch_real.sh
```

如果工程放在其他路径，修改 `cd` 的路径。**不带 `--arm` 不初始化 DDS、不连接机器人，也不发送控制命令。** 成功时先打印三份官方 checkpoint 路径和 SHA256，最后包含：

```text
No DDS initialized.
Model, target-machine parity, both DDS scenes, finite execution and watchdog qualifications match.
```

第一行实际还会附带文档提示；最后一句后面会注明这不是实机验证。初次安装、缺少报告，或改过二进制、模型、motion、噪声、PD 参数、运行环境时，先执行：

```bash
bash scripts/validate.sh
bash scripts/launch_real.sh
```

`validate.sh` 仅运行本机 loopback 仿真与离线测试。不要同时运行其他 Sim2Sim。检查失败时按提示修复并重新验收；不能用复制旧报告或放宽 timeout 的方式绕过。

### 步骤 3：确认网卡与设备网络

在控制计算机查看网卡：

```bash
ip -br link
ip -br -4 addr
```

找出**接到 G1 的专用有线网卡**，例如 `enp3s0` 或 `eth0`；这里是示例，必须使用本机实际名字。不要选 `lo`、Wi-Fi、Docker 网桥或用于另一台设备的网卡。进一步核对时：

```bash
OMNI_ROBOT_IFACE=enp3s0   # 改为你核实的网卡名
ip link show "$OMNI_ROBOT_IFACE"
ip -4 addr show dev "$OMNI_ROBOT_IFACE"
ip route show dev "$OMNI_ROBOT_IFACE"
```

确认线缆、链路及本机 IPv4/掩码符合**该台机器人交付记录**。如果尚未配置网络，在系统网络设置中选择这张有线网卡，按交付记录设置控制计算机的地址和掩码，再重复上面的查看命令；不要占用机器人已经使用的地址。板载 Jetson 应核对其连接机器人内部网络的接口，而非照抄外部电脑的接口名。

本工程使用 DDS，YAML 填的是**网卡名**，不是机器人 IP。仓库无法得知你的设备实际 IP/固件版本，因此没有预填一个可能错误的地址，也不会自动修改网络。设备网络设置、遥控器配对和 Debug Mode 的官方教程可从 [Unitree G1 官方入口](https://www.unitree.com/app/g1/)查看。

### 步骤 4：现场支撑、遥控器与低层控制模式

在执行实机启动前，由现场操作者逐项完成：

1. 确认是支持低层开发的 G1 **29-DoF**，并核对本程序要求的 `mode_machine=5` 与设备兼容；不要用 23-DoF 机型测试。
2. 安装可靠悬挂/防跌落保护，清空动作范围，安排另一名急停操作者；先验证独立急停、供电、温度/告警和遥控器连接。不能把本程序的 `L2+B` 当成网络中断时仍可靠的硬件急停。
3. 按设备对应版本的 Unitree 操作流程进入 Develop/Debug 模式，使原厂运动控制停止发送冲突指令。官方 EDU 手册给出的顺序是：**已悬挂且处于阻尼状态时按 `L2+R2`**；按手册用 `L2+A` 检查诊断姿态，再用 `L2+B` 返回阻尼。这些是**本控制程序启动之前**的厂商操作，适用性以该台设备手册为准。[官方手册“Debugging instructions”，印刷页 21](https://marketing.unitree.com/article/en/G1/User_Manual.html)
4. 完成上述操作后松开所有按键，保持机械保护，并按现场方案准备让双脚接触支撑面、进入 reference 首帧。不能把悬空状态下的跟踪效果当作落地稳定性验收。
5. 确认没有另一个 controller 或 SDK 示例在控制机器人。本程序不会自动关闭原厂服务；启动时若发现其他 `LowCmd` 发布者会拒绝接管。不要运行会主动控制电机的 SDK 示例来“测试网络”。

### 步骤 5：只编辑实机配置中的明确字段

用文本编辑器打开 `configs/sim2real.yaml`，例如：

```bash
nano configs/sim2real.yaml
```

在已有的 `deployment:` 下修改 `interface`，现场条件确认后才将 `hardware_enabled` 设为 `true`。下面只展示相关字段，**不要用这段替换整个 YAML**：

```yaml
deployment:
  mode: hardware
  interface: enp3s0           # 换成步骤 3 核实的网卡名
  domain: 0
  hardware_enabled: true     # 由操作者现场手动启用
```

保持原文件其余字段；尤其确认下面这些值不变：

```yaml
FSM:
  OmniXtreme:
    checkpoint_dir: vendor/OmniXtreme/policy
    motion_files:
      - exported/official_quiet.npz
    loop_trajectory: false
    onnx_cuda: true
    sim_friction: false
```

不要加入 `sim_full_motion: true`。保持 `residual_scale=1`、LPF 系数全部为 1；默认 `deployment.auto_start=false`、`deployment.loop=false`。随后再次运行：

```bash
bash scripts/launch_real.sh
```

它仍然只检查，不连接。仅修改网卡、`hardware_enabled` 不改变 policy 验收指纹；如果还改了 motion、PD、FixStand 等配置，就需要新的匹配验收，不能直接继续。

### 步骤 6：人工启动，输入确认之前不接管

先在**同一个交互终端**为这一轮准备日志目录：

```bash
OMNI_RUN_DIR="$PWD/reports/hardware/$(date +%Y%m%d_%H%M%S)"
mkdir -p "$OMNI_RUN_DIR"
cp configs/sim2real.yaml "$OMNI_RUN_DIR/sim2real.yaml"
touch "$OMNI_RUN_DIR/start.marker"
```

实机启动指令本身是：

```bash
bash scripts/launch_real.sh --arm
```

如果要同时保存终端日志，**用下面这一条替代上面的启动命令，只执行其中一条**。输出经过 `tee`，键盘输入仍来自交互终端：

```bash
set -o pipefail
bash scripts/launch_real.sh --arm 2>&1 | tee "$OMNI_RUN_DIR/console.log"
OMNI_EXIT_CODE=${PIPESTATUS[0]}
printf 'Controller exit code: %s\n' "$OMNI_EXIT_CODE"
```

程序先执行 preflight，随后在终端提示现场条件，并等待操作者准确输入：

```text
ARM G1 29
```

**输入前不会初始化实机 DDS；输入后才会检查冲突发布者、等待有效 LowState、加载/预热模型，然后开始 Passive 阻尼。** 它不是只读连接测试，确认后必须已经有机械支撑。5 秒内没有收到有效状态会拒绝启动。

看到下面的 `READY` 再进行步骤 7；模型预热期间不要提前按启动组合键：

```text
READY: L2+Up -> FixStand (wait >=3 seconds); R1+X -> finite OmniXtreme; L2+B -> latched damping
```

<a id="hardware-gamepad"></a>

### 步骤 7：按手柄顺序执行，不能跳过 FixStand

下面都是**连接到 G1 的遥控器**按键，不是电脑键盘；L2 对应代码里的 `LT`，R1 对应 `RB`。

| 顺序 | 具体操作 | 应看到的结果 |
|---|---|---|
| 1 | `READY` 后先保持支撑，确认没有异常 | 当前为 Passive，只发送阻尼，不会自行站起 |
| 2 | 按住 **L2**，点按方向键 **↑**，然后松开 | 日志 `FSM -> FixStand`，约 3 秒过渡到 reference 首帧姿态 |
| 3 | 至少等待 **3 秒**，确认脚下支撑和姿态正常 | 程序还要求各关节距目标 <0.25 rad、速度 <1 rad/s |
| 4 | 按住 **R1**，点按 **X**，然后松开 | 日志 `FSM -> OmniXtreme`，同一官方 checkpoint 执行约 5 秒低动态 reference |
| 5 | 全程保持防跌落保护，等待本轮结束 | 正常打印 `STOP status=COMPLETE`，进入阻尼并退出，不循环 |

如果出现 `OmniXtreme entry refused`，不要连续强行按键；先确认是否完成 FixStand、关节是否到位或是否仍在运动。有异常就按停止流程处理。没有自动从 FixStand 跳到 policy 的功能。

**需要停止时：** 手柄 `L2+B` 锁存软件停止并转阻尼，通常记录为 `STOP status=FAULT`；终端 `Ctrl+C` 请求退出并转阻尼，通常记录为 `OPERATOR_STOP`。故障后不能在同一进程重新启动 policy。软件停止依赖通信和主机仍工作，独立急停由现场操作者掌控。

当前脚本在 `READY` 后设置最多 300 秒进程运行时间，包含等待按键和 FixStand；这不是让 motion 播放 300 秒。达到时间上限也会阻尼退出。结束时通常继续发送约 0.5 秒阻尼，然后进程退出；**之后不再由本进程持续发送控制命令**。实机不会像 GUI 一样冻结在最后姿态。

### 步骤 8：保存本轮记录，恢复禁用状态

保持支撑，等待程序退出。仍在步骤 6 的终端内，归档**本轮新生成**的数据，避免启动失败时把旧文件误当成新记录：

```bash
for OMNI_TRACE_FILE in reports/raw/manual_hardware.npz reports/raw/manual_hardware.npz.publish.csv; do
  if [ -f "$OMNI_TRACE_FILE" ] && [ "$OMNI_TRACE_FILE" -nt "$OMNI_RUN_DIR/start.marker" ]; then
    cp "$OMNI_TRACE_FILE" "$OMNI_RUN_DIR/"
  fi
done
```

随后编辑 `configs/sim2real.yaml`，把 `hardware_enabled` 改回 **`false`**。按设备官方流程结束调试或关机；不要在无支撑情况下撤电。下一轮仍需重新检查现场条件、人工启用并输入确认。

查看 `console.log` 的最终状态和触发原因。没有 NPZ 可能表示在进入 policy 之前已拒绝，或发生无法正常收尾的故障；此时保留 console 与配置，不能当作成功记录。

有非空 `manual_hardware.npz` 时，可以离线查看本轮计算时延：

```bash
.venv/bin/python - "$OMNI_RUN_DIR/manual_hardware.npz" <<'PY'
import sys
import numpy as np
with np.load(sys.argv[1], allow_pickle=False) as data:
    latency = data['latency_ms']
    print('Recorded control cycles:', len(latency))
    if len(latency) == 0:
        raise SystemExit('No policy cycles recorded; inspect console.log first.')
    for i, name in enumerate(['FK', 'Base', 'Residual', 'control_cycle']):
        v = latency[:, i]
        print(f'{name}: mean={v.mean():.3f}, P95={np.percentile(v,95):.3f}, '
              f'P99={np.percentile(v,99):.3f}, max={v.max():.3f} ms, >20ms={(v>20).sum()}')
    if len(latency) > 1:
        period = np.diff(data['cycle_start_ms'])
        print(f'Observed policy rate: {1000/period.mean():.3f} Hz')
PY
```

这是计算到 target 提交的耗时，不是电机实际响应时延。只有软件完成日志也不能说明实机动作稳定；需结合现场姿态、机械保护介入情况、速度/倾角保护和状态丢失记录一起评估。额外故障机制见 [实机技术说明](docs/SIM2REAL.md)。

<a id="hardware-troubleshooting"></a>

### 常见提示与下一步

| 提示/现象 | 含义与处理 |
|---|---|
| `Hardware remains disabled` | 配置仍为禁用；只在完成现场条件后人工修改，不是模型加载失败 |
| `Interactive operator TTY required` | 当前没有交互终端；登录控制计算机的终端后手动执行 |
| `Explicit hardware interface/domain required` | 核对实际网卡名与 domain 0；不能使用 `lo` |
| `Missing target-machine qualification` / `Qualification ...` | 报告缺失、失败或与当前环境/配置不符；回到步骤 2 |
| `Existing LowCmd publisher` / `Another controller owns interface/domain` | 存在冲突控制进程；由操作者核实并停止冲突源，再重新开始流程 |
| `DDS connection timeout or invalid G1 state` | 核对线缆、接口、开发模式、29-DoF/mode、CRC 与状态有效性；不要通过放宽阈值排除报错 |
| `OmniXtreme entry refused` | 尚未完成 FixStand 或姿态/速度不满足进入条件 |
| 5 秒左右 `COMPLETE` 后退出 | 默认低动态实机轨迹的正常行为；仍需要支撑，阻尼不会保持站立 |
| `FAULT` / 推理超时 / tilt 或速度保护 | 本轮停止，保存记录并定位原因；不自动重试 |
| `Full official motion profile is simulation-only` | 149 秒完整动作配置用于仿真；当前实机入口不支持该 profile |

更详细的实现说明见 [SIM2REAL](docs/SIM2REAL.md)、[Jetson](docs/JETSON.md) 和 [源码审计](docs/AUDIT.md)。整个流程不会自动扫描机器人、自动选网卡、自动关闭原厂服务或开机自启。

## 6. 结构与数据流

```text
configs/       独立 x86 / Jetson / 实机配置；实机默认禁用
src/           适配后的 State_OmniXtreme、离线 replay、DDS main
include/       复用的 FSM / G1 adapter / 安全消息封装
sim/           复用并修补的 Unitree G1Bridge、物理 driver 和可选原生 viewer
scripts/       安装、构建、噪声/轨迹准备、parity、启动、验收
vendor/        五个固定版本的原始仓库；无 checkpoint 修改
artifacts/     motion、噪声 tape、PD 参数、仿真 sensor overlay；旧 ONNX 链接仅兼容历史配置
reports/       审计/测试结果，原始 NPZ、CSV、日志和环境快照
```

```mermaid
flowchart LR
  SIM[Unitree MuJoCo G1Bridge] -->|LowState / DDS 42 / lo| RX[有效性与时效检查]
  RX --> SNAP[一致的状态快照]
  SNAP --> FK[官方 FK ONNX]
  FK --> OBS[90 real + 64 command + 15帧历史]
  NOISE[共享 initial noise / IMU noise] --> OBS
  OBS --> BASE[Base ONNX]
  BASE --> RES[183维 Residual ONNX]
  RES --> TARGET[残差相加 / scale+bias / envelope]
  TARGET --> PUB[独立发布周期与超时保护]
  PUB -->|LowCmd| SIM
```

如遇 `GLIBCXX` 错误，用 `bash scripts/build.sh` 重建；脚本会避开 Conda 的 fmt/yaml-cpp，避免链接旧 libstdc++。如 CUDA provider 加载失败，运行 `source scripts/env.sh` 后检查日志；程序拒绝将请求的 GPU 静默降级成 CPU。CPU 配置用于对齐和诊断，本机测试曾出现超过 20 ms 的周期，不作为实时部署推荐。

## 7. 交付包与审查

- `dist/omnixtreme_deploy_source.tar.gz`：源码、独立配置、脚本、中文文档、上游对照补丁及汇总报告。解压后按第 3 节安装，不包含 x86 二进制或 venv。
- `dist/omnixtreme_deploy_evidence.tar.gz`：本次原始 NPZ/CSV/log、默认 motion/noise 和源 motion，便于复查共同输入与统计。
- `dist/SHA256.json`：两个包的大小和校验值。打包命令为 `.venv/bin/python scripts/package.py`。
- `patches/`：保留框架与上游的 unified diff；`docs/AUDIT.md` 解释每项行为差异。

现有完整目录可以直接离线运行。将源码包搬到另一台机器后需下载固定版本的 vendor/依赖并重新编译、验收；证据包中的 x86 结果不能授予新机器实机资格。
