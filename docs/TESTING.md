# 测试定义、复现与解释

## 数值 parity

`scripts/oracle.py` 不启动原来的 viewer，而是创建官方 DeployNode 的 I/O 容器，调用原版 `lowlevel_state_mujoco()` 和 `compute_observations()`。最终 envelope 的代码直接从官方 main_loop 取出编译执行。ONNX bytes 与 C++ 一致；输入由 NPZ fixture 注入。

float32 fixture 包含 q、dq、wxyz quat、local omega、initial_noise、gyro_noise。随机状态覆盖非零 roll/pitch/yaw；dq 包括 0、±高速、0.01 邻域以及不同 motor envelope 边界。C++ 拒绝 Fortran-order 输入，不假定任意 NumPy 数组都是 C-order。

`parity.py` 比较 11 个中间/最终张量，以 `abs_error <= 2e-4 + 2e-4*abs(expected)` 验收，同时记录 max/mean absolute error。history 比较覆盖首帧清零、15 帧过渡及滚动历史。previous base/final action 各自来自同一语言前一步，能暴露历史递推偏差。

`extended_parity.py` 另外在完整官方 motion 的前 1000 帧进行变化 reference 测试。生成的 `configs/parity_motion.yaml` 标为 **offline**，C++ 实机/仿真入口均不接受该模式。

```bash
source scripts/env.sh
.venv/bin/python scripts/extended_parity.py
```

每次报告对应独立的 `reports/raw/<report>_inputs.npz`、`_python.npz`、`_cpp.npz`，不使用两个独立 seed 假装具有相同 initial_noise。不要删除原始 fixture 后仅保留误差统计。

## DDS Sim2Sim

控制器 `omni_ctrl` 与 `unitree_mujoco_headless` 是两个 C++ 进程。使用固定 `lo`、DDS domain 42、Unitree HG 消息和 CRC。物理步长 4 ms，policy 20 ms，命令发布调度 1 ms。固定初态保留官方 constructor 的一次零 target PD 初始步。

加入 `--viewer` 可显示同一套 DDS 闭环。图形线程读取独立状态副本，物理线程独占仿真 mjData。`validate.sh` 保持无窗口，图形测试需要桌面显示；图形功能的独立实测见 [VIEWER_TEST_REPORT](../reports/VIEWER_TEST_REPORT.md)。

两种实验必须分开解释：

1. **官方 MJCF + Unitree DDS bridge**：只增加/重排传感器，原机器人动力学不变，检查通信路径引入的效果。
2. **Unitree stock MJCF + 同一 controller**：质量、几何、actuator 和接触配置可能不同，检查跨物理模型行为。不能期待闭环逐步 bitwise 相同。

两者的 online trace 会重新送入官方 Python oracle；对相同在线状态计算的 target 才是严格 parity 比较。独立 Python 闭环和 DDS 闭环的 root height、tilt、joint RMSE 是行为对比，受到采样时刻、异步通信和物理模型差异影响。

仿真 CSV 记录 command_active。稳定性统计只包含有位置增益的有效控制阶段；轨迹结束后的阻尼导致自由机器人下落是另外一个阶段，不把它混入 active tracking，也不隐藏这件事。机械保护是实机结束动作的一部分。

GUI 默认在位置控制释放时暂停物理；CSV 的 `physics_paused` 和画面上的 `not balancing` 明确标记这个阶段。headless 默认仍继续模拟阻尼；GUI 可用 `--show-damping` 恢复这一行为。暂停后的姿态不能作为稳定性证据。

`--motion official` 是独立的完整动态 motion 仿真实验，默认 7467 周期；不会覆盖低动态部署资格报告。它绕过仅适用于低动态的倾角、实测速度和实测位置停止阈值，硬编码限制为 lo/domain 42 且禁用硬件，其余异常与超时检查保留。报告的 `qualification_scope` 为 `simulation execution and numerical parity only`，通过仅表示完成、同输入 target 一致及计算预算满足；`dynamic_tracking_certified: false`。低位、翻转可能是 reference 的要求，必须同时查看 reference、关节 RMSE 和官方 Python 行为，不能沿用静止实验的直立判据。

## 延迟

原始 `latency_ms[:,0:4]`：FK、Base、Residual、control_cycle。使用 steady_clock host wall time，ORT 输出读回 CPU 后计时，因此包含 GPU 完成和必要同步，不只是异步 kernel enqueue。

- offline control_cycle：状态设置、观测/历史、全部 ONNX、scale/envelope。
- DDS control_cycle：从读取状态快照到完整 target 提交给发布线程；trace 序列化在停机后进行。
- `.publish.csv`：独立 FSM/状态快照/命令发布调用耗时。
- `cycle_start_ms`：policy 周期开始的绝对 steady-clock 毫秒，差分统计调度周期与实际 Hz。

warmup 30 次不计入稳定态统计，且重置全部 history/previous action。报告给出 mean/P95/P99/max、超过 20 ms 的样本数。DDS 往返传输和真实电机固件响应不包含在纯 policy 计算耗时里；不能将该数字标成实机端到端电机延迟。

## 安全测试

`pytest tests`：q/dq/gyro/noise NaN/Inf、零 quaternion、错误形状、Fortran 布局、循环播放、LPF、无效 motion FPS/quaternion，以及默认硬件入口拒绝。硬件拒绝用非交互进程测试，不会打开实机 DDS。

完成安装、资源准备和编译后，安全测试会自行生成固定输入，不依赖旧的 `reports/raw/parity_cuda_inputs.npz`，可在新 checkout 上直接执行。完整 numerical parity 仍由 `parity.py` 独立生成并保存共同输入 fixture。

checkpoint 来源测试覆盖三类实际模型路径被替换时的拒绝、旧软链接与官方文件的相同性，以及错误 checkpoint 配置在 DDS 仿真子进程启动前被拒绝。不能仅凭 vendor 内另有一份正确模型，就放过配置选中的其他文件。

`test_motion_profile.py` 验证完整动作准备器拒绝硬件配置，并验证原生 C++ 实机入口在 DDS 初始化和终端确认之前拒绝 `sim_full_motion: true`，即使同时提供 `--hardware-arm`。

`fault_tests.py`：运行时关闭 LowState 发布，但继续接受 LowCmd；另一轮在第 10 次推理之前人为阻塞 100 ms。两轮都必须报告 FAULT，并在仿真端观察到控制命令转为无位置增益的阻尼。

`ctest` 的 DDS packet 测试在独立 loopback domain 43 只发布合成 LowState，不发布 LowCmd；验证正常包、重复 tick 不刷新时效、NaN、坏 CRC 和错误 mode。

```bash
source scripts/env.sh
.venv/bin/python -m pytest tests -q
ctest --test-dir build --output-on-failure
.venv/bin/python scripts/fault_tests.py
```

这些测试不能替代 ThreadSanitizer、PREEMPT_RT 最坏时延分析、真实通信故障实验或真实机器人急停验收。本次没有宣称完成这些测试。
