# DDS Sim2Sim 图形界面

不加 `--viewer` 的 `bash scripts/launch_sim2sim.sh --scene official` 默认不创建窗口。这是 headless 模式，仍然在执行实际物理仿真和 DDS 控制。

现在推荐使用名称更明确的 `--scene`；`--model` 保留为兼容别名，二者都只选择物理场景，不选择 policy。所有场景直接使用 `vendor/OmniXtreme/policy` 中的官方 checkpoint。

## 直接使用

在安装工程的电脑图形桌面上打开终端：

```bash
cd /home/han/pyx/omnixtreme_deploy
bash scripts/launch_sim2sim.sh --scene official --viewer
# 看完整官方 motion 的动态动作，约 149 秒，单次执行
bash scripts/launch_sim2sim.sh --scene official --motion official --viewer
```

使用 Unitree 原生物理模型：

```bash
bash scripts/launch_sim2sim.sh --scene unitree --viewer
```

一个命令同时启动仿真窗口和 C++ controller，走 loopback DDS domain 42。两个命令分开执行。模型加载时画面暂时静止；不加 `--motion official` 时，随后执行约 5 秒的默认低动态站立片段。加上它则从已下载的原始 motion 第 0 帧开始跟踪，7467 个控制周期，约 149 秒。它们加载完全相同的官方 checkpoint。

结束后 controller 转阻尼，GUI 自动暂停物理，显示 `Control stopped - PHYSICS PAUSED (not balancing)`，随后关闭窗口并进行在线状态的 Python 对齐检查。正常日志包含 `STOP status=COMPLETE`。暂停仅是图形演示结束行为，机器人已经没有位置控制；故障撤掉控制时同样暂停，日志会明确记录 FAULT，不会伪装成成功。此前“站立几秒后摔倒”正是默认静止片段结束后阻尼释放的结果，见[诊断证据](../reports/MOTION_DIAGNOSIS.md)。

若要复现位置控制结束后继续物理演化的过程，加 `--show-damping`：

```bash
bash scripts/launch_sim2sim.sh --scene official --viewer --show-damping
```

完整动态 motion 的报告只验证执行完成、共同输入的 target parity 和计算时延；`dynamic_tracking_certified: false` 明确表示没有高动态实机认证。原始 reference 本身有低位和倒立动作，不能把“全程保持直立”作为这条 motion 的成功标准。

图形运行默认写 `reports/sim2sim_viewer_official.json` 或 `reports/sim2sim_viewer_unitree.json`，对应日志在 `reports/raw/`，不会覆盖无窗口的标准资格报告。

完整官方动作默认写 `reports/sim2sim_official_motion_viewer_official.json`。前 10 秒快速检查可使用 `--motion official --steps 500`。完整 motion 模式自动开启跟随镜头；它只允许本机仿真，不改变默认低动态或实机保护。

## 窗口操作

| 操作 | 效果 |
|---|---|
| 左键拖动 | 旋转观察角度 |
| 右键拖动 | 平移镜头 |
| 滚轮 | 拉近或拉远 |
| R | 恢复初始镜头 |
| F | 跟随机器人 / 自由镜头切换 |
| Esc / 关闭窗口 | 结束这次仿真 |
| 终端 Ctrl+C | 停止本次启动的仿真器和控制器 |

提前结束不是“完整轨迹通过”，可能产生非零退出码或 FAULT 记录，这是停止后通信中断的预期结果。没有跟踪过程中手动暂停/重置物理或鼠标施加外力入口；镜头操作不改变机器人状态。

需要观察更久，可以运行已经生成并验收过的 20 秒合成静止保持轨迹，仍然只执行一次：

```bash
bash scripts/launch_sim2sim.sh --scene unitree --viewer \
  --config configs/benchmark_hold.yaml --name viewer_hold
```

如果该配置尚未生成，先执行 `.venv/bin/python scripts/prepare_hold_benchmark.py`。

## 本地桌面与 SSH 的区别

窗口显示在程序使用的图形会话里。普通 SSH 命令行不会自动将服务器窗口传到你自己的电脑。

- **直接在这台 Ubuntu 电脑的桌面终端操作**：运行上面的 `--viewer` 命令。
- **通过远程桌面使用服务器**：进入服务器桌面，在远程桌面里的终端运行同一命令。
- **只有普通 SSH、服务器没有图形会话**：先建立可用的远程桌面/OpenGL 环境；否则保持 headless。仅添加 `--viewer` 不能创建远程桌面。

```bash
echo "$DISPLAY"
echo "$WAYLAND_DISPLAY"
```

两者均为空时，启动脚本会在运行仿真器之前提示没有显示环境。变量非空但仍出现 `Cannot open a desktop display` / `GLFW ...`，通常需要确认会话访问权限或 OpenGL 驱动。不要通过猜测 `DISPLAY=:0` 或使用 `xhost +` 绕过访问控制。

## 在另一台机器构建

当前机器已经编译启用 viewer。新机器额外需要开发库：

```bash
sudo apt-get install libglfw3-dev libgl1-mesa-dev
bash scripts/build.sh
```

构建日志应包含 `DDS Sim2Sim native viewer enabled`。没有这些库时仍可构建 headless，但 `--viewer` 会明确报错。Jetson 同样需要本地图形会话和对应 OpenGL 驱动；本次没有在 Jetson 测试窗口。

## 实现与验证边界

MuJoCo/GLFW 渲染在主线程执行，物理步进和 G1Bridge 在一个专属线程运行。两者只通过加锁的 qpos/qvel/time 快照交换数据；渲染拥有单独的 mjData，不会修改物理状态。控制器、policy observation、模型、motion 和实机入口不变。

图形渲染会占用 GPU/CPU，图形模式的耗时应使用该次报告评估，不能直接套用 headless 的延迟。窗口采用 [MuJoCo 原生可视化 API](https://mujoco.readthedocs.io/en/stable/programming/visualization.html)，GLFW 调用遵循其[主线程要求](https://www.glfw.org/docs/latest/intro_guide.html#thread_safety)。

需要保存一张实际跟踪阶段的画面时：

```bash
bash scripts/launch_sim2sim.sh --scene official --viewer \
  --viewer-screenshot reports/raw/viewer_official.ppm
```

输出为 PPM 图像，只有进入有效位置控制阶段后才保存；这不是离线另起一个 Python policy 的渲染。

可以加 `--capture-at 6.2` 在指定物理时间之后保存第一张有效跟踪画面；仿真等待加载的墙钟时间不计入这个时间。
