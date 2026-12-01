# 首次 GitHub 发布的干净 checkout 验证

时间：2026-12-01T18:45:26.251796+08:00。验证的实现提交：`2d667a899fc31517ba2be46b094bf2f1e743ad6b`；随后发布提交仅增加本记录。

从本地已提交的 Git 源码另行 clone 到临时目录。复用本机已有的固定版本 vendor 仓库及 Python 环境，未重新安装依赖或重新下载模型，因此本记录不声称完成全新操作系统上的安装测试。

在独立目录重新校验上游版本，生成运行参数、固定噪声、官方 quiet excerpt 和 sensor overlay，并从源码构建全部 C++ 目标。没有复制原工作区的 build 或生成的 parity fixture。

| 检查 | 结果 |
|---|---|
| C++ 构建 | omni_ctrl、omni_replay、unitree_mujoco_headless、test_dds_state_guard 全部成功 |
| pytest | 19 项通过；安全测试无需先运行 parity |
| DDS 数据包 ctest | 1 项通过 |
| CUDA FP32 parity | 11 个中间/最终张量通过 |
| 官方 motion 前 10 秒、本机 DDS 仿真 | 500 周期完成，在线 target parity 通过 |
| 相同在线输入的 target 最大绝对误差 | 5.9604645e-06 rad |
| 控制计算 mean / P95 / P99 / max | 1.870 / 2.464 / 3.166 / 4.202 ms |

首次检查发现安全测试引用了上次运行留下的 NPZ；已改为生成固定的有限输入，并在没有旧 fixture 的 checkout 重跑通过。仅改测试准备，未改 policy 或 controller。

[结构化结果](GIT_CHECKOUT_VALIDATION.json)。完整动态实机能力未认证；没有连接真实机器人，默认硬件配置仍禁用。此处短仿真为发布完整性检查，长期性能与完整 149 秒动作结果见其他报告。
