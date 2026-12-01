# 官方 checkpoint pipeline 重新审计与验收

最初 checkpoint 路径审计：2026-12-01T15:28:06.715476+08:00

本轮完整 motion 入口及回归更新：2026-12-01T16:09:12.084251+08:00

核对结论：此前 exported 下的三个 ONNX 是官方文件的软链接，并未使用替代训练权重。本轮将其改成显式直接路径，补上“实际配置选中的文件”的校验，并将物理场景参数明确为 --scene（兼容 --model）。

官方仓库：https://github.com/Perkins729/OmniXtreme.git；固定 commit 与查询时远端 HEAD 均为 `6f2716d1b1d1132d513d86beb2193f5b18f11fcd`。

| 官方文件 | 工作区与官方 Git blob 一致的 SHA256 |
|---|---|
| base_policy_trt.onnx | `b050772c0b49c813f457cdf21bb3e4f23a027e2e22c5279ab23423ea264007e2` |
| residual_policy.onnx | `6174205a430b84ec51d3f15e014907504a9ad0c38575535a509bc771ebbc1d85` |
| fk_trt.onnx | `16c1c04d431a15964db422180039c2d0fb688eeb246d0bdbc041de9a25d756ef` |

[完整来源证明](checkpoint_source_audit.json) · [Sim2Sim 配置解析](checkpoint_provenance.json) · [Sim2Real 配置解析](checkpoint_provenance_sim2real.json)

## 本次验证

- CPU/CUDA 11 项中间与最终张量 parity 通过；完整官方 motion 的 1000 帧变化 reference parity 通过。
- 官方/Unitree 两套 DDS headless 通过，两套实际图形窗口通过；1000 周期保持测试通过。
- 19 项 pytest 通过，其中 2 项覆盖完整 motion profile 的硬件拒绝，6 项覆盖 checkpoint 路径选择与错误模型的启动前拒绝。
- DDS 数据包检查与通信超时/100 ms 推理卡顿注入通过。
- 不带 --arm 的实机入口仅离线检查，确认同一套官方模型以及当前二进制/环境资格，未初始化实机 DDS。
- 第一次整轮测试暴露了继承 Conda MKL 环境后的 NumPy/Torch 加载顺序冲突；调整导入顺序后，完整脚本重跑通过。首次失败日志保留为 checkpoint_validation_first_attempt.log。

[完整延迟/数值报告](TEST_REPORT.md) · [GUI 报告](VIEWER_TEST_REPORT.md) · [完整验证日志](validation.log) · [pytest](pytest.log) · [实机离线检查](preflight.log)

新增完整 motion 的 7467 周期 GUI 仿真与 Python 基线比较见 [MOTION_DIAGNOSIS](MOTION_DIAGNOSIS.md)。默认 GUI 释放控制后明确暂停物理；默认低动态配置、实机保护保持原样。

## 使用

```bash
cd /home/han/pyx/omnixtreme_deploy
# 默认低动态片段
bash scripts/launch_sim2sim.sh --scene official --viewer
# 完整官方 motion，仅仿真
bash scripts/launch_sim2sim.sh --scene official --motion official --viewer
# 实机默认仅检查，不连接机器人
bash scripts/launch_real.sh
# 操作者按文档完成配置与现场确认后，手动启动
bash scripts/launch_real.sh --arm
```

实机与 Jetson 仍未上机实测。默认低动态 reference、非循环播放和人工实机准入均保留。完整说明见 [官方 checkpoint pipeline](../docs/OFFICIAL_CHECKPOINT_PIPELINE.md)。
