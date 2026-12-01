# 完整 motion 入口及 GUI 结束行为更新后的图形回归

测试时间：2026-12-01T16:09:12.084251+08:00

实际创建本机 DISPLAY=:1 的 MuJoCo 窗口；下表均对应当前 controller。默认 GUI 在位置控制释放时暂停物理，状态文字明确标为 `not balancing`。headless 继续模拟阻尼，不改变实机行为。

| 用例 | 结果 | 周期 | mean ms | P95 ms | P99 ms | max ms | 在线 target 最大误差 rad | 释放后暂停 |
|---|---|---|---|---|---|---|---|---|
| [sim2sim_viewer_official](sim2sim_viewer_official.json) | PASS | 250 | 1.908 | 2.298 | 3.240 | 4.087 | 8.34465e-07 | True |
| [sim2sim_viewer_unitree](sim2sim_viewer_unitree.json) | PASS | 250 | 1.973 | 2.972 | 3.314 | 3.723 | 1.311302e-06 | True |
| [sim2sim_official](sim2sim_official.json) | PASS | 250 | 1.806 | 2.657 | 3.062 | 3.196 | 1.251698e-06 | False |
| [sim2sim_unitree](sim2sim_unitree.json) | PASS | 250 | 1.825 | 2.181 | 3.146 | 3.408 | 7.152557e-07 | False |

两套 GUI 和 headless 均完成 250 个有限控制周期。GUI 在位置控制阶段维持直立，结束后已检查 `physics_paused_after_control=true`；暂停姿态不计为平衡控制能力。

[官方场景截图](raw/viewer_official.png) · [Unitree 场景截图](raw/viewer_unitree.png)

完整官方 motion 另行运行 7467 周期，记录见 [official_motion_full.json](official_motion_full.json) 和 [诊断报告](MOTION_DIAGNOSIS.md)。其通过范围仅为仿真执行、共同输入 parity 和计算预算，不授予高动态实机资格。

[完整 motion 的动态跟踪截图](raw/official_motion_inverted.png) · [10 秒入口复测](official_motion_prefix_500.json)

没有连接真实 G1，也没有在 Jetson 测试。Controller SHA256：`3d790d75ead407a36e49d090fb02bf3535fe65148c900aad328b9c7579ebda5f`。
