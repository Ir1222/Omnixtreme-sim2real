# 已记录的实验与本地运行数据

本目录中提交到 Git 的 Markdown、JSON 和少量日志/截图，是当前 x86-64 / RTX 4090 D 环境的历史实验记录。报告保留原测量值、模型/二进制哈希和当时的文件路径；其中的绝对路径是来源信息，不是新机器必须使用的安装路径。

- [TEST_REPORT](TEST_REPORT.md)：Python/C++ parity、两套低动态 DDS 场景、计算时延和故障注入。
- [MOTION_DIAGNOSIS](MOTION_DIAGNOSIS.md)：默认静止片段与完整官方 motion 的区别，以及完整动作实测。
- [VIEWER_TEST_REPORT](VIEWER_TEST_REPORT.md)：图形界面与控制结束行为。
- [CHECKPOINT_PIPELINE_REPORT](CHECKPOINT_PIPELINE_REPORT.md)：官方 checkpoint 来源与实际加载路径核对。

Git 仅包含 `.gitignore` 明确允许的摘要和图示。体积较大的原始 NPZ、CSV、PPM、完整 motion、模型、环境快照，以及 `reports/hardware/` 下的真实设备记录留在本地；需要时由原实验机器保存的 evidence 包提供。报告中的 fixture 文件名或哈希并不表示对应数据已上传。新机器运行 `bash scripts/validate.sh` 后会生成自己的原始数据和报告。

`preflight.py` 会检查当前环境、controller、配置及报告是否匹配。复制历史报告不能代替重新构建和验收；本目录不提供任何真实 G1 或 Jetson 已验收的证明。不要为了让 preflight 通过而手动修改测试结果。
