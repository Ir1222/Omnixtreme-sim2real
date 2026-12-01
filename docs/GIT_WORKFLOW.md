# 维护这套部署 pipeline

远端仓库为 `https://github.com/Ir1222/Omnixtreme-sim2real.git`，主分支为 `main`。Git 保存部署实现、可复现配置、测试、文档、上游版本锁定文件和经过选择的报告；模型与 motion 由固定来源下载，不重复提交。

## 第一次获取

```bash
git clone https://github.com/Ir1222/Omnixtreme-sim2real.git
cd Omnixtreme-sim2real
# 先按 README 第 3 节安装系统依赖
bash scripts/bootstrap_x86.sh
bash scripts/validate.sh
bash scripts/launch_sim2sim.sh --scene official --motion official --viewer
```

以上流程不会启动实机。Jetson 使用 [JETSON.md](JETSON.md) 的原生构建流程，不能运行 x86 安装命令后直接沿用 x86 报告。

## 修改与提交

在控制程序已经退出、机器人有机械支撑时维护代码。先查看工作区，避免覆盖现场修改：

```bash
git status --short
git diff
git switch -c work/my-change
```

按改动范围运行验证。只改文档时核对命令与链接；改 controller、模型路径、motion、PD 或运行环境时按 README 重新构建、验收。不要在机器人运行控制时编译或切分支。

选择要提交的文件并查看暂存差异；路径按实际修改替换：

```bash
git add README.md docs/
git diff --cached
git commit -m "Document deployment changes"
git push -u origin work/my-change
```

确认代码和证据后再合并到 `main`。提交前把 `configs/sim2real.yaml` 恢复为 `hardware_enabled: false`、`interface: OPERATOR_MUST_SET_INTERFACE`；现场网卡设置和真实设备日志不应成为通用默认配置。`.gitignore` 会排除 `reports/hardware/`、原始数组、依赖、权重和生成的实验配置；它不会自动清理已经暂存的文件，仍需检查 `git diff --cached`。

## 在另一台机器更新

先保留现场配置和当前版本号，再检查工作区。仅在工作区干净且确认不需要保留的本地改动已妥善处理后执行：

```bash
git rev-parse HEAD
git status --short
git switch main
git pull --ff-only
```

不要使用 `git reset --hard` 覆盖未知修改。上游版本、依赖或安装流程发生变化时按更新后的 README 准备资源；controller 改变时重新构建和验收：

```bash
bash scripts/build.sh
bash scripts/validate.sh
bash scripts/launch_real.sh
```

最后一条仍是离线检查。实机启动必须重新按 [README 的人工流程](../README.md#sim2real-steps)操作。

## 标记一次验收版本

确认某个提交在指定机器与配置上验收通过后，可创建带说明的标签。名称应明确仿真范围，不应写成未经验证的“实机稳定版”：

```bash
git tag -a sim2sim-validated-YYYYMMDD -m "Validated Sim2Sim; see reports and recorded environment"
git push origin sim2sim-validated-YYYYMMDD
```

将标签或 commit SHA 连同设备型号、配置副本和本轮日志一起记录。需要检查旧版本时，先保证工作区干净，再 `git switch --detach <已确认的提交或标签>`；旧代码也需要与其依赖、模型及配置匹配，不能仅切换源码就直接控制机器人。
