# Jetson Orin NX 原生部署与验收

**此环境未在本次工作中实际运行。** 本次可用硬件是 x86-64 / RTX 4090 D，没有连接 Jetson。下述是目标板构建和验收步骤；Orin NX 的 50 Hz 能力必须由目标板报告证明。

## 与 x86 的差异

| 项目 | x86 已验证环境 | Jetson Orin NX |
|---|---|---|
| 架构 | x86_64 | aarch64，必须原生重编译 |
| ONNX Runtime | GPU 1.22.0 Python wheel，同时供 C++ 链接 | 为该 JetPack/CUDA/cuDNN 构建 GPU 1.22.0，Python/C++ 使用同一产物 |
| GPU 执行 | CUDA FP32、TF32 关闭 | 先使用 CUDA FP32；没有提供经验证的 FP16/INT8 路径 |
| DDS SDK | vendor 自动选择 x86_64 库 | vendor 自动选择 aarch64 库 |
| TensorRT | 默认关闭 | 默认关闭；不得复制 x86 engine/cache |
| 性能报告 | reports 中实测 | 在目标板生成，不能搬用 x86 数值 |

## 1. 确认 JetPack 及运行库

```bash
uname -m
cat /etc/nv_tegra_release
/usr/local/cuda/bin/nvcc --version
dpkg-query -W 'libcudnn*' 'nvidia-jetpack*' 2>/dev/null
```

建议使用带 CUDA 12 / cuDNN 9 的 Orin 软件栈并原生构建 ORT。本方案不强行升级设备驱动或刷机。例如 NVIDIA 的 [JetPack 6.1 发布说明](https://docs.nvidia.com/jetson/jetpack/6.1/release-notes/index.html)列出了 CUDA 12.6、TensorRT 10.3 和 cuDNN 9.3。若当前板子版本不同，先确认 GPU 库的主版本匹配；cuDNN 8/9 不能互换。[ORT CUDA 依赖说明](https://onnxruntime.ai/docs/execution-providers/CUDA-ExecutionProvider.html)

## 2. 复制源码与资源

复制本工程，但排除 `.venv/`、`build/`、`reports/raw/` 中的 x86 运行产物。可以复制 `vendor/`、模型原文件和 motion，或在板上执行：

```bash
python3 scripts/clone_locked.py
```

必须保留 `models.lock.json`、`repos.lock.json`。标准配置的 `checkpoint_dir` 直接指向 `vendor/OmniXtreme/policy`，实际加载官方仓库的三个 ONNX 原文件；复制时同时保留 vendor，或执行上述固定版本 clone。`artifacts/policy` 保存 motion 和运行参数。

## 3. Python 与系统依赖

系统依赖与 README 中相同。安装目标 JetPack 官方支持的 PyTorch GPU 包，遵循 [NVIDIA Jetson PyTorch 安装说明](https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html)，不要把 x86 cu126 wheel 直接安装到 ARM。

若 PyTorch 已由 Jetson 环境提供，可创建：

```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
python -m pip install 'numpy<3' 'scipy<2' 'mujoco==3.8.1' \
  'omegaconf==2.3.0' 'PyYAML==6.0.3' 'onnx==1.18.0' \
  'pytest==8.3.5' 'gdown==5.2.0' 'cmake>=3.28' ninja setuptools wheel
python -c 'import torch; print(torch.__version__, torch.cuda.is_available())'
```

这里允许板上 Python 3.10/3.12 兼容的 numpy/scipy 版本，实际版本必须写入报告并在同一环境做 oracle 对齐。若 MuJoCo 3.8.1 没有对应 ARM wheel，应从该版本源码构建；不要静默替换版本并使用旧报告。

## 4. 构建 ORT 1.22.0 CUDA

本工程提供 native build 脚本，按 [ORT 官方 Jetson / CUDA 构建说明](https://onnxruntime.ai/docs/build/eps.html)使用 CUDA 架构 87、较低编译并发。源码构建需要足够磁盘和内存；建议使用 NVMe，观察内存，不在运行机器人控制时编译。

```bash
source .venv/bin/activate
OMNI_CUDA_DIR=/usr/local/cuda OMNI_CUDNN_DIR=/usr \
  bash scripts/build_ort_jetson.sh
python -m pip install vendor/onnxruntime/build/Linux/Release/dist/*.whl
python -c 'import onnxruntime as o; print(o.__version__, o.get_available_providers())'
```

若本机 ORT build 输出目录不同，以日志中的 wheel 路径为准。不得同时在 venv 混装 CPU `onnxruntime` 与 GPU 包。输出必须包含 `CUDAExecutionProvider`。脚本只构建 CUDA，没有启用 TensorRT。

## 5. 准备和构建部署

```bash
source .venv/bin/activate
python scripts/verify_assets.py
python scripts/prepare.py
mkdir -p artifacts
# 已存在时验证 SHA256，否则下载到临时文件并校验
python scripts/fetch_motion.py
python scripts/import_motion.py artifacts/official_motion_download --quiet --set-default
python scripts/prepare_sim.py
bash scripts/build.sh
```

CMake 默认使用 RL Lab vendored ORT 1.22.0 的头文件，它们与 CPU 架构无关；实际链接的库由 ARM venv 自动定位。也可以显式指定同版本头文件和动态库：

```bash
ORT_LIBRARY=/absolute/path/libonnxruntime.so.1.22.0 \
  bash scripts/build.sh -DORT_INCLUDE=/absolute/path/onnxruntime/include
```

先用 `ldd build/omni_ctrl` 检查依赖。C++ 入口无需 PyTorch参与实时推理，PyTorch只供官方 Python oracle、资源准备和验证脚本使用。

## 6. 目标板验收

```bash
source scripts/env.sh
# 名字 x86_gpu 指的是同一份 CUDA FP32 runtime 参数；target 架构由 CMake 决定
bash scripts/validate.sh
bash scripts/launch_sim2sim.sh --model unitree --config configs/jetson_orin_nx.yaml
tegrastats --interval 1000
```

在选定的功耗模式、散热、CPU/GPU 频率、负载条件下保存 `tegrastats` 和报告。功耗模式的编号随模组和 JetPack 变化，不在脚本中硬编码 `nvpmodel -m 0`。若使用 `jetson_clocks`，由操作者按板卡文档手动设置并记录。

必须满足完整计算周期 max <20 ms、数值 parity 通过、DDS 无超时、两套场景有限轨迹完成。P99 通过但存在 max 超时不能解释为严格满足周期。普通 Linux 测试也不能证明硬实时最坏界。没有通过时保持 `hardware_enabled=false`，先分析 profiling/热降频/CPU fallback。

只有完成目标板资格测试后才进入 [实机操作](SIM2REAL.md)。改变 precision、TensorRT EP、模型优化或 actuator 配置都需要新的 parity 和延迟验收；本交付不预先声称这些变更合格。
