# 使用标准 FastSim CLI 进行模型在线评测

> 历史固定版本复现说明：本文保留 Mission 0.1.29 / configured-sdk 0.1.2 与旧25000模型配置及历史验证口径。当前四任务交付使用 Mission 0.1.32、configured-sdk 0.1.4，入口见[四任务云端操作示例](../examples/cloud/four-tasks/README.zh-CN.md)。当前抓取为5cm/30°、0.75秒；通用放置仅检查3D距离≤10cm，不要求开爪或稳定等待，同物体配对放置成功可按 `placement` 来源补记抓取100分。不要用本文历史结果证明新规则下的模型效果。


本文以 Move Box 为例，说明从远端源码、OSS 场景与模型资源开始，使用 `fastsim-model serve` → `fastsim run` → Mission 评测，得到实时三视角、逐任务分数、成功率、Record 和视频的完整流程。任务由源 YAML 在代码内解析，不需要大模型拆解，也不以专家 FSR 动作替代模型输出。

配置使用仓库自带的[完整示例](https://github.com/FastSim-Benchmark/FastSim-Plugins/tree/main/packages/fastsim-plugin-mission/examples/cloud/native-paused-move-box)。同事只需取得对应源码、安装依赖并从 OSS/官方模型源准备资源，不需要开发机目录、site-packages、`.pth` 或本地运行包。

## 1. 固定版本与运行范围

| 仓库 | 使用提交 | 作用 |
| --- | --- | --- |
| FastSim | `b7e9da8a1736610bf76284a1878cc6226405c0b7` | 0.1.0a55 基础上的公开原生 `physics.pause` 服务 |
| FastSim-Plugins | `ab2de54c9155bab2a6f9c5adb06a3cb613e78f83` | Mission 0.1.29、独立 `model-paused@0.1.0`；保留普通 Model 0.2.9 和 Record 0.3.22 接口 |
| FastSim-Model | `95359194e99a0286891701f20b947b02504d5d8d` | 原 SDK/bridge 0.1.0，无源码修改 |
| robot-policy-lab | `50d2dc43d5926390d801511d8ade275a9632875e` | 当前 Move Box 模型的加载、客户端和动作解码，无源码修改 |
| OpenTau | `64544b98711534f14c1ba714672e0c490e589063` | π0.5 模型实现，无源码修改 |
| UniRoboSim | `ad816b410ce3dabdf8c4585712436bf77f00defd` | 0.10.11 |
| UniRoboSim-isaaclab | `6e8ddd88714deaa5935d17d9e9be14cc070b48bd` | 0.10.28，独立 Isaac worker |
| IsaacLab | `2e44ddb2e19536579140496023b5ccb060bc4152` | source 3.0.0-beta2 / distribution 6.1.17，应用 adapter 自带的运行时依赖补丁 |
| cuRobo | `f7d2df102d34011879b7df500a91772fb71c20f6` | 公开标准依赖，distribution `nvidia-curobo==0.8.0.post1.dev67` |

Plugins 固定检出完整发布提交 `ab2de54c9155bab2a6f9c5adb06a3cb613e78f83`，其中包含已验收的功能提交 `ac93450826c91b60d238bac9a01fd313a1e84eb6` 以及配套的仓库说明。两者的运行源码和示例配置完全相同。以下命令检出完整发布版本，让接收方同时取得相匹配的代码、配置和说明。FastSim 与 FastSim-Plugins 的这些提交均已发布至远端 main。

环境分为两套，不能混用解释器：

- **仿真/SDK：Python 3.12**，Isaac Sim 6.0.1.0、IsaacLab 6.1.17/PhysX 1.1.3、Torch 2.11.0+cu128。
- **原生 π0.5 服务：Python 3.10**，OpenTau 0.14.0、Torch 2.10.0+cu128、Transformers 4.57.6。

以下操作在 Linux x86-64 NVIDIA GPU 主机执行，需可用驱动、CUDA 12.8 运行库、磁盘空间和 Git 访问权限；安装 `ffmpeg`、`ffprobe`、中文字体及 Playwright Chromium 所需系统库。可使用组织维护的对应 Isaac 镜像，不需重建整个操作系统。本轮验证范围为真实权重加载与一条完整模型评测；以下模型环境按 π0.5 推理用途安装。

## 2. 运行机目录与源码

`WORKER_ROOT` 是运行机自己选择的目录。所有命令在终端展开它；YAML 不自动展开环境变量，因此示例使用相对于配置文件的路径。

```bash
export WORKER_ROOT=/srv/fastsim/worker
mkdir -p "$WORKER_ROOT"/{repos,envs,configs,cache,results,services}
cd "$WORKER_ROOT/repos"
git clone https://github.com/FastSim-Benchmark/FastSim.git
git clone https://github.com/FastSim-Benchmark/FastSim-Plugins.git
git clone https://github.com/FastSim-Benchmark/FastSim-Model.git
git clone https://github.com/GitHofee/UniRoboSim.git
git clone https://github.com/GitHofee/UniRoboSim-isaaclab.git
git clone https://github.com/isaac-sim/IsaacLab.git
git clone https://github.com/duudual/robot-policy-lab.git
git clone https://github.com/FastSim-Benchmark/curobo.git
git -C FastSim checkout b7e9da8a1736610bf76284a1878cc6226405c0b7
git -C FastSim-Plugins checkout ab2de54c9155bab2a6f9c5adb06a3cb613e78f83
git -C FastSim-Model checkout 95359194e99a0286891701f20b947b02504d5d8d
git -C UniRoboSim checkout ad816b410ce3dabdf8c4585712436bf77f00defd
git -C UniRoboSim-isaaclab checkout 6e8ddd88714deaa5935d17d9e9be14cc070b48bd
git -C IsaacLab checkout 2e44ddb2e19536579140496023b5ccb060bc4152
git -C robot-policy-lab checkout 50d2dc43d5926390d801511d8ade275a9632875e
git -C curobo checkout f7d2df102d34011879b7df500a91772fb71c20f6
mkdir -p robot-policy-lab/repos
git clone https://github.com/TensorAuto/OpenTau.git robot-policy-lab/repos/OpenTau
git -C robot-policy-lab/repos/OpenTau checkout 64544b98711534f14c1ba714672e0c490e589063
```

最终目录：`repos/` 保存源码；`configs/` 保存示例；`cache/assets-library/` 是运行机自己的 FastSim 原生资产库挂载或发布快照；`cache/checkpoint/25000/` 保存原始权重；`cache/checkpoint-serving/25000/` 保存服务视图；`cache/model-assets/` 保存模型 URDF/IK；`cache/hf/` 保存本机官方 tokenizer；`results/` 保存完整评测结果。

## 3. 安装仿真与 SDK 环境

使用新的 Python 3.12 环境，或与下述精确 profile 一致的官方运行环境。不要复制旧环境的 `.pth`。以下以 Conda 创建独立环境；已有符合 profile 的云镜像可跳过其 NVIDIA 大包安装。

```bash
conda create -p "$WORKER_ROOT/envs/sim" python=3.12 pip -y
export SIM_PY="$WORKER_ROOT/envs/sim/bin/python"
export CUDA_HOME=/usr/local/cuda-12.8
export LD_LIBRARY_PATH="$CUDA_HOME/lib64:${LD_LIBRARY_PATH:-}"
export PATH="$WORKER_ROOT/envs/sim/bin:$PATH"
# 若镜像默认标准库不满足 CXXABI_1.3.15，先安装本运行机环境的兼容库：
# conda install -p "$WORKER_ROOT/envs/sim" -c conda-forge 'libstdcxx-ng>=15' -y
# export LD_PRELOAD="$WORKER_ROOT/envs/sim/lib/libstdc++.so.6${LD_PRELOAD:+:$LD_PRELOAD}"
"$SIM_PY" -m pip install --upgrade pip
cd "$WORKER_ROOT/repos"
git -C IsaacLab apply ../UniRoboSim-isaaclab/patches/isaaclab-6.1.17-runtime-profile.patch
"$SIM_PY" -m pip install torch==2.11.0 torchvision==0.26.0 torchaudio==2.11.0 --index-url https://download.pytorch.org/whl/cu128
"$SIM_PY" -m pip install 'isaacsim[all,extscache]==6.0.1.0' --extra-index-url https://pypi.nvidia.com
"$SIM_PY" -m pip install -e ./IsaacLab/source/isaaclab -e ./IsaacLab/source/isaaclab_physx
"$SIM_PY" -m pip install ./UniRoboSim ./UniRoboSim-isaaclab ./FastSim ./FastSim-Model ./FastSim-Model/integrations/fastsim-model-bridge
"$SIM_PY" -m pip install './robot-policy-lab[bridge]'
"$SIM_PY" -m pip install ./FastSim-Plugins/packages/fastsim-plugin-model ./FastSim-Plugins/packages/fastsim-plugin-record ./FastSim-Plugins/packages/fastsim-plugin-replay
"$SIM_PY" -m pip install './FastSim-Plugins/packages/fastsim-plugin-mission[evaluation-paused-model,evaluation-oss,evaluation-video,evaluation-dashboard]'
```

IsaacLab 自带补丁只调整该固定源版本的依赖声明/安装 profile，来自已固定的 adapter 仓库；不是复制开发机补丁。仿真资产使用原生 USD，本例不要求额外转换生产数据。

SDK 的 Move Box 后端还需要公开 cuRobo/FK/IK 依赖。下列约束与本轮 Isaac 环境一致，避免无约束升级破坏 NVIDIA 依赖。

```bash
cat > "$WORKER_ROOT/configs/sim-compatibility.txt" <<'LOCK'
packaging==26.0
websockets==12.0
viser==0.2.7
setuptools-scm==9.2.2
nodeenv==1.11.0
plyfile==1.1.5
pyliblzfse==0.4.1
scikit-image==0.26.0
tyro==0.8.14
tifffile==2026.10.15
docstring-parser==0.18.0
shtab==1.12.1
LOCK
"$SIM_PY" -m pip install -r "$WORKER_ROOT/configs/sim-compatibility.txt"
"$SIM_PY" -m pip install -c "$WORKER_ROOT/configs/sim-compatibility.txt" cuda-core==1.1.1 cuda-bindings==12.9.7 warp-lang==1.13.0 coacd==1.0.7 yourdfpy==0.0.60 numpy-quaternion==2024.0.13 trimesh==4.11.1
"$SIM_PY" -m pip install --no-build-isolation -c "$WORKER_ROOT/configs/sim-compatibility.txt" "$WORKER_ROOT/repos/curobo"
"$SIM_PY" -m playwright install --with-deps chromium
"$SIM_PY" -m pip check
"$SIM_PY" -c 'from unirobosim_isaaclab import create_provider; print(create_provider().probe())'
```

cuRobo 正常构建 wheel，保留运行依赖解析；不要照抄 `--no-deps` 而漏装依赖。模型后端从 OSS 原始配置生成可审计的 kinematics-only solver inputs，位置为 `services/sdk-audit/solver-inputs/`；不会修改 OSS YAML、URDF、RPL 或 SDK。

CUDA 12.8 库路径应优先于旧 CUDA 路径；C++ 标准库必须提供 **`CXXABI_1.3.15`**。本轮已验证缺失该符号会使 Isaac 扩展初始化失败。运行镜像应提供兼容库；Conda 环境可在本机安装 `libstdcxx-ng>=15`，仅在需要时追加该环境的标准库，保留原有 `LD_PRELOAD`：



上述运行库设置在安装 Torch/cuRobo 前建立，并传给 SDK 和批次进程；不设置任何开发机库路径。模型进程也使用 CUDA 12.8，独立环境的依赖不混入仿真 Python。

## 4. 安装 π0.5 模型环境

其他模型若直接实现 SDK callable，可以使用自己的模型运行时。当前 Move Box 权重依赖未修改的 RPL/OpenTau，因此独立安装 Python 3.10 模型服务：

```bash
python3.10 -m venv "$WORKER_ROOT/envs/model"
export MODEL_PY="$WORKER_ROOT/envs/model/bin/python"
"$MODEL_PY" -m pip install --upgrade pip
"$MODEL_PY" -m pip install torch==2.10.0 torchvision==0.25.0 --index-url https://download.pytorch.org/whl/cu128
cat > "$WORKER_ROOT/configs/pi05-serving-runtime.txt" <<'LOCK'
transformers==4.57.6
accelerate==1.15.0
datasets==4.0.0
jsonlines==4.0.0
pandas==2.3.3
pyarrow==25.0.1
draccus==0.11.6
einops==0.8.2
grpcio==1.84.0
protobuf==7.36.2
huggingface-hub==0.36.2
safetensors==0.8.0
Pillow==11.3.0
numpy==2.2.6
scipy==1.15.3
av==17.1.0
imageio==2.38.0
imageio-ffmpeg==0.6.0
deepdiff==9.1.0
google-genai==2.29.0
packaging==25.0
tokenizers==0.22.2
tqdm==4.67.1
termcolor==3.3.0
PyYAML==6.0.3
requests==2.32.5
wandb==0.30.0
LOCK
"$MODEL_PY" -m pip install -r "$WORKER_ROOT/configs/pi05-serving-runtime.txt"
"$MODEL_PY" -m pip install --no-deps "$WORKER_ROOT/repos/robot-policy-lab/repos/OpenTau" "$WORKER_ROOT/repos/robot-policy-lab"
```

上述依赖对应本例 π0.5 推理服务，已用于完整模型加载、warmup、官方 tokenizer 离线加载和真实前向。需要 OpenTau 全量训练环境时，独立使用该提交的官方 `uv.lock` / `uv sync`，其中 NATTEN wheel 由 `uv.sources` 指定。

## 5. 配置与 FastSim 原生资产库

复制仓库内示例，不需要另取开发机配套包：

```bash
cp "$WORKER_ROOT/repos/FastSim-Plugins/packages/fastsim-plugin-mission/examples/cloud/native-paused-move-box/"* "$WORKER_ROOT/configs/"
```

| 配置 | 内容 |
| --- | --- |
| `20batch.yaml` | 20 条独立生产 YAML 的 URI/SHA、Core 原生项目与资产库、Record、5 分钟限时和展示配置 |
| `native.project.yaml`、`native-assets.index.yaml` | Core 项目和7项原始组件发布声明，由 FastSim 检查和加载 |
| `model-deployment.yaml` | 独立暂停 Host、SDK adapter、三相机、43 个关节观测、控制目标和频率 |
| `model-service.yaml` | 当前权重的 SDK 后端、原生模型地址、URDF/IK 和执行配置路径 |
| `checkpoint-files.json` | 14 个模型文件的完整 OSS URI、字节数和 SHA256 |
| `model-assets.json` | 模型侧 4 个 URDF/IK 配置文件的 URI/SHA256 |
| `move-box-20-sources.json` | 与 batch 一致的 20 条生产源清单，布局00至19各一次 |

Mission 配置的相对路径按配置文件所在目录解析，Core 项目及 registry 使用下述原生基准。示例从 `configs/` 访问 `../repos/`、`../cache/` 和 `../results/`；`model_deployment` 的 SHA 已与相邻文件匹配。自定义修改部署文件后，需更新 batch 中该 SHA。

OSS 根为 `s3://jdcloud-embody-data/assets/benchmark-assets/data/`，endpoint 为 `https://s3.cn-north-1.jdcloud-oss.com`，region 为 `cn-north-1`，使用 S3v4/path style。凭据由运行机身份、环境或受保护的标准凭据文件提供，需要所选前缀 ListBucket/GetObject 权限。不要将密钥写入 YAML、源码或结果；连接不继承环境代理。

**仿真资产由 FastSim Core 负责解析、检查、缓存和加载。Mission 不扫描 OSS 目录、不遍历仿真依赖、不下载 USD/纹理、不检查后端 variants，也不生成资产项目。** Mission 读取源任务 YAML 以取得评测目标，评测过程只读当前 Run 的物理状态。

默认示例连接运行机自己的原生库：

```yaml
project: native.project.yaml
asset_library: ../cache/assets-library
```

`cache/assets-library/` 对应权威 OSS 根 `s3://jdcloud-embody-data/assets/benchmark-assets/data/` 下的逻辑路径，由云端已有 OSS 挂载、标准资产库或资产同步服务提供；保持 USD 相对引用。它不是开发机目录，也不需要从交付方机器复制缓存。普通 Core 项目可以继续使用运行环境已有的 registry；本例的 `native-assets.index.yaml` 声明了 Move Box 与三相机的7项原始组件身份及 SHA，不修改组件。合法相机通配 `'*'` variant 由 Core 选择。

示例路径基准为：batch 相对 `configs/`；Core project 的根是项目配置所在目录的上一级，即 `worker/`；registry manifest 相对索引所在目录。`native.project.yaml` 启用已安装组件，信任 `cache/assets-library/`，Core 缓存为 `cache/fastsim/`。运行机自己调整库挂载位置时，同步调整这几个正常 Core 配置。

已有 OSS-backed FastSim 数据服务时，用其真实地址和库 ID 替换默认本机库设置：`data_service` 填 HTTP(S) 元数据服务地址，`asset_library` 填该服务已发布的库 ID，此模式由服务返回 snapshot 内的 `project.yaml`，无需本机 `project`。服务地址和库身份是部署环境配置，不能用 OSS bucket URI 代替。

原生数据服务模式使用 Core 现成的作用域绑定、snapshot、OSS下载校验及缓存。Mission 先生成移除专家控制图的中间模型 Run，由 Core 绑定实际运行引用并返回原生项目和库快照；Mission 使用同一项目读取原任务的机器人语义和评分目标。每条启动前，Mission 加入只读评测 observer，写出固定的 `episode-NNN/model-evaluation.yaml` 并交 Core 预编译。最终 CLI 使用该固定文件和同一项目，不再次传资产库参数，保证配置来源和 plan 身份一致。绑定来源和库版本保存在 `admission/native-binding.json`，不保存服务令牌。服务运营与库登记方法见仓库示例 README 和官方 FastSim-Assets 文档。

生产 YAML 同时描述场景、任务目标和生产数据时使用的专家控制步骤。模型评测使用同一份任务题目，让模型实际执行，按以下顺序运行：

1. 完整保存原 YAML，保留原任务图与抓取/放置/导航的目标和语义。
2. Mission 生成中间模型 Run：保留场景、机器人、物体和初始位置，移除专家自动控制图并接入模型服务。Core 随后绑定真实运行需要的资产。被移除的专家控制器专用规划/IK文件不进入本次模型运行依赖；模型自己的动作转换/IK输入仍保留。
3. Mission 根据原 YAML 目标、同一 Core 项目的机器人语义、Mission 默认指标及批次 `scoring` 阈值覆盖编译评分规格，在每条启动前加入只读 observer，写出固定的 `episode-NNN/model-evaluation.yaml`。Core 预编译后，真实 `fastsim run` 启动同一文件和同一项目。
4. 模型接收实时观测并输出动作，FastSim 推进物理执行；Mission 只读同一 Run 的物理状态判分，Record 保存实际执行证据。

源 YAML 的 URI/SHA 是任务输入身份；权重及模型 URDF/IK清单是模型服务输入。对这些明确文件的下载和完整性核验保留，不承担仿真场景资产检查。原生产 YAML 不会被覆盖，也不会把专家轨迹当作模型输出。

## 6. 从 OSS 准备权重与模型资产

模型检查点根：

```text
s3://jdcloud-embody-data/users/wangchenshuo/checkpoints/move-box-20261013-local-eval-20261014/pi05/move-box-20261013-v32-pi05-50k-2node-b128/25000/
```

`model.safetensors` 为 6,723,790,632 字节，SHA256 为 `33898028ff77a003f1640b7e04f2431a2f3d3f55c9339cee3de115372041d82a`。必须同时获取配套配置和归一化文件，不能只下载 safetensors。

Mission 需要 Python≥3.11，以下下载工具明确在 **sim Python3.12** 中运行：

```bash
"$SIM_PY" -m fastsim_plugin_mission.evaluation.model_inputs download "$WORKER_ROOT/configs/checkpoint-files.json" --output "$WORKER_ROOT/cache/checkpoint/25000" --endpoint https://s3.cn-north-1.jdcloud-oss.com
"$SIM_PY" -m fastsim_plugin_mission.evaluation.model_inputs download "$WORKER_ROOT/configs/model-assets.json" --output "$WORKER_ROOT/cache/model-assets" --endpoint https://s3.cn-north-1.jdcloud-oss.com
"$SIM_PY" -m fastsim_plugin_mission.evaluation.model_inputs serving-view "$WORKER_ROOT/cache/checkpoint/25000" --output "$WORKER_ROOT/cache/checkpoint-serving/25000"
```

可为 download 显式增加 `--credentials-file` 指向运行机受控文件。缓存命中仍核验 SHA；大文件通过有界并行下载完成后校验再发布。

`serving-view` 保留原始检查点，在本 worker 新目录中链接权重，只移除派生 `train_config.json` 的训练加载器选择 `dataset_class`；归一化路由、数据集身份和模型配置保留，原始/派生 SHA 写入 `serving-view-audit.json`。该视图不是来自开发机的软链接包。

## 7. 准备官方 tokenizer 缓存

Tokenizer 尚无已发布 OSS URI。本例从官方 Hugging Face 的固定提交获取，不复制开发机 HF 缓存。`google/paligemma-3b-pt-224` 的访问授权由运行机自己的 HF 账号提供；在受控环境设置 `HF_TOKEN`，或使用标准 Hugging Face 登录，不能把 token 写进文档。

```bash
export HF_HOME="$WORKER_ROOT/cache/hf"
# 首次准备时保证允许联网，并已安全提供所需 HF 授权。
unset HF_HUB_OFFLINE
"$MODEL_PY" - <<'PY'
import os
from pathlib import Path
from huggingface_hub import snapshot_download
resources = [
    ('google/paligemma-3b-pt-224', '35e4f46485b4d07967e7e9935bc3786aad50687c'),
    ('physical-intelligence/fast', 'ec4d7aa71691cac0b8bed6942be45684db2110f4'),
]
for repo, revision in resources:
    snapshot_download(repo_id=repo, revision=revision,
                      allow_patterns=['*.json', '*.model', '*.txt', '*.py', '*.jinja'],
                      token=os.environ.get('HF_TOKEN'))
    ref = Path(os.environ['HF_HOME']) / 'hub' / ('models--' + repo.replace('/', '--')) / 'refs' / 'main'
    ref.parent.mkdir(parents=True, exist_ok=True)
    ref.write_text(revision)
PY
export HF_HUB_OFFLINE=1
```

此处 `refs/main` 是本 worker 的固定缓存指针，使 stock loader 默认 main 也解析为指定 snapshot。后续服务使用同一 `HF_HOME` 且离线；已有同版本云缓存可复用。FAST 包含官方 processor Python 代码，需纳入组织对该固定版本的正常依赖管理。

## 8. 启动真实模型和标准 SDK 服务

启动链路为：仿真实时 RGB/关节 → SDK Observation → SDK 后端 → RPL/OpenTau 权重 → SDK Actions → 仿真物理执行 → Mission 只读物理评分。

在模型终端启动 Python3.10 权重进程：

```bash
export HF_HOME="$WORKER_ROOT/cache/hf"
export HF_HUB_OFFLINE=1
"$MODEL_PY" -u "$WORKER_ROOT/repos/robot-policy-lab/integrations/fastsim_opentau/server.py" --checkpoint "$WORKER_ROOT/cache/checkpoint-serving/25000" --host 127.0.0.1 --port 50315 > "$WORKER_ROOT/services/checkpoint.log" 2>&1
```

在另一终端重新设置 `WORKER_ROOT` / `SIM_PY` 及第3节运行环境，启动 Python3.12 SDK 服务：

```bash
export FASTSIM_EVALUATION_MODEL_CONFIG="$WORKER_ROOT/configs/model-service.yaml"
"$WORKER_ROOT/envs/sim/bin/fastsim-model" serve fastsim_plugin_mission.evaluation.model_service:infer --reset fastsim_plugin_mission.evaluation.model_service:reset --host 127.0.0.1 --port 9035 --name pi05-move-box-step25000 --model-version step25000 --request-timeout 180 --session-timeout 3600 > "$WORKER_ROOT/services/sdk.log" 2>&1
```

50315 是此权重的内部模型服务；9035 是仿真连接的标准 `fastsim-model serve` 地址。它不会根据任意 checkpoint URI 自动推断模型结构；`--model-version` 也只是服务身份。本例选择 `evaluation.model_backends.rpl_hybrid:create_backend`；其他模型可替换后端，直接实现 SDK callable 时无需 RPL。

同机示例无需改地址。跨机时 SDK 用 `--host 0.0.0.0`，并把 `model-deployment.yaml` 中 `transport.config.endpoint` 改成可达地址、更新 deployment SHA；原生权重与 SDK 同机时 50315 可保留 loopback。新 Run 的 reset 清理模型历史，不要让第二个客户端共享同一有状态会话。

本例输入为实时三路 RGB、实测关节经 FK 构造的23维状态和文本指令。每次真正权重前向生成 `50×24`，执行前32行，每行2个60Hz帧。本例每次 SDK 请求消费一行预测，返回左右各 `2×8` 的 joint.position 轨道（7关节弧度+夹爪米制值）；连续32次 SDK 请求消费前32行后，下一次才重新调用权重预测50行。请求成功只说明动作正常返回，任务成功由 Mission 的物理判据确定。

这段逻辑分别位于 Model 包的 `paused_plugin.py::_run_sequential`（暂停、观测、SDK请求和执行），Mission 的 `evaluation/model_service.py::infer`（标准 serve 入口）和 `evaluation/model_backends/rpl_hybrid.py::infer`（真实模型调用、解码、IK和 ActionBatch）。

## 9. 运行20条模型评测

本例必须安装并选择 `model-paused@0.1.0`、`configured-sdk@0.1.2`、`sdk-websocket@0.1.0`、`mission-evaluation@0.1.29`。配置已包含这些身份和三相机挂载，不用手工填写编译 lock。

在仿真终端执行：

```bash
export PATH="$WORKER_ROOT/envs/sim/bin:$PATH"
"$WORKER_ROOT/envs/sim/bin/fastsim-mission-evaluate" analyze "$WORKER_ROOT/configs/20batch.yaml" --output "$WORKER_ROOT/results/preflight-move-box-20" --compile-runtime
"$WORKER_ROOT/envs/sim/bin/fastsim-mission-evaluate" run "$WORKER_ROOT/configs/20batch.yaml"
```

analyze 读取任务输入、解析原子并调用 Core 编译，不调用模型或启动 GPU 仿真。Core 对所选项目和原生库执行自己的资产解析与检查；没有 Mission 的 prepare-assets 步骤。正式 run 对全部20条重新推理，每条自动调用标准 CLI：

```text
python -m fastsim run EPISODE/model-evaluation.yaml --project NATIVE_PROJECT --timeout 600 --output-root EPISODE/recordings --backend-output quiet --json
```

该命令使用已由 Core 完成原生绑定并预编译的固定文件，因此不再添加 `--asset-library` 或 `--data-service`。库来源、snapshot/version 及项目 SHA 保存在 `admission/native-binding.json`；预编译、实际 CLI 和 observer 必须具有相同 plan digest。

`--timeout` 是生命周期操作预算；`fastsim run --duration` 是墙钟预算，不能用 `--duration 300` 表示5分钟仿真。实际 argv/退出码保存在每条 `cli-invocation.json`。

批次输出 `LIVE_DASHBOARD`，实时页面为 `http://127.0.0.1:8776/`，包括三相机、当前原子状态/实际指标、结算数量、累计分数和成功率。页面约0.5秒拉取状态；跨主机通过受控端口转发访问，浏览器的127.0.0.1指向浏览器所在机器。

另开终端提供完整历史入口：

```bash
"$WORKER_ROOT/envs/sim/bin/fastsim-mission-evaluate" serve-results "$WORKER_ROOT/results" --host 0.0.0.0 --port 8777
```

## 10. 任务分解、评分和结束规则

源 YAML 中导航、抓取、放置等具有物理验收目标的任务成为评分原子；生产辅助的位姿/关节调整、规划/物理附件及重复开爪不单独计项。歧义或不支持动作明确报出，不能静默猜测。数量由每条 spec 决定，当前 Move Box 为左右抓取/放置共4项。

| 原子 | 当前默认判据；每条实际 spec 为准 |
| --- | --- |
| 抓取（历史冻结规格） | 检测物体随夹爪运动；触发运动5mm、过渡1s；相对位移变化≤10mm、相对转角变化≤5°、持续0.75s；当前规则见上文0.1.32入口 |
| 放置（历史冻结规格） | `position_only/1`：目标位置≤10cm、开爪误差≤0.005m，稳定释放0.1s；≤5/≤8/≤10cm对应100/80/60分，超过10cm为0分；当前规则已取消开爪和稳定等待，见0.1.32入口 |
| 导航 | 真实底盘与源 YAML 目标的 XY 欧氏距离 ≤0.50 m，通常连续满足 0.10 秒。航向误差仅供诊断。 |

单条总分为全部声明原子的分数算术平均；单条成功要求全部原子达标且没有控制执行失败。成功状态、完成时间和分数锁存。每个原子独立累计均分、成功率、成功数/有效分母、未知及待评；批次统计随每条结算更新。

**全部原子在截止前完成时立即正常收尾**，无需继续等300秒。observer 同次采样请求公开 completion，最终引擎核对非空完整原子集及其完成时间。单条评分窗口为 `min(duration_s,300)` 仿真秒，300秒这一帧有效，超过截止不再记分。模型等待期间原生暂停，不消耗仿真时钟。

截止仍未完成则整条失败；控制器明确的 IK/执行失败也计失败。已完成原子的分数/成功保留，未完成项保留合法部分分，无分计0。例如四项前三项100、最后执行失败0，单条75分且整条失败，前三项仍计原子成功。

资产/模型请求/系统或证据异常保持未知，不能伪装成模型0分；缺失证据或非授权早退也不能视作成功。生命周期异步收尾可能多推进少量帧，`run-result.json` 保留实际时间、评分截止及 overshoot，不改写真实仿真时间。

## 11. 原生暂停与 Record

独立 Host 通过 Core 公开 `physics.pause` 获取按 Run/generation 管理的租约，观测对齐→观测→模型调用/解码→提交期间冻结物理，执行拥有的动作块后在原生边界重新停下。低频相机需要时显式对齐推进，计入真实仿真时间；不把它混作推理漂移。结束、失败、取消、reset 撤销自己租约，不恢复人工暂停。

Record 接口不改。它录制生命周期、真实控制、render state 和公开 `plugin.events`，不是评分器或网页/MP4服务器。

| 数据 | 产生与保存方式 |
| --- | --- |
| 真实命令、生命周期、渲染状态 | Core/Host → Record → FSR |
| spec、物理快照和实时评分 | Mission `event.publish` → `evaluation.started/sample` → Record FSR |
| 暂停/推理时钟证据 | Host `model.inference.pause` → Record FSR |
| 封存后最终评分、统计、CSV | Mission finalize/batch → 同批次 sidecar |
| 三相机JPEG、PNG/HTML、MP4 | Mission 公共观测采集和媒体导出 → 同批次目录 |

同次 `before_inference` 与 `after_inference` 的 Run、generation、tick、sim_time 应完全相同。暂停时页面停在同一帧正常；原子分数只由同 Run 物理证据决定。

示例 Record `cameras: {}` / `observations.mode: none` 不重复保存原生 RGB 流；JPEG/视频由 Mission 采集。需要 FSR 原生相机回放可配置原有 Record 相机流。本套完整结果是 FSR 加 sidecar/媒体的同批目录；最终封存后不向 FSR 追加最终报告。`record-evaluation-audit.json` 核对评测事件与实时事实、Run ID、plan digest 一致。

## 12. 全部结果位置

正式20条统一位于 `results/move-box-20/`；模型服务证据位于 `services/`，两类文件通过 Run ID 关联。

| 相对批次目录的路径 | 内容 |
| --- | --- |
| `manifest.json` | 输入URI/SHA、顺序、spec、模型和评测源码身份 |
| `summary.json`、`official/NNN.json` | 批次统计和正式单条入账结果 |
| `episodes.csv` | 单条总分/成功、有效性、执行失败/超时 |
| `atomic-results.csv`、`atomic-summary.csv` | 逐条原子分数/状态、累计均分/成功率/分母；完整物理指标见 scoring-final.json |
| `report.md`、`summary.png` | 可读报告与简版图片 |
| `dashboard.png/html`、`dashboard-image.json` | 与实时面板相同模板的最终完整截图/离线页面/审计 |
| `episode-NNN/admission/` | 原始 source.yaml、解析 spec/依据、episode配置、Core 原生库绑定身份 |
| `episode-NNN/model-evaluation.yaml` | 实际传给标准 CLI 的派生 Run |
| `episode-NNN/cli-input.json`、`cli-invocation.json` | 计划身份、启动命令、退出码和时间 |
| `episode-NNN/evaluation-lifecycle.json` | 同 Run completion 请求、receipt、终态 |
| `episode-NNN/run-result.raw.json`、`run-result.json` | CLI原始结果和规范化执行结论/真实时间 |
| `episode-NNN/runtime.cli.stdout.log`、`runtime.cli.stderr.log` | 原始CLI运行输出 |
| `episode-NNN/scoring-live.json`、`scoring-final.json` | 逐原子物理指标和总分 |
| `episode-NNN/state-snapshots.jsonl`、`scene-catalog.json` | 同 Run 状态和实体索引 |
| `episode-NNN/evaluation-events.jsonl`、`record-evaluation-audit.json` | 发布事实及FSR一致性 |
| `episode-NNN/rgb/`、`rgb-timestamps.jsonl` | 三相机帧与仿真时钟身份 |
| `episode-NNN/recordings/**/*.fsr` | 原有 Record 封存轨迹与事件 |
| `episode-NNN/dashboard.png/html`、`evaluation.mp4` | 单条最终页面和执行全程视频 |
| `all-episodes.mp4`、`video-delivery.json` | 全批合并视频、覆盖信息和完整解码校验 |
| `artifact-manifest.json` | 交付文件字节数与SHA |

`services/checkpoint.log` 是权重服务日志，`services/sdk.log` 是 SDK 日志；`services/sdk-audit/requests.jsonl` 保存模型输入身份、action chunk、IK/控制行和错误。`services/sdk-audit/initial-inputs/<run_id>/camera-{0,1,2}.png` 是实际模型输入图。服务健康、action输出、IK检查均不等于任务成功，任务指标以批次正式结果为准。

## 13. 历史查看、恢复与导出

```bash
"$WORKER_ROOT/envs/sim/bin/fastsim-mission-evaluate" serve "$WORKER_ROOT/results/move-box-20" --host 0.0.0.0 --port 8776
"$WORKER_ROOT/envs/sim/bin/fastsim-mission-evaluate" rebuild-exports "$WORKER_ROOT/results/move-box-20"
"$WORKER_ROOT/envs/sim/bin/fastsim-mission-evaluate" run "$WORKER_ROOT/configs/20batch.yaml" --resume
```

恢复要求相同配置、源码指纹及入账状态。改变模型、规则或输入时使用新的批次目录，并全部重新评测；不按结果挑选重试。视频按实际仿真时间编码，不补造失败后的轨迹。

如需将完整结果存储到指定 OSS，可显式执行：

```bash
"$WORKER_ROOT/envs/sim/bin/fastsim-mission-evaluate" upload-results "$WORKER_ROOT/results/move-box-20" --destination s3://YOUR_BUCKET/evaluation-results/move-box-20/ --endpoint https://s3.cn-north-1.jdcloud-oss.com
```

评测本身不自动上传或推送代码。

## 14. 更换任务或模型

更换任务时替换 source YAML 列表，并选择包含该任务资源的正常 Core 项目或原生资产库，复用任务解析、物理评分、Record 与展示链路。原子数量不固定，导航/抓取/放置按实际 YAML 和 spec 处理。场景机器人或相机变化时同步更新部署的通道、挂载和控制资源。

更换模型时替换 SDK callable 或 `backend: module:factory`，明确训练一致的图像、状态、单位、动作维度和执行频率；同时记录权重 URI/SHA。当前50行预测/32行消费、23维状态、双臂IK属于此 Move Box 模型契约，不作为所有任务的硬编码。评分只读物理状态，模型后端不决定成功率。

## 15. 本轮验收与发布登记

本轮按单条验收范围完成一条真实 Move Box 权重推理，使用本说明固定的 Mission 0.1.29 和 configured-sdk 0.1.2。FastSim 原生加载资产，标准 `fastsim run` 正常关闭，预编译、实际 CLI 与 observer 的 plan 身份严格一致；评分依据为同 Run 物理状态。全部任务达标后自动退出，未启动第二条。

| 源 YAML 布局 | Run ID | 原子分数 | 总分 | 整条成功 | 仿真时间 |
| --- | --- | --- | --- | --- | --- |
| layout_00 | `af0b012d08fe47a8aaa5bccd359b711a` | 100 / 100 / 100 / 80 | 95 | 是 | 33.3667 s |

本次验收均分95，成功率1/1=100%，未知、控制失败与超时均为0。成功不要求每项都满分：右侧放置80分且实际判据达标，因此整条成功。此处是单条功能验收结果，不代表20条批次统计；示例20条命令会在接收方运行机全部重新推理。

本轮结果目录为 `results/move-box-native-assets-1-run006/`，保存 `scoring-final.json`、Record FSR、CSV、三视角截图和全程MP4；最终截图为 `dashboard.png`，合并视频为 `all-episodes.mp4`，完整解码通过。原始生产 YAML 完整保留，每条最终评分规则保存于评测 spec；仿真资产解析、组件选择和存在性检查由 Core 完成，Mission 自有的仿真资产准备模块和命令已移除。Record与普通Model插件原执行文件未修改。

交付检出版本固定为 FastSim `b7e9da8a1736610bf76284a1878cc6226405c0b7` 和 Plugins `ab2de54c9155bab2a6f9c5adb06a3cb613e78f83`，均可从各仓库 main 获取。Plugins 完整发布版本包含已验收的功能源码及配套说明。独立验收审计位于 `validation/final-native-assets-single-acceptance.json`。这些是交付方验收证据，不是接收方启动时要引用的开发机资源。接收方按本说明运行20条后，在自己的 `results/move-box-20/` 得到同样结构的完整结果。
