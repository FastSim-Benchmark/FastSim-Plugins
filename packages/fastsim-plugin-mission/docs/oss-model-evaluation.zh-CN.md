# OSS 生产场景的模型评测使用说明

Mission evaluation 从生产 YAML 解析评测任务，在云端工作节点从 OSS 准备同版资产，通过配置的模型宿主执行推理，并读取仿真实际状态进行评分。任务拆解、资源准备、评分、统计和导出均由代码执行，不调用语言模型解释 YAML。

## 从输入到结果的运行链路

1. 输入生产 `run.yaml` 的 OSS URI 和 SHA256，以及待评测模型的部署配置。
2. Mission 从配置的 OSS 资产根目录读取对应组件、机器人、场景、物体和相机资源，校验内容后准备到云工作节点缓存。
3. 读取源 YAML 的动作语义，生成导航、抓取、放置等原子任务与物理判定目标。任务数量由每条 YAML 决定。
4. 仿真器产生真实 RGB、关节状态和运行时标识；Model Host 按配置通过 FastSim Model SDK 将观测发给模型服务。
5. 模型服务加载 checkpoint、完成预处理与真实推理，将动作转换成 SDK `Actions` / `ActionBatch`。Model Host 将动作交给所绑定的机器人控制资源执行。
6. Mission 读取仿真实际物理状态，实时评分、累计成功率，并更新相机画面。Record 录制运行证据。
7. 在统一结果目录保存 JSON、CSV、FSR、图片、HTML 和视频；结果服务读取同一目录提供在线与历史展示。

~~~mermaid
flowchart LR
    O[OSS 生产 YAML 与资产] --> A[资产准备与任务解析]
    A --> S[FastSim / UniRoboSim / Isaac]
    S -->|RGB 与机器人状态| H[Model Host / SDK]
    H --> M[真实模型推理服务]
    M -->|Actions / ActionBatch| H
    H -->|控制动作| S
    S --> E[Mission 物理评测]
    E --> R[Record 证据与统一结果目录]
    E --> V[实时页面与视频导出]
~~~

评测运行模式使用 `evaluation_mode: model_inference`。模型的观测、动作和实际执行来自当前仿真 Run，源生产动作图用于定义评测目标。

## 版本与安装

下面的源码基线与运行依赖分别用于代码对齐和部署环境复现。Mission 发行版本为 **0.1.26**；部署时将安装的 FastSim-Plugins 实际 commit 写入批次 `software_versions`。版本配置样例见 [evaluation-versions.example.yaml](../examples/cloud/evaluation-versions.example.yaml)。

### 源码对齐基线

| 仓库 | 对齐 commit | 用途 |
| --- | --- | --- |
| [FastSim](https://github.com/FastSim-Benchmark/FastSim) | `0d6aaa3f2c64660ad74c0963f42b9c403190015d` | Core 主线基线 |
| [FastSim-Plugins](https://github.com/FastSim-Benchmark/FastSim-Plugins) | `33ad91122333e0276c81d8bd9ddffe0c97ee3efc` + 本版 Mission 0.1.26 | 插件主线基线及本次评测发布 |
| [FastSim-Model](https://github.com/FastSim-Benchmark/FastSim-Model) | `95359194e99a0286891701f20b947b02504d5d8d` | SDK / bridge 主线基线 |
| [UniRoboSim](https://github.com/GitHofee/UniRoboSim) | `ad816b410ce3dabdf8c4585712436bf77f00defd` | 机器人与场景抽象 |
| [UniRoboSim-isaaclab](https://github.com/GitHofee/UniRoboSim-isaaclab) | `6e8ddd88714deaa5935d17d9e9be14cc070b48bd` | Isaac 仿真后端 |
| [robot-policy-lab](https://github.com/duudual/robot-policy-lab) | `652590aa461a06704b994904f9b10ba10031f883` | policy 与执行配置基线 |
| [FastSim-Kinematics](https://github.com/FastSim-Benchmark/FastSim-Kinematics) | `1b49e5bbb9051377296dd29d2dea3784ac531754` | 运动学 Provider |
| [FastSim-WholeBodyQP](https://github.com/FastSim-Benchmark/FastSim-WholeBodyQP) | `1072381117be76af2994b8a5d91f08a0d1e38c03` | Whole-body QP |
| [cuRobo 项目 fork](https://github.com/FastSim-Benchmark/curobo) | `f7d2df102d34011879b7df500a91772fb71c20f6` | 规划与 IK |
| [OpenTau](https://github.com/TensorAuto/OpenTau) | `64544b98711534f14c1ba714672e0c490e589063` | 本例 π0.5 checkpoint 推理 |

### 仿真与冻结推理运行组合

| 组件 | 运行版本 / 能力 |
| --- | --- |
| 仿真 Python | 3.12；Mission 支持 3.11–3.12 |
| FastSim Core | 0.1.0a54，冻结推理构建提供 `physics.hold@1` |
| Mission | 0.1.26 |
| Model Host | 0.2.11，支持 configured channels 与 `pause_simulation_during_inference` |
| Record / Replay / Recording Format | 0.3.22 / 0.2.25 / 0.3.6 |
| FastSim Model SDK / bridge | 0.1.0 / 0.1.0 |
| UniRoboSim / Isaac 后端 | 0.10.11 / 0.10.28 |
| Isaac Sim | 6.0.1.0 |
| cuRobo | 项目 fork 0.8.0.post1.dev67 |
| Kinematics / WholeBodyQP | 0.1.3 / 0.2.1 |
| 本例仿真 PyTorch | 2.11.0+cu128 |
| 本例 OpenTau 模型进程 Python | 3.10，使用模型侧独立环境 |

冻结推理组合按配套运行镜像或构建包部署，其构建追溯标识为：Core `84d68b3401ce84dec896bb743b405008b07a0294`、Model Host 所在 Plugins 构建 `c2414f9a4aa7fb36785c81bb84748c08dfa59d0c`、SDK 构建 `50c1e351dd97e56c19343d3857d6e2598b998ea5`、RPL serving 构建 `5a7487d746002af2a4f8c6e35e585432f475e471`。这些标识用于核对配套运行镜像/构建包的来源；GitHub 检出基线使用上表。这次 main 发布范围为 Mission，其他组件按部署镜像提供的配套运行版本安装。

在具备上述原生仿真与模型运行依赖的云端工作节点中安装本仓库 Mission：

~~~bash
git clone --branch main https://github.com/FastSim-Benchmark/FastSim-Plugins.git
cd FastSim-Plugins
python -m pip install './packages/fastsim-plugin-mission[evaluation-oss,evaluation-dashboard,evaluation-video]'
python -m playwright install chromium
git rev-parse HEAD
~~~

`ffmpeg` / `ffprobe` 用于视频导出，`pxr` 使用仿真环境提供的 USD Python 库。模型进程与仿真进程可位于不同容器或服务器，通过配置的模型服务地址连接。

## 模型推理输入与动作接口

### 模型接收的输入

模型函数签名为 `infer(observation)`。`observation` 是 FastSim Model SDK 的 `Observation`，其中包含：

| 字段 | 内容 |
| --- | --- |
| `channels` | 命名观测通道到 `Channel` 的映射 |
| `channels[name].value` | 实际 RGB、关节状态等数值；RGB 通常为 `uint8[H,W,3]` |
| `shape / dtype / unit / frame` | 通道的形状、类型、单位与坐标系 |
| `instruction` | 本次部署配置的任务指令 |
| `run_id / generation / observation_id` | 当前运行、轮次和观测标识 |
| `sim_tick / sim_time_s / sequence` | 物理 tick、仿真时间与观测序号 |

以下名称来自 G2 三相机部署样例；其他机器人按其实际通道配置：

~~~python
head_rgb = observation.channels["sensors.head.camera.rgb"].value
left_rgb = observation.channels["sensors.left_hand.camera.rgb"].value
right_rgb = observation.channels["sensors.right_hand.camera.rgb"].value
left_joint_1 = observation.channels[
    "robot.joint_position.idx21_arm_l_joint1"
].value
instruction = observation.instruction
~~~

`model_plugin.config.policy.config.required_channels` 声明传入模型的通道，`model_plugin.config.observations.channels` 授权 Model Host 读取这些通道。相机定义位于 `sensor_definitions` 或源 `scenario.scene.sensors`；采样率位于 `runtime_overrides.sensor_hz`。

模型服务负责按 checkpoint 的训练约定组合关节状态、裁剪/缩放图像、执行归一化、调用 policy，并解码输出。部署时将 checkpoint、归一化配置、相机外参、关节顺序、坐标系和单位作为同一版本集合管理。

### 模型返回的动作

单个控制目标返回 SDK `Actions`，多个控制目标返回 `ActionBatch(tracks=(...))`。在模型的 infer 中调用下列封装函数，返回已生成的动作：

~~~python
from fastsim_model import Actions, ActionBatch

def inference_result(predicted_left_joint_frames, predicted_right_joint_frames):
    left_track = Actions(
        values=predicted_left_joint_frames,  # [执行帧数, 该控制组维度]
        step_duration_s=1.0 / 60.0,
        target="left",
        space="joint.position",
        units="rad",
    )
    right_track = Actions(
        values=predicted_right_joint_frames,
        step_duration_s=1.0 / 60.0,
        target="right",
        space="joint.position",
        units="rad",
    )
    return ActionBatch(tracks=(left_track, right_track))
~~~

`target` 对应部署配置 `policy.config.targets` 的名称。每个 target 将动作绑定到实际 `binding_role`、`resource_group`、`controller_id`、`command_space_id` 和 `space`。末端位姿等模型输出先由配套执行适配器按 checkpoint 约定转换成控制组可接受的动作。

`values` 是实际待执行帧；首帧时间为 0，后续帧依次为 `dt、2dt…`。模型预测的 chunk 长度和一次实际执行的帧数分别由模型执行配置和 Model Host scheduling 决定。Mission 从执行后的物理状态评分。

### 启动自己的 SDK 模型服务

先在模型环境安装 FastSim Model SDK，并在自己的 `my_policy.py` 中实现真实模型加载、`infer` 和按需的 `reset`，然后运行：

~~~bash
fastsim-model serve /opt/models/my_policy.py:infer \
  --reset /opt/models/my_policy.py:reset \
  --host 0.0.0.0 --port 9025
~~~

在 `model_deployment` 中将 `transport.config.endpoint` 配为 `http://model-service:9025`。SDK 提供 `GET /health/live`、`GET /health/ready`、`GET /api/v1/model` 与 `WS /api/v1/infer`；服务地址填写服务根地址即可。

### robot-policy-lab / π0.5 接入

此路径使用两个模型侧服务入口：

| 进程 | 输入与职责 | 本例端口 |
| --- | --- | --- |
| checkpoint 推理服务 | 加载 π0.5 权重、训练配置和归一化路由，执行 policy 推理 | 50215 |
| RPL SDK serving 适配器 | 接收仿真观测，调用 checkpoint 服务，按 RPL 执行配置解码动作并返回 SDK ActionBatch | 9025 |

先在模型 Python 环境启动配套 RPL / OpenTau 的 checkpoint 服务：

~~~bash
python "$REPOS_ROOT/robot-policy-lab/integrations/fastsim_opentau/server.py" \
  --checkpoint "$CHECKPOINT_ROOT" \
  --host 0.0.0.0 --port 50215 \
  --manifest "$MODEL_AUDIT_ROOT/checkpoint-service.json"
~~~

在安装了 `robot-policy-lab-fastsim-sdk==0.1.0` 的 serving 环境启动 SDK 适配器：

~~~bash
rpl-fastsim-hybrid --config /mnt/evaluation/config/model-service.yaml
~~~

`model-service.yaml` 可从 [move-box-model-service.template.yaml](../examples/cloud/move-box-model-service.template.yaml) 配置，字段如下：

| 字段 | 配置内容 |
| --- | --- |
| `repository_root / repository_commit` | 已安装 RPL serving 代码与实际 commit |
| `model_endpoint` | checkpoint 推理进程地址，例如 `checkpoint-service:50215` |
| `urdf / urdf_sha256` | 从本次 OSS 资产准备回执中选择的机器人 URDF 及 SHA256 |
| `ik_config_directory` | 同版机器人 IK 配置目录 |
| `inference_yaml / inference_yaml_sha256` | checkpoint 随附推理配置及 SHA256 |
| `execution_yaml / execution_yaml_sha256` | 该 checkpoint 的动作执行配置及 SHA256 |
| `host / port` | SDK 服务监听地址，跨容器使用 `0.0.0.0:9025` |
| `output_directory` | 模型调用、原始输出与执行审计目录 |

从资产准备回执的 `asset_root` 获取云端路径，再填写 URDF / IK 资源位置。完整模型部署示例见 [rpl-g2-model-deployment.example.yaml](../examples/cloud/rpl-g2-model-deployment.example.yaml)。更换机器人或模型时提供相应的观测、动作与执行部署配置，评测入口保持一致。

## 云端配置

复制 `examples/cloud/oss-assets.batch.example.yaml`，替换 OSS URI、SHA256 和工作节点目录。配置分成三个部分：

1. `asset_source`：生产资产的 OSS 逻辑根目录、工作节点缓存及连接设置。
2. `model_deployment`：模型服务提供方发布的推理接口配置，包含模型宿主、观测、相机及运行时设置。
3. `episodes`：待评测的生产 YAML URI、SHA256、任务族和仿真时间预算。

使用 `asset_source` 时，不需要预先手写本机的 `project`、`asset_root` 或 `robot_manifests`。系统根据实际选中的组件生成每条输入对应的项目索引和机器人语义清单。每个任务使用其源 YAML 选中的资产版本。

```yaml
schema: fastsim-evaluation-batch/1
evaluation_mode: model_inference
output_directory: /mnt/evaluation/results/run-001
results_root: /mnt/evaluation/results

asset_source:
  root_uri: s3://YOUR_BUCKET/benchmark-assets/data/
  cache_directory: /mnt/evaluation/cache
  connection:
    endpoint_url: https://s3.cn-north-1.jdcloud-oss.com
    region_name: cn-north-1
  require_sha256: true

model_deployment:
  uri: s3://YOUR_BUCKET/models/MODEL_RELEASE/evaluation-deployment.yaml
  sha256: REPLACE_WITH_64_CHARACTER_SHA256

episodes:
  - id: sample-001
    task_family: YOUR_TASK_FAMILY
    source_yaml:
      uri: s3://YOUR_BUCKET/production/RELEASE/run.yaml
      sha256: REPLACE_WITH_64_CHARACTER_SHA256
    duration_s: 300
```

`/mnt/evaluation` 是云端工作节点的持久卷或缓存卷，不是操作者电脑的目录。Isaac/USD 需要读取普通文件；Mission 会把 OSS 中选中的资源准备到这个节点缓存，再将路径交给仿真器。运行所需文件不依赖开发者电脑，也不会把 `s3://` 字符串直接当作本地 USD 文件路径。

`model_deployment` 的格式为：

```yaml
schema: fastsim-model-evaluation-deployment/1
model_plugin: {}        # 所选模型宿主的完整、已验证绑定配置
sensor_definitions: {}  # 源生产 YAML 未定义模型所需相机时提供
runtime_overrides: {}   # 物理频率、控制频率、传感器采样等
cameras: {}             # 展示别名到实际 RGB 通道的映射
model_provenance: {}    # 模型名称、checkpoint 指纹、坐标/单位约定等
```

上面空映射是字段说明，不是可直接运行的模型。应由模型提供方填写真实部署配置，也可以使用已经验证的批次内 `model_plugin` 等同名字段。批次和部署文件同时提供不一致的同名字段时，预检会报冲突，不覆盖其中一方。模型文件原始字节的 SHA256 会进入结果来源记录。

## 生产 YAML 与版本记录

生产输入使用 `fastsim/2`，包括原场景和 `scenario.behavior.task`：

| 内容 | 来源与用途 |
| --- | --- |
| 机器人、场景、物体、相机的组件 ID 与版本 | `scenario.scene`，用于选择精确 OSS 资源 |
| 动作图及实体引用 | `scenario.behavior.task`，用于解析任务顺序、对象和目标 |
| 导航位置/朝向候选 | 源导航动作与机器人底盘语义，形成导航物理目标 |
| 抓取对象、对应目标与松爪节点 | 源抓取/放置及辅助节点，形成抓取、放置评测项 |
| 特殊交互的明确语义 | `scenario.evaluation.semantic_tasks`，例如按键的物理实体、关节与阈值 |
| 外部目标数据 | `asset://` 引用，由准备流程从相同发布根目录读取 |

普通导航、抓取、放置的评测数量由动作语义推导。生产 YAML 的实体、目标、组件版本和资源指纹随同批次保存；模型服务、checkpoint 和结果位置配置在评测部署层。语义绑定格式见 [任务拆解说明](../src/fastsim_plugin_mission/evaluation/README.zh-CN.md)。

将实际安装版本填入 batch.yaml 的 `software_versions`，该字段原样进入批次 `manifest.json`：

~~~yaml
software_versions:
  FastSim-Plugins:
    commit: REPLACE_WITH_INSTALLED_GIT_COMMIT
    mission_version: "0.1.26"
  runtime:
    image: REPLACE_WITH_IMAGE_DIGEST
    model_host_version: "0.2.11"
    core_version: "0.1.0a54"
~~~

[evaluation-versions.example.yaml](../examples/cloud/evaluation-versions.example.yaml) 是部署对照表。运行记录使用实际安装的 commit、包版本和镜像 digest。

## OSS 凭据与权限

默认使用 boto3 标准凭据链，支持工作节点环境变量、AWS 兼容配置和云端工作负载角色。凭据不写入批次 YAML、模型部署 YAML 或代码仓库。

可选连接字段：

| 字段 | 用途 |
| --- | --- |
| `endpoint_url` | 云环境实际使用的 S3 兼容 endpoint |
| `region_name` | 区域，京东云示例为 `cn-north-1` |
| `profile` | 已挂载的标准 AWS profile |
| `credentials_file` | 显式读取一个已有 s3cmd INI 配置，使用 `[default]` 的 `access_key`、`secret_key` |
| `trust_env_proxy` | 是否使用进程代理环境，默认 false，直接访问配置的 endpoint |

`profile` 和 `credentials_file` 不能同时配置。配置文件路径可以相对批次 YAML；默认不读取开发者的说明文档或固定 HOME 文件。SDK 使用 V4 签名和 path-style 访问。

目录发现授权该资产前缀的 `ListBucket` 和资源的 `GetObject`；完整发布清单模式授权清单及所列资源的 `GetObject`。输入资产使用只读权限，结果发布前缀单独配置写入权限。

需要使用已挂载的 s3cmd 凭据文件时，配置：

~~~yaml
asset_source:
  root_uri: s3://YOUR_BUCKET/benchmark-assets/data/
  cache_directory: /mnt/evaluation/cache
  connection:
    endpoint_url: https://s3.cn-north-1.jdcloud-oss.com
    region_name: cn-north-1
    credentials_file: /run/secrets/oss.s3cfg
~~~

模型部署文件、源 YAML 和资产目录使用这组连接设置。`/run/secrets/oss.s3cfg` 由部署平台挂载，文件权限设为 600；云工作负载角色或标准环境凭据可直接使用默认凭据链。

## 两种资产发布方式

### 目录发现

`root_uri` 应指向资产发布根目录，不能只指向一批 `run.yaml`。它需要包含组件定义和实际资源，或者通过 `search_roots` 显式补充共享资产目录。

支持普通逻辑目录和生产内容寻址布局：

```text
ROOT/components/index.yaml
ROOT/models/model.usda

ROOT/.objects/NAMESPACE/SHA256/task-specializations/.../component.yaml
ROOT/.objects/NAMESPACE/SHA256/task-specializations/.../model.usda
```

系统从原生 `fastsim-registry-index/1` 或 `fastsim-component/1` 文档读取精确组件 ID、版本与资源指纹。自动发现检查 `index.yaml` 以及 `components`、`registries`、`generated` 目录中的组件文档；其他目录组织应显式提供索引：

```yaml
asset_source:
  root_uri: s3://YOUR_BUCKET/benchmark-assets/data/
  cache_directory: /mnt/evaluation/cache
  registry_indexes:
    - path: task-specializations/RELEASE/components/index.yaml
      sha256: REPLACE_WITH_64_CHARACTER_SHA256
  search_roots:
    - s3://YOUR_BUCKET/shared-assets/
```

索引必须覆盖源场景以及模型部署配置额外声明的相机组件。使用第三方模型/传输组件包时，可配置 `asset_source.component_modules: [provider_package]` 加入该已安装 Python 包的 `catalog/index.yaml`；不需要修改 Mission 代码。系统不会扫描或导入工作节点上所有无关组件包。

目录发现只列举对象元数据，随后下载选中组件及其递归依赖，不把整个资产目录下载到工作节点。默认最多列举 2,000,000 个对象、读取 10,000 份候选组件文档；较大的生产库应使用指定索引或发布清单。

### 发布清单

大规模云端任务建议由资产发布方生成清单，以免每个工作节点扫描完整目录：

```yaml
asset_source:
  root_uri: s3://YOUR_BUCKET/benchmark-assets/data/
  cache_directory: /mnt/evaluation/cache
  manifest:
    uri: s3://YOUR_BUCKET/benchmark-assets/data/releases/RELEASE/assets.json
    sha256: REPLACE_WITH_64_CHARACTER_SHA256
  registry_indexes:
    - path: components/index.yaml
      sha256: REPLACE_WITH_64_CHARACTER_SHA256
  require_sha256: true
```

`assets.json` 使用 `fastsim-asset-manifest/1`：

```json
{
  "schema": "fastsim-asset-manifest/1",
  "files": [
    {
      "path": "components/index.yaml",
      "uri": "s3://YOUR_BUCKET/benchmark-assets/data/RELEASE/components/index.yaml",
      "sha256": "REPLACE_WITH_64_CHARACTER_SHA256",
      "bytes": 1234
    }
  ]
}
```

`files` 必须完整覆盖所选组件、USD 子层/引用/载荷、纹理，以及评测目标引用的外部文件；上例只展示一条记录。`path` 是逻辑资产根目录下的原始相对路径，不能填本机绝对路径。资源 URI 必须位于配置的根目录之一。同一组件 ID/版本出现不同定义、同一未固定资源路径对应多个内容版本时，系统拒绝猜测，应发布明确的 SHA256 映射。

`require_sha256: true` 要求资源有清单指纹、组件声明指纹或内容寻址指纹。设为 false 时，未发布 SHA256 的普通目录对象使用 ETag 条件读取并记录实际 SHA256；这仅表示记录了本次所读内容，不等同于生产方发布的内容指纹。

## 准备和预检

```bash
python -m fastsim_plugin_mission.evaluation.batch_cli prepare-assets batch.yaml --output preflight
python -m fastsim_plugin_mission.evaluation.batch_cli analyze batch.yaml --output preflight --compile-runtime
```

第一步下载并校验所选资产、构建精确注册索引、读取机器人语义、解析原子任务。第二步额外使用 Core 编译模型运行配置，检查当前环境能否解析插件、组件和配置。两者都不启动模型推理或仿真。

准备过程支持：

- 组件资源的发布 SHA256 验证，以及二进制/文本 USD 的子层、引用、载荷和纹理递归准备。
- 同版资源保持原始相对目录；显式 URDF `package://` 引用使用 `package_roots` 配置映射。
- 源 YAML 保留原始字节、URI 和 SHA256。模型运行副本清空生产专家动作图，并移除专家 Mission 控制器；评分仍使用从原始 YAML 编译出的目标。
- 只在评分编译确实需要外部目标文件时准备该文件，不强制下载专家抓取候选和生产规划器配置。
- 不同源输入使用独立的逻辑目录，共享经过校验的内容缓存。重复准备不覆盖历史资产准备回执。
- `offline: true` 仅用于已经完成过准备的节点缓存；缺失或损坏时直接失败，不伪造资源。

USD 依赖扫描使用 [OpenUSD 的 ExtractExternalReferences 接口](https://openusd.org/release/api/dependencies_8h.html)，随后由 Mission 递归准备。资产内写死的绝对路径或外部网络依赖不属于可移植发布包，应由资产发布方改为相对引用或明确的资源映射。

`preflight/analysis.json` 和每条 `*-decomposition.json` 包含任务数量、来源、项目索引位置和资产准备回执。随后执行模型服务启动与批次运行，生成实际推理和物理评测结果。

## 运行模型评测与在线展示

先按模型提供方说明启动推理服务，再启动评测：

```bash
python -m fastsim_plugin_mission.evaluation.batch_cli serve-results /mnt/evaluation/results --port 8767
python -m fastsim_plugin_mission.evaluation.batch_cli run batch.yaml
```

端口 8766 展示当前批次，8767 提供持久化批次列表和历史结果。默认监听工作节点的 `127.0.0.1`；通过云服务网关代理这些端口后，用户访问云服务域名。浏览器中的操作者本机 `127.0.0.1` 不代表云工作节点。

页面每 0.5 秒读取实时评分和最新相机图。相机数量与名字由 `cameras` 决定；模型输入与展示通道需来自实际观测。每条结算后更新整条均分、成功率及每个原子任务的均分/成功率，并导出 PNG、离线 HTML 和视频。

按任务族分别评测时使用独立批次，或者使用 `split-groups` / `run-groups --field task_family`。配置中 episodes 的顺序就是执行顺序；评测器不根据成功/失败标签重排样本。

## 任务和评分

原子任务数量来自源 YAML，普通导航、抓取和放置自动识别。位姿/关节调整、规划或物理附件操作、重复开爪等待不会单独增加评分项。分支或不能唯一绑定的交互不会静默删除；按键等由普通 move 动作表达的特殊交互，需要 `scenario.evaluation.semantic_tasks` 提供明确语义，示例见原子评测说明。

| 任务 | 判定指标 | 分数 |
| --- | --- | --- |
| 导航 | XY 误差 ≤0.15 m、偏航误差 ≤0.20 rad，连续 0.10 s | 达标 100，否则最终 0 |
| 抓取 | 物体运动后，相对真实夹爪的位置变化 ≤0.003 m、转角变化 ≤1°，稳定窗口 0.75 s | 达标 100，否则最终 0 |
| 放置 | 位置 ≤0.05 m、角度 ≤0.20 rad，并验证松爪及 0.10 s 稳定释放 | 在角度/释放等条件满足时，距离 2/4/6/8/10 cm 对应 100/80/60/40/20；其他情况按最终物理证据结算 |

每条总分为全部原子分数的算术平均。已完成项锁存其达标证据和得分；整条成功要求全部原子成功，且评测执行窗口内没有控制失败或未完成超时。每条最多 300 s **仿真时间**。当前运行器不会因所有原子提前达标而立即结束，窗口内后续 IK 执行失败仍使整条失败，但保留原子得分。

控制失败计入有效失败样本；证据、资产、服务或仿真系统错误单列未知，不作为模型零分。批次成功率的分母是已判定有效样本；未知和待评数量另列。生产成功/失败标签仅用于对比，不代替物理状态判定。

## Record 与结果文件

Record 的 FSR 保存生命周期、控制提交/执行/结果、仿真 render state，以及 evaluation 通过公开事件接口发布的物理证据和过程评分。运行结束后，`record-evaluation-audit.json` 核验 Record 中重组出的评测事实与在线事实一致。

最终结算由 Mission evaluation 的 `receive_result` 保存；完整交付包含 FSR 运行证据与同一批次的结算、统计和展示文件。

示例配置没有启用 Record 的相机流和外观资源嵌入：RGB/JPEG、MP4 和页面由 evaluation 单独输出。若部署选择启用 Record 相机流，应同时提供真实 RGB、内参及外参通道，另行验证其录制吞吐；不需要改 Record 接口。

```text
RESULTS_ROOT/
  result-index.json
  BATCH/
    manifest.json
    summary.json
    report.md
    episodes.csv
    atomic-results.csv
    atomic-summary.csv
    dashboard.png
    dashboard.html
    all-episodes.mp4
    artifact-manifest.json
    episode-001/
      admission/source.yaml
      admission/episode.json
      admission/evaluation-spec.yaml
      admission/asset-preparation.json
      evaluation-result.json
      scoring-final.json
      scoring-timeline.jsonl
      state-snapshots.jsonl
      evaluation-events.jsonl
      record-evaluation-audit.json
      recordings/*.fsr
      rgb/
      rgb-timestamps.jsonl
      dashboard.png
      evaluation.mp4
```

`asset-preparation.json` 记录每个资源的 OSS URI、逻辑路径、实际/期望 SHA256、大小和所选组件定义。无需根据某台开发电脑的文件路径推断资产版本。

### 读取评分、成功率与模型审计

| 需要读取的内容 | 位置 |
| --- | --- |
| 全批次平均分、成功率、成功/失败/未知/待评数量 | `BATCH/summary.json` |
| 每个原子任务的平均分、成功率与有效分母 | `summary.json` 的 `atomic_tasks`；`atomic-summary.csv` |
| 每条总分、结论与原子分数 | `episodes.csv`、`atomic-results.csv`；`summary.json` 的 `episodes` |
| 单条最终结算与全部物理指标 | `episode-NNN/evaluation-result.json`、`scoring-final.json` |
| 单条过程评分和实际状态 | `scoring-timeline.jsonl`、`state-snapshots.jsonl` |
| 源 YAML、拆解任务与 OSS 资产来源 | `episode-NNN/admission/` |
| 过程证据与 Record 一致性核验 | `recordings/*.fsr`、`evaluation-events.jsonl`、`record-evaluation-audit.json` |
| 展示图片与离线页面 | 批次和单条目录中的 `dashboard.png`、`dashboard.html` |
| 视频 | 批次 `all-episodes.mp4`、单条 `evaluation.mp4` |
| 本次模型、软件版本和输入指纹 | `BATCH/manifest.json` |
| 全部导出文件与文件指纹 | `BATCH/artifact-manifest.json` |

`summary.json` 的 `mean_score` 为 0–100 分，`success_rate` 为 0–1，页面乘以 100 显示百分比。`valid_completed_count` 是当前已判定有效样本数；`invalid_count` 和 `pending_count` 分别记录未知与待评样本。每个原子项有自己的 `valid_completed_count`、`mean_score` 和 `success_rate`。

RPL serving 的模型审计位于 `model-service.yaml.output_directory`：`service-manifest.json` 保存生效执行配置，`requests.jsonl` 保存推理请求、原始输出、执行帧约定和相机哈希，`initial-inputs/RUN_ID/` 保存初始模型输入图片，`live/` 保存最新模型输入图。使用 `run_id` 将这些记录与评测单条目录关联。

统一接口：

- `GET /api/v1/batches`
- `GET /api/v1/batches/{batch_id}/status`
- `GET /batches/{batch_id}/`
- `GET /batches/{batch_id}/artifacts/{relative_path}`，视频支持 HTTP Range。

将完成批次发布到调用方指定的独立 OSS 结果目录：

```bash
python -m fastsim_plugin_mission.evaluation.batch_cli upload-results /mnt/evaluation/results/run-001 \
  --destination s3://YOUR_BUCKET/evaluation-results/run-001/ \
  --endpoint https://s3.cn-north-1.jdcloud-oss.com
```

结果发布使用工作节点标准凭据链，需要目标目录写入权限；只有完整批次允许发布，上传清单最后写入。输入资产准备始终只读，不会修改或删除生产 OSS 数据。

## 部署执行顺序

1. 准备版本表对应的仿真运行镜像、模型运行环境、持久卷和 OSS 凭据。
2. 配置模型部署文件与 batch.yaml；在 episodes 中写入每条生产 YAML 的 URI、SHA256 和任务族。
3. 执行 prepare-assets，读取资产准备回执，确定同版机器人与 IK 资源的云端缓存位置。
4. 执行 analyze --compile-runtime，读取拆解明细与编译后的运行配置。
5. 启动模型推理服务和配套 SDK serving 服务，检查模型 ready 状态。
6. 启动 serve-results 和 run；从当前批次页面查看相机、物理指标、原子任务和累计统计。
7. 从统一目录或结果 API 读取 JSON/CSV、PNG、HTML、FSR 和 MP4；按需执行 upload-results 发布至指定 OSS 结果前缀。
