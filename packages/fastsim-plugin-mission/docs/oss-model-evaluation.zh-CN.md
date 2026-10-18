# OSS 生产场景的模型评测使用说明

Mission evaluation 从生产 YAML 解析评测任务，在云端工作节点从 OSS 准备同版资产，通过配置的模型宿主执行推理，并读取仿真实际状态进行评分。任务拆解、资源准备、评分、统计和导出均由代码执行，不调用语言模型解释 YAML。

## 运行环境与职责

- 仿真工作节点使用 Python 3.11 或 3.12，以及相互兼容的 FastSim、UniRoboSim、Isaac 后端和 GPU 运行环境。
- Mission 提供评测、OSS 资产准备、结果目录和展示服务；模型宿主提供观测输入、推理服务和动作执行约定。
- 模型 checkpoint、归一化数据、输入相机、关节/底盘映射、坐标系、单位和执行配置必须来自该模型的部署说明。换场景不会自动把一个固定底盘的模型变成导航模型。
- Record 使用已有接口录制运行证据，不需要修改 Record 包或 FSR 格式。

安装 Mission 的 OSS、结果展示和视频依赖：

```bash
python -m pip install './packages/fastsim-plugin-mission[evaluation-oss,evaluation-dashboard,evaluation-video]'
python -m playwright install chromium
```

另外安装所选模型宿主、适配器和传输组件。视频导出需要 `ffmpeg`/`ffprobe`；USD 资源准备使用仿真环境的 `pxr`。推荐直接使用完成过版本核验的仿真镜像，而不是在普通 Python 镜像中仅安装 Mission。

**模型宿主版本是独立的运行条件。** `model-adapter://fastsim/configured-sdk` 的动态观测选择及 `pause_simulation_during_inference` 冻结推理，依赖相应的 Model Host 能力和 Core 的 `physics.hold@1` 服务。Model 插件 0.2.9 不提供这条冻结运行路径。示例 `rpl-g2-model-deployment.example.yaml` 面向具备这些能力的 0.2.11 组合，不能直接用于只有 0.2.9 的环境。系统不会通过关闭冻结或修改其他插件来隐式降级；运行前必须完成后述预检及真实推理验证。

## 云端配置

复制 `examples/cloud/oss-assets.batch.example.yaml`，替换 OSS URI、SHA256 和工作节点目录。配置分成三个部分：

1. `asset_source`：生产资产的 OSS 逻辑根目录、工作节点缓存及连接设置。
2. `model_deployment`：模型服务提供方发布的推理接口配置，包含模型宿主、观测、相机及运行时设置。
3. `episodes`：待评测的生产 YAML URI、SHA256、任务族和仿真时间预算。

使用 `asset_source` 时，不需要预先手写本机的 `project`、`asset_root` 或 `robot_manifests`。系统根据实际选中的组件生成每条输入对应的项目索引和机器人语义清单。不能再把一个任务的组件索引交给另一版生产资产使用。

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

目录发现需要该资产前缀的 `ListBucket` 和资源的 `GetObject`。使用完整发布清单时不需要列举目录，只需要读取清单和其中的资源。`403 AccessDenied` 会保留为准备错误，不会被解释成模型任务失败；检查实际凭据、endpoint 和对象权限后再运行。错误报告不包含密钥。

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

系统从原生 `fastsim-registry-index/1` 或 `fastsim-component/1` 文档读取组件，不会根据场景名称生成一个“差不多”的机器人或物体。自动发现检查 `index.yaml` 以及 `components`、`registries`、`generated` 目录中的组件文档；其他目录组织应显式提供索引：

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

`preflight/analysis.json` 和每条 `*-decomposition.json` 包含任务数量、来源、项目索引位置和资产准备回执。**预检通过不等同于模型能完成任务**；还必须执行仿真和真实推理验证。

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

最终控制失败/超时结算发生在 FSR 封口后，由 Mission evaluation 的 `receive_result` 保存。不能只交付一个 FSR 就认为交付了全部评分和展示结果。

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

## 验收要求

部署验收至少包含：源 SHA256 和任务拆解、完整资源准备、当前版本的运行配置编译、实际仿真启动、真实模型输入输出与动作执行、物理评分、Record 审计、实时相机更新、图片/视频导出及结果入口读取。

缓存测试、S3 测试替身、FSR 回放或假推理均不能代替实时 OSS 读取和真实模型推理验收。资产准备错误应先修复发布或权限；模型执行错误应按模型配置和控制证据排查；评分错误则根据保存的物理证据和指标配置定位。
