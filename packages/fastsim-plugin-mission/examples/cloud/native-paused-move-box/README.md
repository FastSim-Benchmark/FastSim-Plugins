# Move Box 原生暂停评测配置示例

这组配置使用 OSS 上 20 份独立生产 YAML 初始化仿真，以真实模型输出驱动机器人，接入 Mission 评测、Record 留存和在线三视角展示。原子任务由每条源 YAML 解析；不读取 FSR 中的动作作为模型输出。

将此目录内的文件复制到运行机的 `worker/configs/`。运行机目录约定如下；`worker` 可以位于任意可写位置：

```text
worker/
  configs/
    20batch.yaml
    model-deployment.yaml
    model-service.yaml
    checkpoint-files.json
    model-assets.json
    move-box-20-sources.json
  repos/
    FastSim/
    FastSim-Plugins/
    FastSim-Model/
    robot-policy-lab/
  cache/
    scenes/
    model-assets/
    checkpoint/25000/
    checkpoint-serving/25000/
  services/sdk-audit/
  results/move-box-20/
```

`repos/` 中的代码从对应远端仓库获取，Python 环境中安装这些仓库及仿真依赖。示例配置只引用运行机自己的相对目录，不依赖开发机文件或额外运行包。

| 文件 | 用途 |
| --- | --- |
| `20batch.yaml` | 20 份 OSS 源 YAML 的 URI/SHA256、OSS 资产目录发现配置、300 秒单条仿真时限、评测规则、Record 和展示设置。 |
| `model-deployment.yaml` | 独立 `model-paused@0.1.0` 组件、SDK 适配器、动作协议、三相机和传感器频率。模型调用及解码期间保持原生物理暂停，执行已提交的动作块后再次暂停。 |
| `model-service.yaml` | `fastsim-model serve` 回调使用的模型后端配置；将 SDK 观测转换为此 Move Box 模型的输入，并把真实模型输出转换为仿真动作。 |
| `checkpoint-files.json` | OSS 模型权重及配套配置文件的完整 URI、字节数和 SHA256。 |
| `model-assets.json` | OSS 上模型运动学所需 URDF 和 IK 配置的完整 URI/SHA256。仿真场景的完整依赖由 batch 的 OSS 资产准备自动解析。 |
| `move-box-20-sources.json` | 20 条源 YAML 的可审计清单，与 batch 中的选择一致。 |

所有路径相对于配置文件所在目录解析。配置中 `127.0.0.1:50315` 是当前模型的推理服务地址，`http://127.0.0.1:9035` 是 `fastsim-model serve` 的 SDK 服务地址；服务分布到不同主机时分别修改这两个地址。在线展示端口为 `8776`，可通过运行机端口转发访问。

先用 Mission 自带的 `evaluation.model_inputs download` 按两个清单将权重下载到 `cache/checkpoint/25000/`、模型资产下载到 `cache/model-assets/`，下载过程校验字节数和 SHA256。按运行机的安全配置提供 OSS 凭据；示例不保存任何访问密钥。OSS endpoint 为 `https://s3.cn-north-1.jdcloud-oss.com`，区域为 `cn-north-1`。

使用 `evaluation.model_inputs serving-view` 从已校验权重生成 `cache/checkpoint-serving/25000/`；此视图只移除推理不需要的训练数据加载器选择字段，权重仍链接到运行机自己的已校验缓存，原始文件保留。模型服务加载此 serving 视图；SDK 后端读取原始 `cache/checkpoint/25000/inference.yaml`。

`model-service.yaml` 的 `execution_yaml` 来自运行机克隆的 `robot-policy-lab` 仓库，版本应与其固定 SHA256 一致。`20batch.yaml` 中 `software_versions` 的 `*_base` 表示这组代码适配的基础提交；完整运行还需要同时安装包含原生暂停服务、独立 Model Host 和 Mission CLI 的对应实现，不应把基础提交单独当作本组新增功能的发布版本。

运行时由 Mission batch 准备 OSS 场景资产和项目配置，再逐条调用标准 `fastsim run`。评测输出位于 `results/move-box-20/`，SDK 模型调用审计位于 `services/sdk-audit/`。每条结果、原子任务指标、整条分数与成功率、累计统计、结果页面、图片、视频，以及 Record 文件均按批次保留；具体文件说明及完整启动顺序见 Mission 配套的云端评测使用文档。
