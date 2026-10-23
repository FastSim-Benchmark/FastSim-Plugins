# Move Box：使用 FastSim 原生资产库评测

> 本目录为固定旧版本的历史复现实例，其模型、显式评分阈值和验证结果保留。当前 Mission 0.1.32 的5cm/30°抓取、仅位置放置及 `placement` 来源补记规则，请使用[四任务公共示例](../four-tasks/README.zh-CN.md)；历史批次不重评分。


将本目录文件复制到运行机的 `worker/configs/`，按[完整使用说明](../../../docs/native-paused-model-evaluation.md)安装固定代码和模型依赖。示例使用 OSS 上20份独立生产 YAML、真实模型输出、Mission物理评分、原有Record和实时三视角，不使用FSR中的专家动作。

## 职责

**仿真资产由 FastSim 原生资产库、项目配置和编译器处理。Mission 不列举 OSS 仿真资产、不检查依赖图、不准备 USD/纹理、不改写组件 variants。** Mission 只下载明确给定的源任务文档以解析评测目标，将资产库绑定委托给 Core，并保留 Core 返回的项目及不可变库身份。

模型权重与模型后端专用 URDF/IK 输入仍可按本目录的明确清单从 OSS 下载；这与仿真场景资产准备是不同职责。

## 运行机布局

```text
worker/
  configs/                       本目录中的配置与清单
  repos/
    FastSim/
    FastSim-Plugins/
    FastSim-Model/
    robot-policy-lab/
  cache/
    assets-library/              原生资产库：运行机自己的OSS挂载/发布库
    fastsim/                     Core资源缓存
    model-assets/                模型侧URDF/IK
    checkpoint/25000/            原始OSS权重
    checkpoint-serving/25000/    本运行机的服务视图
    hf/                          本运行机官方tokenizer缓存
  services/sdk-audit/
  results/move-box-20/
```

`cache/assets-library/` 是**接收方运行机自己从权威OSS提供的原生资产库**，不是交付前需要复制的开发机缓存。其根对应 `s3://jdcloud-embody-data/assets/benchmark-assets/data/`，保持该根下 `task-specializations/`、`robots/` 等逻辑路径及 USD 相对引用。云端已有 OSS 挂载、镜像层或标准资产同步机制均可提供此库；本示例不实现另一套资产下载器。

## 默认：原生挂载/本机库

`20batch.yaml` 使用：

```yaml
project: native.project.yaml
asset_library: ../cache/assets-library
```

`native.project.yaml` 是标准 `fastsim-project/1`，由 Core 读取。它启用安装包组件、指定本机缓存和信任根，并读取 `native-assets.index.yaml` 中7项原始组件发布声明。索引中的 manifest 和 SHA256 对应 OSS 原始组件；相机的通配 `'*'` variant 由 Core 自己选择。这里没有复制、改写或生成组件内容。

所有路径相对于各自配置的标准基准解析：batch 相对于 `configs/`；Core project 的 root 是配置文件所在目录的上一级，即 `worker/`；组件 manifest 相对于 `native-assets.index.yaml` 所在目录。调整布局时同步调整这三处声明。

批次在准备模型Run时委托Core完成原生绑定，将结果保存到固定的 `episode-NNN/model-evaluation.yaml`，再使用同一项目预编译并运行：

```bash
fastsim run EPISODE/model-evaluation.yaml --project NATIVE_PROJECT --timeout 600 --output-root EPISODE/recordings --backend-output quiet --json
```

最终文件已经由Core绑定，不再包含 `asset://`；最终CLI不再传 `--asset-library` 或 `--data-service`，避免第二次绑定产生随机副本路径而改变预编译身份。原库、服务及snapshot版本仍保存在 `admission/native-binding.json`。手工首次运行尚未绑定的普通Run时，仍可正常使用Core的 `--asset-library` / `--data-service`；这与批次中已绑定文件的最终执行阶段不同。

正式20条由Mission batch调用该原生CLI，完整命令及模型服务启动见主说明。没有 `prepare-assets` 步骤，也没有 `asset_source` 配置。

## 可选：现有 FastSim 数据服务

若运行环境已部署 OSS-backed FastSim-Assets，使用该服务实际的地址和库ID配置 `data_service` / `asset_library`，替换默认本机库设置。不能把 `s3://...` 填成 `data_service`；此字段是元数据服务的HTTP(S)地址。本文不提供未经确认的示例服务地址。

Core的原生 `create_run_binding` / `bind_assets` 负责作用域凭据、获取已发布snapshot、直连OSS下载并校验、缓存和 `asset://` 绑定。Mission读取Core提供的项目进行任务语义解析；最终运行同一固定的已绑定文件和项目，不再次传资产绑定参数，防止再次选择latest或生成新副本改变计划身份。原生库及snapshot版本保存在绑定审计中。

服务运营方需要提供：真实服务地址、可读资产库ID、受控服务凭据、已发布snapshot以及库内的有效 `project.yaml`。参考[官方FastSim-Assets](https://github.com/FastSim-Benchmark/FastSim-Assets)的 README/API 配置。现有库可按官方命令登记：

```bash
fastsim-assets --config "$NATIVE_SERVICE_CONFIG" index --library "$NATIVE_LIBRARY_ID" --source "$NATIVE_LIBRARY_ROOT"
fastsim-assets --config "$NATIVE_SERVICE_CONFIG" serve --host 0.0.0.0 --port "$NATIVE_SERVICE_PORT"
```

这是资产服务运营操作，不是 Mission 评测步骤。`index`针对已准备且明确指定的库计算SHA并发布；S3模式要求对象已存在且有可固定的VersionId。`sync-s3`只同步对象元信息，不能替代缺失SHA的snapshot发布。不能将任意OSS目录直接宣称为已发布原生库；若尚未登记，由云端运营按原生服务流程完成，不修改Mission或生产资产。

## 文件

| 文件 | 用途 |
| --- | --- |
| `20batch.yaml` | 20条源任务OSS URI/SHA、原生project/库选择、300秒仿真上限、评分与展示。 |
| `native.project.yaml` | Core原生项目、registry、信任根和缓存。 |
| `native-assets.index.yaml` | 7项原始OSS组件发布声明；实际内容由原生库提供。 |
| `model-deployment.yaml` | `model-paused@0.1.0`、SDK适配、三相机、控制目标。 |
| `model-service.yaml` | 当前权重的RPL hybrid SDK后端；50315为模型端口。 |
| `checkpoint-files.json` | 14个OSS权重/配套文件URI、字节数和SHA。 |
| `model-assets.json` | 4个模型侧URDF/IK输入的OSS URI/SHA。 |
| `move-box-20-sources.json` | 与batch一致的20条生产源文档身份。 |

SDK端口9035、在线面板8776。结果统一保存 `results/move-box-20/`，SDK调用审计保存 `services/sdk-audit/`。每条分数、原子/整条成功率、FSR、页面截图和MP4均在同批结果下；读取位置和完整操作顺序见主说明。
