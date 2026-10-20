# OSS 任务文档与 FastSim 原生资产接入

完整安装、模型启动、20条评测、实时展示及结果读取见[标准CLI模型在线评测](native-paused-model-evaluation.md)。可直接采用[仓库内Move Box示例](../examples/cloud/native-paused-move-box/README.md)。

Mission只处理任务语义、物理评分及结果。仿真资产的注册、检查、缓存、组件variant选择和仿真加载使用FastSim现有原生项目/资产库链路，不再由Mission重复实现。没有 `prepare-assets` 命令或 `asset_source` 配置。

## 原生本机库或OSS挂载

```yaml
schema: fastsim-evaluation-batch/1
evaluation_mode: model_inference
project: native.project.yaml
asset_library: ../cache/assets-library
output_directory: ../results/evaluation-001
results_root: ../results
# 其余model_deployment、评分、相机和episodes字段见完整示例。
```

`project` 是标准 `fastsim-project/1`；`asset_library` 是当前运行机由OSS挂载、镜像或原生同步机制提供的库根。它保持权威OSS目录的逻辑层级，不能指向开发机路径。Mission委托Core原生 `bind_assets`，保留返回的项目和不可变库身份；Core完成资源解析及检查后，结果保存为固定的 `model-evaluation.yaml`。最终 `fastsim run` 使用此文件及同一 `--project`，不再传 `--asset-library` / `--data-service`，避免二次绑定改变编译计划身份；原库和版本保留在 `native-binding.json`。

## 已部署的数据服务

已有OSS-backed FastSim-Assets时，可使用运行环境真实的 `data_service` HTTP(S)地址及 `asset_library` ID。Core原生客户端处理作用域凭据、已发布snapshot、直接存储下载和校验；源任务解析与实际运行使用同一快照，最终执行已绑定的固定文件，不再次获取latest。此处不提供未部署的服务地址。

服务运营方必须先按[官方FastSim-Assets](https://github.com/FastSim-Benchmark/FastSim-Assets)流程登记原生库、校验并发布snapshot，提供其 `project.yaml`、真实库ID和受控凭据。仅有S3桶目录不等于已经发布的原生库。OSS原始文件不由Mission改写，也不把资产注册流程放回评分接口。

## 任务与模型输入

每条 `source_yaml` 可保留 OSS `{uri, sha256}`；Mission获取该明确文档以解析任务目标，并派生模型独占控制的Run。固定SHA用于标识任务输入，不表示Mission会自行扫描或准备其仿真依赖。

模型权重、归一化文件及模型后端专用URDF/IK输入使用明确的模型资源清单；本例的 `evaluation.model_inputs` 下载工具仍用于这类模型输入。Tokenizer按主说明从官方固定revision取得。访问密钥由运行机安全配置提供，不写入YAML或仓库。

最终分数、逐原子成功率、批次统计、FSR、截图和视频位于同一 `output_directory`；原有Record接口不改，详细文件映射见主说明。

手工首次运行未绑定的普通Run时，Core原有 `--asset-library` / `--data-service` 参数仍可使用；上述省略参数仅针对批次中已由Core绑定并预编译的最终Run。
