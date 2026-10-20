# 云端模型评测入口

完整操作文档：[使用标准FastSim CLI进行模型在线评测](native-paused-model-evaluation.md)。完整配置：[Move Box 20条原生资产库示例](../examples/cloud/native-paused-move-box/README.md)。

运行链路：标准 `fastsim-model serve` 提供模型动作，标准 `fastsim run` 加载原生资产并执行，Mission从源YAML解析任务、读取真实物理状态评分，原有Record录制事实，Mission统一导出页面、图片、CSV及视频。

## 云端接入边界

| 内容 | 负责模块 |
| --- | --- |
| OSS仿真资产库注册、snapshot、下载/挂载、缓存 | 已有FastSim/FastSim-Assets原生机制 |
| project、组件/variant选择、资源可用性、仿真启动 | Core正常编译与run路径 |
| 明确源YAML的读取、导航/抓取/放置语义解析 | Mission evaluation |
| 模型输入、权重推理、动作转换 | 模型实现与标准SDK服务 |
| 原子指标、分数、成功率和5分钟仿真限时 | Mission物理评测 |
| 生命周期、真实命令、渲染状态、公开评测事件 | 原有Record |
| 完整结果目录、实时三视角、截图与MP4 | Mission结果和媒体输出 |

Mission不再提供仿真资产目录扫描/准备步骤。云端配置使用现有 `project` 和 `asset_library`；远端资产服务场景再提供实际 `data_service` 地址及库ID，不将 `s3://` 当成数据服务URL。接收方使用自己运行机的原生OSS库，不复制开发机缓存或 `.pth`。Core在模型Run准备阶段完成绑定并保存固定 `model-evaluation.yaml`；最终CLI只使用该文件和同一 `--project`，不再传资产绑定参数，原库/snapshot版本留在 `native-binding.json`，保证预编译与运行身份一致。手工首次运行未绑定Run仍可使用Core原生资产参数。

## 批次操作

准备好固定版本、模型服务和原生库后，在仿真Python环境运行：

```bash
fastsim-mission-evaluate analyze "$WORKER_ROOT/configs/20batch.yaml" --output "$WORKER_ROOT/results/preflight-move-box-20" --compile-runtime
fastsim-mission-evaluate run "$WORKER_ROOT/configs/20batch.yaml"
fastsim-mission-evaluate serve-results "$WORKER_ROOT/results" --host 0.0.0.0 --port 8777
```

`analyze`检查任务声明、评测spec及正常Core编译结果，不建立第二套仿真资产准备逻辑。没有 `prepare-assets` 命令，也不再接受 `asset_source`；此前配置应按主说明迁移到原生项目/库。

实时面板显示当前条及累计结果，结束后在同一批目录读取 `summary.json`、各CSV、`dashboard.png`、每条 `recordings/*.fsr` / `evaluation.mp4`、`all-episodes.mp4` 和文件SHA清单。已完成原子保分；全部原子达标及时正常结束；单条最多300秒仿真时间。完整指标、失败/未知区分、Record职责和恢复命令见主说明。
