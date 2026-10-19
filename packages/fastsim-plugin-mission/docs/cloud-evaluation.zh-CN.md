# 云端模型评测入口

完整部署步骤、模型观测与动作约定、OSS 资产读取、版本配置、在线展示及结果路径见 [OSS 生产场景的模型评测使用说明](oss-model-evaluation.zh-CN.md)。

按以下顺序准备：

1. 使用说明中的版本表准备仿真环境与模型服务环境，记录实际安装 commit 和运行包版本。
2. 复制 [OSS 批次配置](../examples/cloud/oss-assets.batch.example.yaml)，填写资产根目录、模型部署文件及有序的生产 YAML 清单。
3. 按 [模型部署样例](../examples/cloud/rpl-g2-model-deployment.example.yaml) 配置真实观测、相机、动作目标、模型 endpoint 和执行设置。
4. 执行资产准备与运行配置预检，启动模型服务，再启动批次与统一结果服务。

~~~bash
python -m fastsim_plugin_mission.evaluation.batch_cli prepare-assets batch.yaml --output preflight
python -m fastsim_plugin_mission.evaluation.batch_cli analyze batch.yaml --output preflight --compile-runtime
python -m fastsim_plugin_mission.evaluation.batch_cli serve-results /mnt/evaluation/results --port 8767
python -m fastsim_plugin_mission.evaluation.batch_cli run batch.yaml
~~~

任务解析与物理评分由 Mission evaluation 代码执行。Record 使用现有接口录制证据；最终结果、CSV、相机帧、图片、HTML 和视频保存在配置的统一结果目录。

- [版本配置样例](../examples/cloud/evaluation-versions.example.yaml)
- [原子任务和累计指标](atomic-online-evaluation.zh-CN.md)
- [源任务动作评测接口](action-evaluation.zh-CN.md)
- [通用任务拆解与语义绑定](../src/fastsim_plugin_mission/evaluation/README.zh-CN.md)

已有批次可通过 serve-results 读取历史结果；使用 run --resume 继续同一配置的未完成批次。使用 rebuild-exports BATCH_DIR 可从已保存的评分和 RGB 重新生成展示产物。结果发布使用 upload-results BATCH_DIR --destination s3://YOUR_BUCKET/evaluation-results/BATCH/。
