# 1e 模型在线阶段评测

此目录的规则在 Mission 0.1.24 内运行。模型插件控制机器人时，使用 `plugin://fastsim/mission-evaluation`（`data_consumer`）；它只读取 SceneQuery，不申请控制权限。

## Run 配置

- 将 `1e-progress.yaml` 的 `evaluation` 放在 `scenario.evaluation`。
- 将 `1e-model-observer.yaml` 的 `scenario.behavior.task` 放在 `scenario.behavior.task`。这个 Blueprint 依次等待五个 `stage_*_completed` 物理状态指标，直到按钮开始回弹才结束。它没有 Action/Motion 节点。
- 将 `1e-progress.yaml` 的 `stage_recognition` 放在 `plugins.<mission-evaluation实例>.config.stage_recognition`，并设置 `plugins.<实例>.config.blueprint.artifact_directory` 为本次测试的独立输出目录。

`scene.query` 必须包含杯子和咖啡机的世界位姿、杯子与机器人的 attachment、咖啡机按钮的 prismatic joint。区域坐标按咖啡机本地坐标解释。缺失证据保留为“未知”，不会用模型动作标签、控制器完成信号或视频时间代替物体状态。

Mission 执行结束后，Blueprint 的本次 execution 目录内生成 `evaluation-score-report.json` 和 `evaluation-score-report.md`。JSON 含阶段事件、逐次观察序列、四个分任务分数及总分。只读图会在必要状态点未出现时继续等待，直到 Run 结束或 3600 秒的 Blueprint 超时；不会在启动时直接退出。

## 用已有录制验证规则

只有录制目录包含 `scene_catalog.json`、`native_states.jsonl`、`physics_steps.jsonl` 时，才能离线重算物理状态：

```bash
python -m fastsim_plugin_mission.evaluation.offline <录制目录> --config examples/stages/1e-progress.yaml --output <评分.json>
```

在线模型 Run 的 FSR 录制可直接配合其在线评分 JSON 生成三视角视频：

```bash
python -m fastsim_plugin_mission.evaluation.video <三路RGB.fsr> <evaluation-score-report.json> --output <阶段与评分.mp4>
```

视频工具只读取 Mission 已算出的事件、分数与 RGB 帧并叠加显示；它不决定状态点或分数。
