# RPL 原生仿真评测接入

RPL 管模型、控制器、资源安装和批次调度，Mission 只读实际物理状态并评分。
`evaluation.native_prepare.prepare_specification` 读取完整源 YAML，借助 Core 项目配置解析目标并输出规格及 SHA。
`evaluation.rpl_native.NativeMissionObservation` 在仿真所有者线程读取同一物理时刻的状态，执行 AtomicEvaluator。
评分规格不能由模型预测或录制动作伪造。缺少证据保留未知；执行失败保留已完成项并结算未完成项。

RPL 批次输出遵循 `state.json`、`<case>.specification.json`、`runs/<case>/cases/<case>/execution-*/rollout/mission-evaluation/`。
`evaluation.native_video.export_case(directory, case)` 从实际 head/left-hand/right-hand 视频合成三视角，输出导出清单。
`python -m fastsim_plugin_mission.evaluation.native_dashboard DIRECTORY --host 0.0.0.0 --port 8766` 提供实时评分与回放。
`/replay/<case>` 是 HTML 播放器，`/video/<case>/evaluation.mp4` 支持 Range 和 HEAD。

资源准备不进入 Mission；本接口不修改 Record，也不要求云端存在生产者电脑的路径。
模型与任务的批量入口及 OSS 场景安装见 RPL 的 `docs/MISSION_BATCH.zh-CN.md`。
