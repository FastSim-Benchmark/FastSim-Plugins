# 模型评测上云：输入、安装、结果与验收

评测入口为已安装的 `fastsim_plugin_mission.evaluation.batch_cli`。任务拆解、物理判定、实时统计和导出全部在 Mission 的 evaluation 内执行；运行中不需要语言模型解释 YAML。

## 数据生产 YAML 的适用范围

输入 `fastsim/2` 的 `scenario.behavior.task`，保留原始 YAML 字节、OSS URI 和 SHA256。配置不再要求手工制作一个专用推理 run.yaml：省略 episode.run_yaml 后，生产配置会生成只由 model 控制的运行副本；生产 Mission、Replay、Teleop 均不取得控制权。源任务图仅定义目标，不执行专家轨迹。

- `navigate`：一项导航，读取源目标候选 xy/yaw 和机器人组件声明的底盘轴及单位。
- `pick`：一项抓取；结合对应物体目标及开爪指令识别放置。支持纯物理抓取不创建 physical_attachment 的生产版本。
- `place` / `release` 或 custom 开爪：与同一物体的目标位姿配对为一项放置；重复开爪等待不重复计分。
- 位姿调整、关节调整、规划/物理附件等作为生产辅助动作记录在 decomposition.json，不作为额外任务。
- 按键等不能从通用 move 动作唯一推断的目的，必须显式绑定物理指标；不根据节点名称猜测。
- 分支、歧义绑定、未知动作类型、未声明的交互拒绝入场，不能悄悄减小总任务数。

2026-10-16 对 OSS `assets/benchmark-assets/data/` 进行了只读对象元数据检索，按 LastModified 排序。最新生产文件时间为 **2026-10-16 14:13:50 +08:00**，URI 为：

```
s3://jdcloud-embody-data/assets/benchmark-assets/data/.objects/1a-b760-production-20261016/f6902a72911eaad5c9b8cae587aea899170edc26d900283b4eeae51a653f7a56/run_configs/production/type1-3000/20261016-b7605d25/1a/1a_scene011_v05/objects_09_mug_8_dish_flat_8/layout_09/run.yaml
```

SHA256 为 URI 中 f6902a… 的完整 64 位值，已下载实算核对。最新 5 份 1a 均解析为 **4 导航 + 2 抓取 + 2 放置 = 8 项**。这里“最新”指本次扫描时该前缀下上传时间最新的生产 YAML，不表示训练模型适用于所有任务。

**YAML 能解析不等于单个 URI 包含启动所需的所有内容。** 最新文件引用新的 robot://、scene://、object:// 注册组件和 asset:// 数据。云端必须同时提供对应 registry 索引、组件清单及其递归资产依赖；旧资产目录不能自动代替新版本。生产端应随发布提供下列可机器读取的清单，或者部署时提供已校验的同版完整资产卷：

| 必要内容 | 当前接口接入位置 | 缺失的后果 |
| --- | --- | --- |
| YAML URI + SHA256 | episodes[].source_yaml | 无法锁定评测来源 |
| 对应版本 registry 索引与组件 | init-project --asset-index，可多次传入 | robot/scene/object selector 无法解析 |
| 每个 asset:// 及组件资源的原始相对路径、URI、SHA256 | 下载至 asset_root 保持目录结构 | 目标 JSON、USD、纹理、URDF 等无法加载 |
| 机器人语义清单 | episodes[].robot_manifests | 无法确定真实夹爪 owner link、底盘轴与单位 |
| 模型所需 RGB 定义及采样率 | 原 scenario.scene.sensors 或批次 sensor_definitions + runtime_overrides.sensor_hz | 模型拿不到实际观测 |
| 模型输入输出、坐标、单位、执行解码及归一化约定 | model_plugin 与模型服务配置 | 不能保证动作正确执行 |
| move 类特殊交互的显式语义 | scenario.evaluation，示例如下 | 不完整评测，必须拒绝或补充绑定 |

标准导航/抓取/放置任务无需额外手填原子数量。生产 YAML 不需写模型检查点、模型服务地址或结果目录，这些属于评测部署配置。现有旧 1e 的普通 move 按键行为需要生产端补充：

```yaml
scenario:
  evaluation:
    schema: mission-semantic-evaluation/1
    semantic_tasks:
      - id: press-button-once
        kind: button
        label: 按键 · 按下并回弹
        entity_id: articulations.coffee_machine
        joint_id: PushButton_PrismaticJoint
        press_threshold_m: 0.0002
        rebound_threshold_m: 0.00005
        source_nodes:
          - approach-mechanical-button
          - press-button-once
          - withdraw-from-button
```

节点和实体名称来自该份源文件；换任务必须使用真实声明，不能复制名称。该 schema 由本版 Mission 接受为评测元数据，Core 的 scenario 扩展位置合法。旧生产端不能接受此 schema 时，可提供 episode.evaluation_yaml 侧车，不必改原始文件。明确仅为生产调整的 articulation 运动可用 `auxiliary_nodes: [真实节点ID]` 声明，系统会核对节点存在性。

## 保留的评分口径

导航：最近目标候选平面距离 ≤0.15 m、偏航误差 ≤0.20 rad，连续满足 0.10 s。页面仅显示实际用于判定的导航指标。

抓取：物体发生运动后检查相对于真实夹爪 owner link 的稳定性，位移变化 ≤0.003 m、转角变化 ≤1°，稳定窗口 0.75 s；保留运动触发、物理尝试序号和首次达标锁存逻辑。单纯夹爪闭合、规划附件或控制器返回完成均不证明抓取成功。

放置：保留已有距离分档（2/4/6/8/10 cm 对应 100/80/60/40/20 分）、位置成功阈值 5 cm、角度阈值 0.20 rad，以及开爪和稳定释放判断。分数和成功判定分别保存，达标不要求每项都满分。

整条分数是全部原子分数的算术平均；全部原子达标且没有控制失败/超时才成功。每条最多 300 s **仿真时间**。IK/明确控制执行失败或超时保留已完成项，未完成项结算失败。服务断连、初始化、仿真或证据异常为未知，不伪造成模型零分。跨条成功率与均分的分母仅含已判定有效条目，未知和待评数量另列。原子任务也分别累计均分与成功率；任务族应独立成批。

## Record 和统一结果接口

**没有修改 Record 包代码、接口或 FSR 格式。** evaluation 通过公开 event.publish 把 started/sample 事实送入 stock Record 的 plugin.events；大目录和原始证据用可重组 JSON 分块，遵守现有事件大小限制。实时页面与 Record 保存的是同一份物理证据/判定事实。正常封口后用 record-evaluation-audit.json 验证逐事件一致。

Runtime 先完成终止边界并封口 FSR，之后才能根据控制失败、超时等做最终结算。因此最终结果由 evaluation 自己的 `receive_result` 接口持久化到 evaluation-result.json，不尝试追加已封口 FSR。这是完整结算的独立接口，位于 Mission evaluation 内。

本机 RTX 联调中 stock Record 默认 appearance=auto 捕获外观超时。配置 `record_plugin.config.appearance: off` 关闭的是可选外观嵌入；保留事件、控制、render_state，RGB/JPEG 和 MP4 由原评测相机链路输出。FSR 不承诺独立于资产卷完整复现外观。若生产环境要求自包含材质/纹理，需单独验证并启用 appearance=required；不能把 off 说成自包含回放。

统一目录：

```
RESULTS_ROOT/
  result-index.json
  batch-name/
    manifest.json, summary.json, report.md
    episodes.csv, atomic-results.csv, atomic-summary.csv
    dashboard.png, dashboard.html, all-episodes.mp4
    artifact-manifest.json
    episode-001/
      admission/{source.yaml,episode.json,evaluation-spec.yaml,decomposition.json}
      recordings/*.fsr
      evaluation-events.jsonl, record-evaluation-audit.json
      state-snapshots.jsonl, scoring-timeline.jsonl
      evaluation-result.json, scoring-final.json, run-result.json
      rgb/, rgb-timestamps.jsonl
      dashboard.png, dashboard.html, evaluation.mp4
```

统一入口 `serve-results RESULTS_ROOT --port 8767`，支持重启后读取历史批次，不依赖运行者的内存注册。接口：

- GET /api/v1/batches
- GET /api/v1/batches/{batch_id}/status
- GET /batches/{batch_id}/（原子任务、实时均分/成功率、三相机、历史明细）
- GET /batches/{batch_id}/artifacts/{relative_path}（结果和视频，支持 HTTP Range）

页面采用相对 URL，可由云端网关反向代理到路径前缀。默认只监听 127.0.0.1；外部访问由部署方的网关提供鉴权和 HTTPS。不要公开未鉴权的内网模型服务。

## 安装与启动

### 导出与结算修订

PNG 浏览器渲染在独立进程内运行，每次最多 75 秒、最多尝试两次。即使 Chromium 新建页面或退出卡住，也只回收该次任务拥有的进程树，不会永久挂住模型批次。图片在浏览器退出前生成校验回执，清理超时不会丢弃已经完成并校验的 PNG。

已结算的分数不会因为图片生成失败而丢失。全部条目已经结算时，可执行 `rebuild-exports BATCH_DIR` 从原始分数和 RGB 重新导出图片、视频及总清单，不进行模型推理或重新打分；需要拿到 runner.lock，拒绝与活动批次并发写结果。

历史 SDK 的 `IKFailure` 曾被包装为通用 callback_failed，现明确识别为控制器执行失败；模型服务的新适配同时把 IKTargetRejected 和 IKFailure 转成公开 `control_ik_failure`。其他 RuntimeError、超时、配置和服务错误不因此变成模型零分。

修复这类历史终止分类时，`resettle OLD_BATCH --output NEW_BATCH` 会：核对物理判定源码没有变化、读取同一 Run 已保存的真实状态、重用原 FSR、保留旧报告、生成独立结算修订及其来源指纹。`fresh_inference=false`、`inference_rerun=false` 明确表明没有重新推理，原有两次运行仍是实际模型输出。该命令不接受更改物理阈值或源任务规则，不能用它静默改分。

随后执行 `rebuild-exports NEW_BATCH` 完成展示交付。原批次与修订批次分别保存，统计按选中批次计算，不合并重复 Run。

使用本交付的 integration 分支/补丁和版本锁，不能只安装原主线 commit 后漏掉 Core 的 physics.hold、SDK 的结构化错误及 RPL serving adapter。Isaac 侧使用受支持的 Python 3.12 GPU 环境，模型侧沿用经过验证的 OpenTau Python 3.10 环境，分别固定依赖。仿真侧已核验 pip check 无冲突；模型侧按推理用途裁剪，上游 OpenTau 单体依赖声明中的部分训练、采集扩展未安装，pip-check-model.log 记录这一限制，不能声称其完整训练环境也已验证。核心包与各插件均应正常安装，不能靠工作目录临时 PYTHONPATH 覆盖。

按本交付版本锁检出至 REPOS_ROOT 后，在仿真 Python 环境安装 UniRoboSim、UniRoboSim-isaaclab、FastSim、所需 Plugins 包、FastSim-Model 及其 integrations/fastsim-model-bridge、RPL 和 integrations/fastsim_models。cuRobo 使用 FastSim-Benchmark/curobo 项目 fork，本次最新 f7d2df1（0.8.0.post1.dev67），满足 Mission 要求的 dev58 下限；公共 NVlabs 主线 dev43 仅是早期联调记录，不能代替生产 fork。模型环境安装 RPL 及锁定的 repos/OpenTau。

部署方准备持久卷 ASSET_ROOT、CHECKPOINT_ROOT、HF_HOME、RESULTS_ROOT。AWS 标准凭据链/角色用于只读 OSS；endpoint 为 `https://s3.cn-north-1.jdcloud-oss.com`，region 为 cn-north-1。凭据不写入 YAML、日志或镜像。HTTP 代理环境需对 OSS endpoint 和本机模型服务设置正确 NO_PROXY。

examples/cloud 下的模板是本次 move_box 检查点的可配置示例，不是通用动作代码。materialize.py 只替换环境路径，评分不在这个脚本中。模型状态/动作约定不同需替换 model_plugin 配置及服务实现；无需重写评测器。

```sh
python -m fastsim_plugin_mission.evaluation.batch_cli init-project --output CONFIG_ROOT/project.yaml --asset-root ASSET_ROOT --asset-index ASSET_ROOT/path/to/exact-index.yaml
python -m fastsim_plugin_mission.evaluation.batch_cli analyze CONFIG_ROOT/batch.yaml --output CONFIG_ROOT/preflight
# 模型 Python 环境：
python REPOS_ROOT/robot-policy-lab/integrations/fastsim_opentau/server.py --checkpoint CHECKPOINT_ROOT --port 50215 --manifest RESULTS_ROOT/checkpoint-service.json
# 仿真 Python 环境：
rpl-fastsim-hybrid --config CONFIG_ROOT/model-service.yaml
python -m fastsim_plugin_mission.evaluation.batch_cli serve-results RESULTS_ROOT --port 8767
python -m fastsim_plugin_mission.evaluation.batch_cli run CONFIG_ROOT/batch.yaml
```

上例大写路径为部署方替换项，非 shell 环境变量展开语法。先验证两条真实模型运行：检查 SDK 记录的相机哈希/实际状态、原始模型输出、控制执行以及 episode 的 run_id；不要将 fsr_mock_inference 或状态回放算作真实模型推理验收。解析、编译、启动、模型执行、评分、Record 审计和导出是不同验收层，报告需逐项标明。

需要 OSS 发布时，部署方显式选择一个独立结果前缀，再运行 `upload-results BATCH_DIR --destination s3://BUCKET/RESULT_PREFIX/ --endpoint ENDPOINT`。命令只发布 complete 批次、检查上传大小和 SHA256 元数据，artifact-manifest.json 最后写入。本次没有执行远端结果上传或 Git push。
