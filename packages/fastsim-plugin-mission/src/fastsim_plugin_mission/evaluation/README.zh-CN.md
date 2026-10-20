# 通用在线评测与 FSR 假推理

通用实现位于本目录。任务、机器人、关节名、控制资源组、相机通道、FSR、源 YAML 和输出位置均来自配置或组件声明；代码不按数据集名称选择动作接口。

## 控制与评分

`model-adapter://fastsim/configured-sdk@0.1.2` 把配置授权的观测转成标准 SDK 推理请求，并把响应转成无控制权限的 `ControlIntentBatch`。只有既有 Model Host 负责授权、构造和提交控制。Model Host 会核验配置要求的观测没有超过该实例授权范围，投影必需通道，同时保留旧适配器行为。

`fsr_inputs.admit_controls()` 校验 FSR SHA256，读取选定终端分支的初始状态、控制轴、单位和观测元信息，并从机器人组件声明里求互不重叠的控制资源覆盖。当前 FSR 假推理支持单个机器人的关节位置命令；不支持的命令形式或缺失资源立即报错，不猜测轴顺序。其他机器人只需提供其组件声明和配置。

`python -m fastsim_plugin_mission.evaluation.fsr_policy policy.json --port 9027` 启动标准 SDK 假推理服务。根据当前新仿真的时间，返回 FSR 的后续关节命令。审计记录含新 Run ID、观测 ID、源 FSR 指纹、选中源时间和输出指纹。初始状态只在建世界时恢复一次；执行期间不恢复录制物体位置，不重放物理 attachment，不以参考标签决定成功。这是接口和轨迹重执行评测，不是学习模型自主性能；原录制使用物理辅助时，重执行结果可以与录制标签不同。

默认语义解析器 `yaml_semantic_tasks/1` 由 `compile_spec()` 在读取生产 YAML 时调用，运行在 Plugin 内，不调用大模型。它保留每个 `navigate` 导航和 `pick` 抓取，把物体目标与后续 detach/open 的完成证据组合成放置任务。中间控制动作不作为额外评分项。机器人语义从同一 FastSim ProjectContext 的组件声明读取；外部目标 JSON 只在任务拆解实际需要时交由 Core 原生库解析器与资源解析器读取。多个目标作为候选集合，相对活动部件的目标每次由实测位姿转换。

任务数量由源任务图决定。比如一个源 YAML 有4次导航、2次抓取、2次放置，就得到8项；另一个 YAML 没有导航，就不生成导航项。代码没有 move_box、1a、1b、1e 分支，也不匹配节点名字中的“navigate/pick/place”单词。位姿调整、关节调整、规划/物理附件、开爪准备和重复等待是生产辅助节点；若它们提供放置的目标或松爪证据，则合并进放置任务。每个源节点的 `task`、`merged_into_task` 或 `production_auxiliary` 处理结果写入拆解审计，不静默遗漏未支持的任务类型。

按钮等其他任务通过 `evaluation.semantic_tasks` 的显式物理绑定补充。如果生产 YAML 用普通 move/custom 表达按钮等语义，必须提供这个绑定；不能声称从普通移动动作就能确定其任务语义。绑定只包含源节点、实体、关节和指标，是普通 YAML 数据，不需要运行时大模型。未实现的高层任务类型会明确报错并要求绑定。也保留显式 `evaluation.atomic_tasks` 供独立自定义指标使用；它属于主动选择的手工规格模式。

导航从源 YAML 读取全部候选世界 `x/y/yaw`，同时检验同一个候选的位置与朝向，默认位置误差≤0.15 m、朝向误差≤0.20 rad、持续0.10 s。嵌入式底盘按机器人组件 `embedded_base_joints.group` 所声明的有序 m/m/rad 关节转换到世界坐标；没有该声明时使用机器人根位姿，不猜测G2关节名。多次导航按源顺序识别，与抓取/放置是否成功分开；缺失物理状态报未知。每项成功后锁存，单条仍最多300秒仿真。

这里的位置误差是二维XY距离，朝向误差是环绕后的yaw差；0.10 s表示连续满足误差条件，当前不额外检验停车速度、路径长度或碰撞。导航达标100分，未达标到本条结束0分，没有距离分档。实时页面显示完成时的真实数值；更新页面模板后客户端按模板指纹自动刷新，通用指标显示也区分标量、布尔、数组和指标对象。

重复抓取使用源 YAML 声明的开合意图和实际关节开合划分尝试；前一次抓取、放置失败不会自动抹掉后一次的独立得分。按钮要求实测按压及回弹。评分只读新 Run 的 SceneQuery；控制器完成信号和参考标签都不是物理成功证据。

## 配置与运行

已有模型或假推理都走同一入口：`fastsim-mission-evaluate run batch.yaml`。断点恢复必须使用原批次、原配置，并显式传入 `--resume`。

批次使用 `fastsim-evaluation-batch/1`，指定普通 FastSim `project`（或已部署服务的 `data_service`）、`output_directory` 和非空 `episodes`。可用 `asset_library` 指定 Core 原生本机库路径，或配合 `data_service` 指定服务中的库 ID。每条指定唯一 `id`、`source_yaml` 和 `duration_s`；默认按批次的 `model_plugin` 或 `model_deployment` 派生模型 Run，也可显式提供已有 `run_yaml`。本地或 S3 任务输入使用 `{uri, local, sha256}`，任务输入与模型资源的下载/指纹校验仍在 Mission 中保留。S3 凭据通过顶层 `oss` 连接配置与运行环境提供，不写进报告。

Mission 不扫描 OSS 仿真资产、不枚举 USD/纹理依赖、不补齐机器人或传感器组件，也不生成或复制仿真 registry/project。普通项目直接交给 Core 编译；原生库模式调用 FastSim 自己的 `bind_assets`，由 Core 负责资源存在、路径及完整性检查。生产 YAML 的专家执行图先从模型 Run 中移除，未参与模型运行的专家 IK/规划配置不成为新增依赖。原始 source YAML 保留，评分仅读取它的目标语义。

云端 `data_service` 绑定由 Core 创建并准备一次不可变资产快照；Core 先将原生 URI 绑定到同一快照；真实 `fastsim run` 使用固定的已绑定文档与同一 `--project`，不再传 `--asset-library`/`--data-service` 触发二次绑定，保持预编译与运行的路径来源和计划指纹一致。服务地址、库 ID、版本、原生项目和 Core 收据保存在 `admission/native-binding.json`；令牌不写入结果。Mission 不隐式启用服务默认的结果上传。`asset_source`/`asset_root` 和旧 `prepare-assets`/`init-project` 入口已移除，请使用正常 FastSim 项目/原生资产库。

公共 CLI 入口要求初态已经在生产 YAML 中声明；`initial_snapshot` 的后台恢复不属于当前 `fastsim run` 入口，传入会明确拒绝。FSR 控制与快照读取工具保留供已有适配流程使用，不代表原始 FSR 物体轨迹在模型执行期间被恢复。

`source_yaml` 保留原始生产任务，`evaluation_yaml` 可单独提供 `atomic_tasks` 或已编译原子规格，避免把派生规则当成原始 YAML。两者的指纹与来源分别进入报告，原始任务副本、规则副本和最终规格分别保存在 `admission`。

通用自动拆解应设置 `scoring.decomposition: semantic_tasks`，提供正常 FastSim 项目/原生库并直接传入原始 `source_yaml`。该模式拒绝用固定 `atomic_tasks` 文件替换源任务，`evaluation_yaml` 只能提供 `semantic_tasks` 补充绑定。可选 `atomic_namespace` 用于分组统计，源节点指针始终保留。

在云上可先运行 `fastsim-mission-evaluate analyze batch.yaml --output analysis`：与正式 `run` 共用同一个入批解析入口，解析任务声明，所需原生资源由 Core 接入，不启动仿真、模型或大模型服务。可加 `--compile-runtime` 让 Core 执行实际运行配置的编译检查。每条输出拆解 JSON、规格 YAML、节点归并/排除说明，整批输出 `analysis.json`。正式运行将同一份拆解审计存入 `episode-NNN/admission/decomposition.json`。

`evaluation_mode: fsr_mock_inference` 标记假推理；默认 `model_inference`。假推理服务和批次应使用同一份配置，输出帧数与 Host 的 `horizon_frames` 必须一致。后台 `headless` 相机渲染可实时提供画面；冻结推理模式需要每个推理边界都有完整新观测，应配置相机采样周期与控制块长度对齐。物理频率、动作时间和渲染频率分别记录。

`cameras` 是任意名称到观测通道的映射，`capture_hz` 与实际相机采样率一致。`dashboard` 默认在 127.0.0.1:8766 提供实时页面，并在每条及批次结束自动生成完整页面 PNG 和离线 HTML；视频导出使用实际 RGB 和评分时间线。

### 通用接口配置示例

下面是 Model Host 的 `config.policy` 片段。示例名称仅表示配置值，适配器代码没有这些名称。`binding_role` 必须是该 Model 实例已授权的角色，资源组、控制器和命令空间必须来自机器人组件声明；轴顺序和单位由 Host 按声明核验。项目还需注册兼容 SDK 编码的传输组件，并通过 `config.transport` 选择它。

```yaml
policy:
  use: model-adapter://fastsim/configured-sdk@0.1.2
  config:
    required_channels:
      - sensors.overhead.rgb
      - robots.manipulator.slide_position
      - robots.manipulator.hinge_position
    instruction: sample-001
    targets:
      manipulator:
        binding_role: robot
        resource_group: arm
        controller_id: joint.passthrough@1
        command_space_id: joint.position@1
        space: joint.position
```

模型通过 SDK 返回 `target="manipulator"` 的动作。关节位置动作的 SDK `space` 为 `joint.position`；其他动作空间需与模型响应及控制器声明一致。`required_channels` 同时必须列在 Model 实例授权的观测配置中。相机数量、名称和机器人资源组均可以改变。

FSR 假推理准备顺序：

1. 下载 FSR 与它对应的生产 YAML、机器人组件和资产；核对清单 SHA256 与组件指纹。
2. 调用 `fsr_inputs.admit_controls(fsr, sha256, robot_manifest_dict, output_directory)`，取得初始快照、轴、单位、观测通道和不重叠资源组。
3. 用这些返回值生成运行 YAML 与假推理服务的 `samples` 配置。服务配置每个样本包含 `fsr`、`sha256`、`robot_entity_id`、`axes`、`initial_positions`、`physics_hz`、`horizon_frames`、`targets` 与 `audit`；每个目标声明 `axes` 和逐轴 `units`。样本键对应 SDK 观测的 `instruction`。服务不读取评分规则或参考标签。
4. 设置 `scoring.decomposition: semantic_tasks`，让 Plugin 直接读取源 YAML 生成导航/抓取/放置规格。无法从生产原语确定的语义通过 `evaluation.semantic_tasks` 提供绑定。当前自动解析适用于线性任务，分支/循环需明确激活绑定，缺失时立即报错。
5. 启动 SDK 服务。当前公共 CLI 仅接受生产 YAML 声明的初态；需要恢复 FSR 初始快照的旧集成必须另行使用支持该能力的原生入口，不能把 `initial_snapshot` 交给当前 CLI 批次。源 FSR 的录制成功与新仿真成功分开记录。

源清单的成功标签、FSR 的 `mission_completion.outcome: succeeded` 和
`MISSION_COMPLETED` 表示原运行上报任务图完成，不等于使用当前物理指标重新验收通过。
生产 YAML 可能包含 `physical_attachment` 等辅助操作。假推理服务只返回机器人
`control.applied` 中的关节指令，不重放这些附件操作，也不恢复录制中的物体轨迹；
所以相同的关节指令可能无法复现原运行的物体搬运结果。源标签用于来源对照，
新运行的抓取、放置和整条成功率始终由当前实际物理状态判定。

最小批次结构如下，路径相对本配置文件解析。任务数量、相机数量和每条原子任务数量都不固定。

```yaml
schema: fastsim-evaluation-batch/1
evaluation_mode: model_inference
project: native.project.yaml
asset_library: ../cache/assets-library
output_directory: results/run-001
scoring:
  decomposition: semantic_tasks
cameras:
  overview: sensors.overhead.rgb
capture_hz: 10
physics_hz: 60
video_fps: 10
export_video: true
dashboard:
  enabled: true
  port: 8766
  export_image: true
episodes:
  - id: sample-001
    source_yaml: inputs/original-run.yaml
    run_yaml: inputs/model-run.yaml
    robot_manifests:
      robots.manipulator: inputs/robot.yaml
    duration_s: 300
```

安装时，假推理使用 `evaluation-mock` 可选依赖，视频使用 `evaluation-video`，页面图片使用 `evaluation-dashboard`；页面图片还需要可用的 Chromium/Chrome。FSR 1.3 输入需要兼容该格式的 recording-format 读取器（本接口要求至少 0.3.6），应在部署环境中固定实际代码版本。仿真后端、组件注册表、SDK 传输和资产仍按项目配置提供。

## 输出与判定

每条：原始任务、原子规则、实际运行配置、Core 原生绑定收据（使用库时）、评分 JSON、物理证据、实时 RGB、页面 PNG/HTML、带评分视频及视频审计。整批：summary.json、逐条与逐原子 CSV、报告、汇总图和拼接视频。源码指纹写入批次清单；已入批期间不得修改评测源码。

单条总分是本条所有原子任务得分的平均；单条成功要求所有原子任务达标，且无控制器执行失败或仿真超时。单条最多300秒仿真。控制器失败/超时时已完成原子任务锁存，其他项按实际已有得分结算；系统或证据异常保留未知。

视频按采样时间对齐。偶发相机缺帧在默认0.25 s的有界间隔内可保持上一张真实画面，并在视频和审计JSON中明确标记；不生成新的物理画面。超过该间隔仍报错，起止覆盖检查继续保留。批次配置可用 `video_max_capture_gap_s` 调整界限，该视频策略不改变评分证据或成功判定。

每个原子任务及整条任务都有自己的有效结算分母，实时更新平均分和成功率。可选 `task_family`/`group` 与 `expected_success` 仅用于分组统计和参考标签对照；不进入物理评分。

## 按任务分别评测

`fastsim-mission-evaluate run-groups batch.yaml --field task_family --output task-results` 按每条数据的 `task_family` 自动拆成独立批次并依次运行。每个任务有自己的 planned count、原子统计、平均分、成功率、报告、页面图片和视频；不把不同任务的样本合成一个评分分母。实时端口跟随当前组，页面标题和进度显示本组任务名称及条数。任务名称和条数都来自输入，不写死1a等名称或20条数量。

可先用 `split-groups`（同样参数）只生成分组配置与清单，再用 `analyze` 检查各组源YAML。`run-groups --only <任务名>` 可选择任务，`--resume` 按各组原有入批指纹恢复。分组结果目录包含 `groups-manifest.json`、`group-configs/`、各任务独立的输出目录；`groups-status.json` 仅记录调度及每组各自结果，不计算混合总分。输入缺失任务分组字段或请求不存在的任务，会报错，不替换成其他任务。
