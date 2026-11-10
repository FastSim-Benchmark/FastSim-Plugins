# 通用在线评测与 FSR 假推理

云端批量部署请使用 [九任务模型评测云端部署与运行说明](CLOUD_NINE_TASKS.zh-CN.md)。统一模型入口使用 RPL 配套配置，由 Mission 管理真实模型服务与 FastSim CLI。


通用实现位于本目录。任务、机器人、关节名、控制资源组、相机通道、FSR、源 YAML 和输出位置均来自配置或组件声明；代码不按数据集名称选择动作接口。

RPL 模型通过一份标准推理入口接入，Mission 自动解析其引用并生成内部服务配置。配置、云端部署与四任务示例见 [统一 RPL 推理入口](RPL_SINGLE_ENTRY.zh-CN.md)。

## 控制与评分

物理完成与控制器退出分离见[通用终态结算标准](TERMINAL_COMPLETION.zh-CN.md)：已确认完成的任务不被后续IK异常撤销；已入区松爪、只差稳定验证时，在原仿真预算内作有界真实观察。

通用抓起原子的新编译默认标准为 [`lifted_relative_stability/1`](GRASP_LIFT_STANDARD.zh-CN.md)：持续抬高至少 3 cm 后完成相对稳定验证，排除推移后静止误判；历史 `relative_stability/2` 规格不改。

`model-adapter://fastsim/configured-sdk@0.1.6` 把配置授权的观测转成标准 SDK 推理请求，并把响应转成无控制权限的 `ControlIntentBatch`。只有既有 Model Host 负责授权、构造和提交控制。Model Host 会核验配置要求的观测没有超过该实例授权范围，投影必需通道，同时保留旧适配器行为。

`fsr_inputs.admit_controls()` 校验 FSR SHA256，读取选定终端分支的初始状态、控制轴、单位和观测元信息，并从机器人组件声明里求互不重叠的控制资源覆盖。当前 FSR 假推理支持单个机器人的关节位置命令；不支持的命令形式或缺失资源立即报错，不猜测轴顺序。其他机器人只需提供其组件声明和配置。

`python -m fastsim_plugin_mission.evaluation.fsr_policy policy.json --port 9027` 启动标准 SDK 假推理服务。根据当前新仿真的时间，返回 FSR 的后续关节命令。审计记录含新 Run ID、观测 ID、源 FSR 指纹、选中源时间和输出指纹。初始状态只在建世界时恢复一次；执行期间不恢复录制物体位置，不重放物理 attachment，不以参考标签决定成功。这是接口和轨迹重执行评测，不是学习模型自主性能；原录制使用物理辅助时，重执行结果可以与录制标签不同。

完整 `fastsim/2` 生产 Run 使用 `yaml_semantic_tasks/2`：所有 Action 先由现有动作库编译成一个有序 Motion 序列，再统一识别导航及对象抓取/释放周期。typed `pick` 和 custom 关节动作可以混用，同一节点中的 `pose + close` 按 Motion 顺序处理；空手开爪、重复开爪、分阶段开爪和规划附件切换不会额外增加抓放任务。节点名称不参与判定，也不调用大模型。无 schema 的历史结构性语义输入保留旧接口兼容。

夹爪张开参考来自源 typed `gripper.open`、源 `evaluation.gripper_bindings` 或旧接口已支持的 canonical `open` Motion 槽；只用它取得关节及张开数值，后续命令按数值识别，不要求任意标签恰好叫 `open/close`。若没有唯一机器人/EE/夹爪/对象绑定，明确拒绝，不依据 URDF 关节端点或默认零值猜测。

放置优先使用源 YAML 显式物体目标，保留候选集合、对象/活动部件参考帧，并由评测时的实测参考位姿转换。此路径无需读取无关的机器人运动学资产。若源仅有 EE/关节目标，则通过同一 FastSim 原生资源上下文读取源机器人描述和 URDF，结合源初始状态及抓取时的对象到 EE 刚性关系推导目标；不读模型执行后的物体位姿反写目标。关节状态、参考帧或分支无法唯一确定时拒绝推导。仿真资产的检查/准备仍由 FastSim 负责。

每个放置规则的 `goal_provenance` 明确保存 `derived`、源节点/Motion 指针、源机器人和 URDF SHA、变换与刚性抓取假设；JSON、逐原子 CSV、报告与页面同时显示“源YAML显式”或“运动学推导（derived）”。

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
  use: model-adapter://fastsim/configured-sdk@0.1.6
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

通用任务的单条总分是本条所有原子任务得分的平均；整条成功要求所有原子达标且无控制器失败或超时。本版通用放置统一采用 `root_distance_and_surface_gap/3`：先确认物体碰撞表面距指定承接面≤5mm，再按物体根位置误差≤5cm/≤8cm/≤10cm给100/80/60分；位置超过10cm为0分。表面仍悬空时不能提前锁分，也不能用该放置补判抓取成功。不额外要求姿态、松爪或稳定时长。承接对象/几何缺失、表面歧义或时刻不一致时显示未知，不退回仅位置评分。这是几何贴近，不是接触力测量。旧结果文件不重算；用本版重新执行的place同样需要表面证据。抓取、翻箱、水果、导航和接咖啡保持各自判据。单条最多300秒仿真；控制器失败/超时时保留已有有效得分，系统或证据异常保留未知。
### 通用抓取及放置补记

独立抓取检测保持物体移动触发5mm、过渡1秒、连续稳定0.75秒；当前默认相对位移变化容差为5cm、相对转角变化容差为30°。公共批次示例显式声明 `position_tolerance_m: 0.05`、`rotation_tolerance_rad: 0.5235987755982988`。放置先通过5mm目标表面间隙门，不使用松爪/稳定等待门槛，再按≤5/≤8/≤10cm给100/80/60分。

在同一Run的有效物理证据中，同物体配对的放置原子成功，可将对应尚未通过或已失败的抓取补记为成功、100分。结果以 `success_basis: placement_confirmation` 标注来源为放置，`confirmed_by_place_id` 指向实际达标的放置原子；`placement_confirmation` 保存配对身份、误差和时刻，`independent_grasp_metrics` 保留原独立抓取检测状态和误差。配对需要物体、机器人、末端、尝试序号和源任务关联一致，`placement_grasp_binding` 记录该关联；没有匹配项不补分，歧义明确拒绝。该来源是放置完成的推断，不是独立检测到稳定夹持。不会凭另一物体的放置、源成功标签或旧结果补分。系统/证据异常仍保留未知；控制失败或超时仍按既有整条失败口径处理。水果在盘和翻箱专用规则不应用这项通用抓取补记。

### 翻箱专用规则

原生产 Run 的 `name` 为 `flip_box` 或以 `flip_box-` / `flip_box_` 开头，或者原始源 YAML URI 有独立的 `flip_box/` 路径段时，确定性选择 `flip_box_physical_orientation/1`，不拆解专家动作图。名称与 URI 指向冲突任务时明确报错；场景中必须能唯一识别一个或两个非静态箱体对象，否则报歧义。其他普通任务继续使用通用 YAML 语义规则；水果使用下述独立盘内规则。

每个箱体对应一个评测原子，直接读取当前 Run 的 `scene.query` 世界根姿态，以本次首个有效快照为初始姿态。相对姿态对世界竖直方向的倾转角范围是 0–180°：翻转 90°±10° 连续稳定 0.75 秒锁存 25 分，180°±10° 连续稳定 0.75 秒锁存 50 分并完成该原子。可以直接达到 180°，不要求先取得 90° 分数。纯平面 yaw 转向不计翻转，来回旋转不按路程累计角度，初始模型资产本来倒置也从相对 0° 开始。

翻箱单条总分为源 YAML 中实际箱体贡献之和：单箱最高 50 分，双箱最高 100 分，不虚构缺少的箱体或归一化放大分数；任意一箱达到 180°±10° 并稳定 0.75 秒即整条成功，立即请求 `mission.completed` 正常提前结束，不再等待第二箱。另一箱保留当时的 0/25/50 分并完整结算，所以一箱 180°、另一箱 0° 时总分 50 且成功；两箱各 90° 时总分同为 50，但失败。成功由物理完成条件决定，不以总分或满分判断。新规格的 `aggregation.success` 明确记录 `any_flip_atom_passes_within_simulation_deadline_and_no_controller_failure`；历史规格缺少该字段或仍声明旧策略时继续按全部原子成功处理，不静默改写旧结果口径。

成功前超时或控制器失败时保留各箱已锁存的 25/50 分，未完成原子判失败；已有明确 `failed` 终态仍按原控制器失败规则结算，系统或姿态证据故障保持未知。JSON、CSV、报告、页面与视频使用同一物理评分结果；页面显示相对角度、90°/180° 各自连续达标时长与每箱 `25 / 50` 贡献分。

### 水果在盘内专用规则

原 Run `name` 为 `fruit` 或以 `fruit-` / `fruit_` 开头，或者源 YAML URI 有独立 `fruit/` 路径段时，确定性选择 `fruit_plate_containment/3`；名称和 URI 冲突即拒绝。该命名任务的源 `scenario.scene.objects` 中必须唯一声明一个盘子，其余对象为本任务声明的水果目标，数量为 N≥1；背景及装饰物应属于 scene 组件，不应混入水果目标表。每个源水果分别成为在盘原子，每项精确贡献 `100/N` 分，整条最高 100 分，不拆成抓取/放置。几何实体集合必须与源声明完整一致，不能漏掉水果、缺失几何或猜测盘半径。历史 `/1`、`/2` 冻结规格继续保持原四果每项 25 分，不覆盖旧批次结果。

新规格用 `fruit_score_contract.policy=equal_share_100/1` 声明源水果清单、N、总分100及显示精度，各原子保留 `score_fraction={numerator:100, denominator:N}`。当前达标 k 个时总分按 `100*k/N` 计算；三果单项显示33.3分，三个同时达标精确100分，显示舍入不参与评分。不同水果数量的样本应分别建立批次，混N批次明确拒绝，避免同一水果原子在统计中混用不同分值上限。

几何规格通过普通 FastSim Core 项目解析源组件的已声明 USD 资源，只读真实启用的碰撞网格、USD 子变换和 Run scale。原生资产可用性及加载仍由 Core 管理；Mission 不准备、下载或补齐资产。几何规格编译需要仿真环境中的 OpenUSD、NumPy、SciPy；在线评分只读取该规格和当前 Run 的 `scene.query` 物体根姿态。规格保留模型、组合 USD 层、组件 SHA 和碰撞近似方式；当前盘为 `physics:approximation=none` 的真实凹三角盘，不使用旧 customData 尺寸或外包围盒替代内缘。无法解析唯一闭合内缘、碰撞被凸包填平或缺少支撑面时明确报预检错误。

几何数值在规格根 `shared_geometry` 中仅保存一份，采用无损 JSON → zlib → base64 编码，各原子通过 `geometry_ref` 引用。规格明文保留来源 provenance、解码字节数和 SHA256；Fruit 评分器初始化时校验并解码一次。该编码不量化坐标、不修改支撑栅格精度、判定阈值或最终状态计分，避免把重复碰撞顶点和栅格展开为超过 Core 的 100000 节点预算。完整模型运行预检必须在注入 Mission 观察器后编译最终 Run。

盘内判据全部在实时盘自身坐标中计算：盘沿最高处下方 5mm 的真实封闭内截面界定内区；水果真实碰撞几何的保守外包投影必须完整在该非凸内区，所有边及顶点离内缘至少 2mm。直接盘面支撑的进入间隙为 [-5mm,+10mm]，已经进入的水果采用 [-10mm,+12mm] 保持带，避免物理接触轻微穿透与栅格插值在临界值附近反复清空稳定计时。超过保持带、离盘或证据间隔大于 0.25 秒即重置；重新进入仍需按进入范围重新累计 0.75 秒。支撑面以 5mm 栅格由碰撞三角面求最高垂直交点，不重复应用 USD 米制元数据与 Run scale。

允许盘内水果叠放：每个独立碰撞部件保存 `support_parts`，`convexHull` 只在该部件内构造外表面，`none`/`convexDecomposition` 使用源三角面；不将整个香蕉凸包或包围盒用于支撑。使用同一物理快照中的上下表面垂直交点建立向上支撑关系，果间接触间隙 [-10mm,+3mm]，必须连通当前直接受盘子支撑的水果。所有中间水果均须完整在盘内，悬空水果相互接触不能形成盘根，香蕉弯曲空隙不能桥接为支撑。支撑物移走即撤分，整个支撑关系连续成立 0.75 秒才取得该水果的 `100/N` 分。

原子 `metrics` 给出 `support_mode`（直接盘面/水果叠放/无支撑）、`support_path`、实际支撑间隙、当前保持阈值和源碰撞表面接触位置。向上关系还要求上方水果整体碰撞范围中心比支撑者高至少 2mm，接触位于上部件中线之下、下部件中线之上，防止侧碰误计；该规则对弯曲物体低端的真实支撑可能保守拒绝。它们是源几何与物体实测位姿证据，没有读取接触力；明确仍连接外部机器人的物理附件会排除并沿附件链传递，但仅凭位姿不能完全证明真实接触夹持已松开。水果上空未接触的悬停、明显穿底或身体伸出盘外仍不达标。

水果按**最终当前状态**计分：离盘、悬空或不再满足支撑条件立即撤销该项分数，不永久锁存“曾经到达”。全部源水果同时连续达标才整条成功，并请求正常提前结束，成功不由显示分数阈值决定。控制器失败或预算结束时保留当前仍满足条件的每项 `100/N` 分，其余项 0 分；系统或证据异常保持未知。新策略在 `aggregation.success`、`fruit_score_contract` 及 JSON、统计、页面和视频中明确记录；Move Box/cosmetics 的通用评分和翻箱策略不变。

在线页面提供同 Run 最新评分及各相机帧的更新时间、仿真时间；用户停止批次时明确显示停止状态。画面中物体静止不等于仿真停止，页面不会据此自动改变评分或发送额外模型请求。混合控制后端的 `control_row` 审计同时保留实际提交与实测关节值，便于区分模型微动作、末端跟踪误差与显示中断。

视频按采样时间对齐。偶发相机缺帧在默认0.25 s的有界间隔内可保持上一张真实画面，并在视频和审计JSON中明确标记；不生成新的物理画面。超过该间隔仍报错，起止覆盖检查继续保留。批次配置可用 `video_max_capture_gap_s` 调整界限，该视频策略不改变评分证据或成功判定。

每个原子任务及整条任务都有自己的有效结算分母，实时更新平均分和成功率。可选 `task_family`/`group` 与 `expected_success` 仅用于分组统计和参考标签对照；不进入物理评分。

## 按任务分别评测

`fastsim-mission-evaluate run-groups batch.yaml --field task_family --output task-results` 按每条数据的 `task_family` 自动拆成独立批次并依次运行。每个任务有自己的 planned count、原子统计、平均分、成功率、报告、页面图片和视频；不把不同任务的样本合成一个评分分母。实时端口跟随当前组，页面标题和进度显示本组任务名称及条数。任务名称和条数都来自输入，不写死1a等名称或20条数量。

可先用 `split-groups`（同样参数）只生成分组配置与清单，再用 `analyze` 检查各组源YAML。`run-groups --only <任务名>` 可选择任务，`--resume` 按各组原有入批指纹恢复。分组结果目录包含 `groups-manifest.json`、`group-configs/`、各任务独立的输出目录；`groups-status.json` 仅记录调度及每组各自结果，不计算混合总分。输入缺失任务分组字段或请求不存在的任务，会报错，不替换成其他任务。


## 定台 1a–1e 代表数据接入

`fixed-1a-1e-groove-v2-20261027` 交付提供1a–1e各一组主Run YAML、配对FSR、原项目配置与完整资产闭包，共五组。每组`manifest.json`中的原1200份生产元数据不代表本轮运行1200次。下载整个OSS prefix并保留每个任务目录的相对结构：

```text
s3://jdcloud-embody-data/users/zhouwenshuo/fwx-evaluation/fixed-1a-1e-groove-v2-20261027/
  CHECKSUMS.sha256
  DELIVERY_MANIFEST.json
  tasks/<task>/.fastsim/project.yaml
  tasks/<task>/<source>.yaml
  tasks/<task>/<source>.fsr
  tasks/<task>/assets/
```

云端将闭包下载到worker任意工作目录或缓存，执行`sha256sum -c CHECKSUMS.sha256`，再用同任务项目索引和`assets/`绑定运行；无需拷贝开发机私有资产。资产检查及加载由FastSim负责，Mission不扫描、下载或补资产。执行project可登记已安装的Model、SDK、Record及本版本Mission，源场景组件身份、资源路径与SHA必须保持原样。

1a–1d使用通用生产YAML解析器，将标准动作展开中的抓取、放置及源中明确的导航编译为原子任务，不按family名称硬编码数量。调整位姿、关节、规划附件和重复等待不独立计分；物体目标优先读源显式目标，缺失时经源机器人运动学及抓取关系推导并保存依据。本轮抓取配置显式采用50mm、30°、连续0.75秒：

```yaml
scoring:
  decomposition: semantic_tasks
  grasp_overrides:
    position_tolerance_m: 0.05
    rotation_tolerance_rad: 0.5235987755982988
    stability_duration_s: 0.75
```

### 1e：显式接咖啡规则与独立出水机制

1e通过`evaluation.semantic_tasks`声明`kind: coffee`原子，并由episode的`evaluation_yaml`引用该绑定文件及SHA。绑定字段如下；`cup_region`必须由`fastsim_plugin_mission.evaluation.coffee.compile_cup_region(source, project=project, source_path=source_path, cup_entity_id="objects.water_cup_a", asset_library=asset_library)`读取源杯的真实碰撞资源生成，再原样保存到规则文件，不手填半径或包围盒。

| 字段 | 本交付值 |
| --- | --- |
| `id` / `kind` | `receive_coffee` / `coffee` |
| `entity_id` | `articulations.coffee_machine_a` |
| `joint_id` | `CoffeeMachine003_Button06_PrismaticJoint` |
| `object_entity_id` / `fluid_entity_id` | `objects.water_cup_a` / `fluids.coffee` |
| `press_threshold_m` / `press_direction` | `0.0002` / `1` |
| `plateau_hold_s` / `min_growth_particles` | `1.0` / `1` |
| `source_nodes` | `switch-coffee-machine-on-and-wait-left-close`、`switch-coffee-machine-on-and-wait-left-approach`、`switch-coffee-machine-on-and-wait-left-press`、`dispense-coffee-after-button` |

真实按钮沿声明方向移动达标，该coffee原子即成功、100分；有效最终结算未按下为0分，不要求回弹。自然结束另外要求杯内实测粒子数在按键后增长、当前非零，随后连续1秒不再增长。按钮评分和液体结束条件分别保留证据，源成功标签不作为分数，粒子数不冒充毫升数。

模型运行不执行原专家的FluidMotion。源`right_outlet`发射器是manual且初始关闭，因此在批配置中登记独立环境插件；它根据新Run中的真实按钮位移启用原发射器，不控制机器人、不修改评分，也不恢复录制的流体事件。配置片段如下，输出目录应为本次运行的新目录：

```yaml
environment_plugins:
  button_fluid:
    use: plugin://fastsim/button-fluid-environment
    config:
      entity_id: articulations.coffee_machine_a
      joint_id: CoffeeMachine003_Button06_PrismaticJoint
      emitter_id: right_outlet
      press_threshold_m: 0.0002
      press_direction: 1
      poll_s: 0.005
      output_directory: ./results/1e/environment
```

`right_outlet`是Core公共`fluid.emitters`服务的准确ID。环境插件只使用`scene.query`、`fluid.emitters`及`event.publish`；只读评分观察器通过公共`render.state.capture`取得当前粒子缓冲，并在源杯内腔坐标系计数。1e需要加载交付的`1e-trial.env`，Isaac provider使用`GitHofee/UniRoboSim-isaaclab`提交`b09006f7f246e00a74099bf0ca536a9cb6992f05`；该交付的生产版本记录说明此提交来自`fix/particle-fluid-managed-assets`，不能用未包含这些接口的版本冒充已对齐。

Record继续使用现有接口。可在原`record_plugin.config.streams`中启用`lifecycle: true`、`events: true`、`control: true`及`render_state: {enabled: true, rate_hz: 10}`，并保留原结构性完整性设置。流体原生审计与评测事件进入新Run记录；评分JSON、`evaluation-result.json`、CSV和环境触发事件同时保存到任务结果目录。Record封存后的FSR不被回写。无相机或未启用图片/视频导出时，不承诺三视角、PNG或视频已生成。

### 无render.state的FSR假推理

五份代表FSR均为headless-physics录制，可合法不含`render.state`。公共`fsr_inputs.admit_controls(..., source_initial_positions=...)`在此情况下使用源YAML机器人显式关节初态和源组件`semantics.joint_units`，拒绝控制轴缺失、单位不一致、非有限初态、SHA不符或无法由声明资源组完整覆盖的输入；不会猜关节值或读取未来对象状态。动作时钟取`control.applied.apply_sim_time_s`，不拿缺失的画面时长截断轨迹。

假推理仍通过真实SDK服务和Model Host在新仿真中执行机器人关节动作。录制对象姿态、物理附件、控制结果和成功标签均不恢复，也不启用`physical_grasp_assist`替代物理抓取。源FSR的正常终态只能作为参考数据来源；实际成功率、分数和未知项必须来自本次新Run的最终物理报告。本节记录接入方式和规则，不宣称五任务已经取得任何成功成绩。


## 通用放置承接面与三相机（0.1.35）

Mission 通过既有公开 `scene.geometry`、`frame.query` 和 `scene.query` 只读接口获取碰撞几何与同一物理时刻的变换；不会下载或准备仿真资产，也不会修改物理状态。只使用碰撞几何，不把视觉网格、物体中心或AABB作为表面。

源放置目标明确参考某个对象/链接时，该引用作为承接对象候选，并在源目标位置下选取唯一向上的连通承接面后固定；不会随着实际物体移动切换到另一层或侧壁。没有明确对象引用的world/FK目标，可在评测规则中按编译出的放置原子ID声明：

```yaml
evaluation:
  semantic_tasks: []
  place_supports:
    place-item-release:
      support_entity_id: objects.target_table
      support_link_id: null
      threshold_m: 0.005
      binding_source: explicit_evaluation_binding
```

显式 `atomic_tasks` 可直接在该place项中写相同结构的 `support_surface`。承接对象ID与可选链接必须来自源场景；不要用与当前物体最近的对象代替目标。未绑定、几何缺失/不支持、候选目标对应不同承接面、证据错时均明确为未知。几何间隙和位置误差同时达标才允许原子完成、整条提前结束或补判对应抓取。当前曲面表示未实现时也明确为未知，不以包围盒近似掩盖。

页面、视频HUD与报告显示目标位置误差、表面间隙/5mm、承接对象及可判定状态；`state-snapshots.jsonl`与Record内现有评测事件保留几何ID/SHA、固定表面ID和物理时间戳。

需要三视角时在批配置中提供三路 `sensor_definitions` 与 `cameras`，使用 `launch_profile: headless`，配置对应 `sensor_hz`、`capture_hz`、`video_fps`及 `export_video: true`。例如`cameras`将`head/left_hand/right_hand`分别映射到实际RGB观测通道。相机安装坐标必须按源机器人声明的frame配置；不能直接抄另一机器人frame名称。所有组件及资产依旧由FastSim原生加载。

当前已对齐的Core/Record组合中，Mission读取raw RGB与Record同时声明相同camera编码流会产生重复描述符。保持Record现有events/control/render_state，将`record_plugin.config.streams.cameras`显式设为`{}`即可；Record接口代码不变。三路JPEG与时间戳、在线画面及`evaluation.mp4`由Mission保存，FSR继续保存物理状态和评测事件。这份配置尚需在恢复仿真后验证连续画面；只有启动初帧不算在线录像验证通过。

### 推导释放目标的落稳判定

新编译的放置规格若目标来自源机器人运动学推导，且已绑定指定承接面，默认使用
`support_settled_position/4`。推导位姿对应释放瞬间，不一定是物体受重力落稳后的根位置。
该规则固定源目标下方的承接面碰撞补片，以水平根位置误差和该补片间隙的欧氏组合距离
按≤5/8/10cm给100/80/60分，同时要求表面间隙≤5mm、实测松爪后相对承接面稳定0.75秒。
姿态不参与；缺少或不匹配的表面证据仍为未知。不能用最近的其他物体/台面替代指定承接面。

源YAML显式静置目标仍使用三维根位置距离；历史冻结规格与历史结果保留其原规则，
不静默迁移。重新生成规格后才采用新默认。结果中的`settled_goal_evidence`保留水平误差、
承接面间隙、原释放目标三维距离和实际根位置，便于核对。此规则适用于通用place，
不依赖化妆品任务名，也不改变独立的翻箱、水果入盘或显式仅位置放置规则。
