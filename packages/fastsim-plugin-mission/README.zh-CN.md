# FastSim Mission

可选的[动作撤离](docs/reference/actions.zh-CN.md#动作完成前的避障撤离)要求避障规划和实测撤离完成后，
动作才能报告成功；支持显式规划负载绑定/解绑，以及工具坐标或关节候选终点。

可选的[关节衔接路径](docs/reference/actions.zh-CN.md#关节衔接路径)在提交控制前验证候选撤离或
姿态过渡的两段路径，在中间阶段执行完成后重新捕获并规划后半段；现有 Motion 的默认行为保持不变。

单手逐步推门 Motion 可通过 `push_retreat_distance_m`（默认 `0`）启用实测退离。
详见[门交互契约](docs/reference/revolute-door-motion.zh-CN.md#推门完成后的可选退离)。

普通位姿 Motion 可选择[显式 QP 接触退离](docs/reference/contact-exit-motion.zh-CN.md)。
可选 `additional_contacts` 在同一对象上逐项声明几何与机器人连杆配对，保留固定 2mm
穿入上限及其他全部碰撞检查。
可选 `max_measured_replans` 默认 `0`、最多 `3` 次，允许保留接触历史并检查入口导数的
完整实测重规划；入口证据不足仍拒绝执行，详见上述接触退离契约。

## 从 OSS 生产场景运行模型评测

使用单份模型入口的新部署，请先阅读[统一 RPL 模型推理与评测](src/fastsim_plugin_mission/evaluation/RPL_SINGLE_ENTRY.zh-CN.md)，
按[四任务云端示例](examples/cloud/four-tasks/)准备模型、固定生产 YAML 并生成批次。
需要手工设置底层 SDK 与 Host 时，再参考[原生暂停与标准 CLI 说明](docs/native-paused-model-evaluation.md)。
`fastsim-model serve` 启动模型服务，Mission 批次逐条调用公共 `fastsim run` CLI，
只读评测物理状态，并统一保存 Record 证据、实时画面、指标、图片和视频。
仿真资产的存在检查、原生库绑定和加载由 FastSim 负责；批次使用普通 `project`，
按需提供 Core 的 `asset_library` 或 `data_service`。Mission 不扫描/下载场景库、
不生成 registry，也不再接受旧 `asset_source` 准备配置；任务语义解析、模型资源准备、
评分及结果导出保留，原生绑定收据记录同次 Core 资产快照。
此入口显式选择 `plugin://fastsim/model-paused@0.1.0` 与 Core 公开 `physics.pause@1` 服务，
不要求旧的私有暂停接口，也不改变普通 Model Host 默认行为。
[早期通用 OSS 指南](docs/oss-model-evaluation.zh-CN.md)保留供已有集成参考；统一入口新部署以四任务示例和模型合同为准。

导航 yaw 请求使用物理路径检查中已有的 `1e-6` SI 数值精度规则。在此规则内的实测
起点保持原值，只调整为包含它而必需的请求区间端点；更大的起点越界在规划前拒绝。
区间相对实测原始 yaw 映射，避免整圈边界处的大数相消。物理目录限位、后续路径校验
及任务验收规则不变。

## 上游 YAML 直接接入动作评测

手动配置动作图评测时，在原有 `scenario.behavior.task` Action 图与 `plugins.model` 推理配置之外，增加 `scenario.evaluation: {schema: mission-evaluation/2, metrics: {}}`，并在 `plugins` 下增加只读 `mission_evaluation` 实例。配置、对象绑定规则和产物路径见[动作评测说明](docs/action-evaluation.zh-CN.md)。`plugins.mission` 是控制型实例，模型运行时不在其 `config` 下嵌入 `action_evaluation`。

### 从任务 YAML 接入模型评测

若原任务 YAML 启用了控制型 `plugins.mission`，模型评测时移除该执行实例，
接入 `plugins.model` 并设置 `control.precedence: [model]`。
保留测试集定义的场景、起点、物体布局和完整 Action 图，加入只读评测字段。
完整环境要求、模型接口配置、YAML 合并示例、启动命令、产物读取和常见问题见
[OSS 模型评测使用说明](docs/oss-model-evaluation.zh-CN.md)。自动批次模式会保存完整源 YAML，并将其解析为语义评测目标；模型运行副本不执行或加载专家动作图。

## 基于物体运动与相对位姿的抓取评测

Mission 的阶段评测可将抓取作为一种状态观察（`kind: grasp_motion`），并把它作为某个任务阶段的完成条件。该判定只读取在线物理状态快照中的目标物体根位姿和夹爪链接位姿；不读取控制器完成状态、不要求物理 attachment，也不使用速度或未来轨迹。模型推理、任务控制与评分彼此独立，评测器不会向机器人发送控制命令。

### 判定步骤

1. **记录初始位置。** 第一次同时取得有效物体根位姿和夹爪链接位姿时，保存物体根位置作为基准。位置采用世界坐标，单位为米。
2. **检测物体移动。** 每个新仿真 tick 计算物体根位置与初始位置的三维欧氏距离。距离达到 `motion_position_threshold_m` 时进入过渡阶段，并记录触发时刻。默认阈值为 `0.005 m`（5 mm）。这里只检查位置变化；物体原地旋转不触发抓取判定。
3. **等待过渡时间。** 从触发时刻起等待 `tau_s`。等待期间不采集相对位姿基准，也不检查夹爪与物体的相对位姿。默认 `tau_s` 为 `1.0 s`。这允许物体先被推动，再由夹爪跟上并稳定夹持。
4. **建立夹爪坐标系下的位姿基准。** 过渡时间结束的当前快照定义为 `t0`。将物体根位姿变换到所配置夹爪链接的坐标系，保存相对平移和相对旋转作为参考。夹爪和物体可共同平移或旋转；检测比较的是相对位姿，而不是世界坐标中的朝向或两者间距离的单一标量。
5. **持续检测稳定性。** 从 `t0` 起，每个新 tick 都计算当前相对位姿与 `t0` 参考位姿的差。只要相对平移误差大于 `position_tolerance_m`，或最短角距离大于 `rotation_tolerance_deg`，立即判为失败。若两项误差在连续 `stability_duration_s` 内始终不超过阈值，则判为通过。夹爪与物体的相对旋转允许变化，但变化量必须在角度阈值内。

默认配置为：移动触发 `5 mm`、过渡时间 `1 s`、稳定观察时长 `0.75 s`、相对平移容差 `5 cm`、相对旋转容差 `30°`。实验可在 YAML 中显式覆盖这些值。`max_gap_s`（默认 `0.25 s`）限制相邻物理样本之间的最大仿真时间间隔，避免样本缺失时把未观察到的时间误算为持续稳定。

通用原子任务评测还支持由放置完成补记对应抓取：同一 Run 中，同物体配对的放置原子成功后，尚未通过或已失败的对应抓取可补为成功、100分。报告以 `success_basis: placement_confirmation` 标注来源为放置，保存 `confirmed_by_place_id`、`placement_confirmation`，并用 `independent_grasp_metrics` 保留独立抓取检测的原始状态和误差，不能称为独立观测到稳定夹持。该补记不改写 `grasp_motion` 检测器本身的历史样本。当前通用放置采用 `placement_policy: root_distance_only/2`，只检查物体根位置到目标的三维距离≤10cm，不检查朝向、开爪或稳定等待；≤5/≤8/≤10cm分别计100/80/60分，超过10cm计0分。水果与翻箱继续使用各自专用判据。

### YAML 配置

在 `plugins.mission_evaluation.config.stage_recognition`（在线评测）或离线评测配置的 `stage_recognition` 下声明观察器，并在阶段的 `finish` 中引用其名称：

```yaml
stage_recognition:
  poll_s: 0.0166666667
  max_gap_s: 0.25
  observations:
    plate_grasped:
      kind: grasp_motion
      object_entity_id: objects.plate
      gripper_entity_id: robots.g2
      gripper_link: right_gripper_center
      motion_position_threshold_m: 0.005
      tau_s: 1.0
      stability_duration_s: 0.75
      position_tolerance_m: 0.05
      rotation_tolerance_deg: 30.0
      max_gap_s: 0.25
  stages:
    pick_plate:
      finish: [plate_grasped]
      hold_s: 0
```

`object_entity_id` 和 `gripper_entity_id` 必须对应场景目录中的实体 ID。`gripper_link` 必须能在夹爪实体的链接目录中唯一解析到 authored link 名称或 link ID；也可以改用 `gripper_link_id` 直接指定 ID。两者必须且只能填写一个。夹爪姿态读取的是该链接在世界坐标系中的位姿，物体姿态读取实体根位姿。

可配置字段如下：

| 字段 | 默认值 | 含义 |
| --- | ---: | --- |
| `motion_position_threshold_m` | `0.005` | 物体根位置相对初始位置的三维位移触发阈值，单位 m |
| `tau_s` | `1.0` | 运动触发后、设置相对位姿参考前的过渡时间，单位 s |
| `stability_duration_s` | `0.75` | 相对位姿需连续满足容差的时间，单位 s |
| `position_tolerance_m` | `0.05` | 相对平移相对于 `t0` 参考值的最大误差，单位 m |
| `rotation_tolerance_deg` | `30.0` | 相对旋转相对于 `t0` 参考值的最大角误差，单位度 |
| `max_gap_s` | `0.25` | 检测器相邻样本允许的最大仿真时间间隔，单位 s |

所有判定都以仿真时间和新物理 tick 为准；重复的同 tick 快照不会推进计时。样本间隔超过 `max_gap_s` 会失败。过渡或稳定性检测期间缺少物体/夹爪位姿、出现非有限位姿或无效四元数也会失败；等待物体移动时若位姿暂时不可用，则检测器继续等待有效样本。通过或失败后检测器进入终态，不再改变结果。

该观察器输出布尔完成状态和误差证据（触发位移、触发时刻、`t0`、最大相对平移/旋转误差及已检测时长）。被引用为阶段完成条件时，只有检测器通过才会将阶段完成。检测器进入 `failed` 后，该观察值保持未通过；`StageTracker` 不会仅凭此观察值自动把阶段改成失败或生成 0 分。因此，使用有截止时间的在线任务评分时，调用方还需在截止时将仍未完成的抓取阶段记为失败。观察器本身不定义任务的数值计分；分数由现有任务评分配置或调用方的成功/失败映射决定。视频 HUD 仅展示同一检测状态，不参与判定。

## 导航投影预算

`plugins.mission.config.navigation_projection.max_polygons` 限制每次构建导航世界
或重新验证变化障碍时栅格化的障碍多边形数量。默认 `500000`，允许 `1..5000000`
之间的整数；拒绝布尔值、小数和未知字段。

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      navigation_projection:
        max_polygons: 2000000
```

增大此值允许处理更多几何，可能增加构建耗时，但不会删除碰撞几何或改变栅格化结果。
独立的 1000 万栅格单元工作量限制、资源字节数、单网格、地图规模和超时限制保持不变。
缓存命中不消耗新的多边形工作量。构建进度的 `raster_polygons` 阶段报告处理数量和
配置上限；耗尽仍明确返回 `COSTMAP_LIMIT`。这不会改变原生导航求解器的搜索预算，
也不构成路径连通性证明。

## 求解器版本契约

Mission 0.1.29 要求以下已安装 distribution 最低版本（`>=`）：

| 求解器 / Provider | Distribution | 最低版本 |
| --- | --- | --- |
| Navigation | `fastsim-navigation` | `0.1.7` |
| Captured Lula 运动学与点闭环释放预测 | `fastsim-kinematics` | `0.1.3` |
| Whole-body QP（CPU/GPU） | `fastsim-wholebody-qp` | `0.2.2` |
| cuRobo 项目 fork | `nvidia-curobo` | `0.8.0.post1.dev58` |
| 原生 Lula 宿主 | `isaacsim` | `6.0.1.0` |

发布映射位于 `task/unisolver/solver_versions.py`。原生加载入口在构造选中的求解器前
检查已安装 distribution 元数据。缺包、无效版本或低于最低要求时均明确失败，
诊断包含 Mission 版本、要求版本和已安装版本。等于或高于最低版本均通过。
通过 `packaging` 按 PEP 440 比较版本，正确处理开发版本和本地后缀，不比较字符串。
未使用的 Provider 不检查、不导入。
Captured Lula 同时检查原生宿主和运动学 Provider。这是 distribution 版本契约，
不校验 editable 源码内容，也不能证明 cuRobo 安装来自项目 fork。

`navigation`、`kinematics`、`wholebody`、`wholebody-gpu`、`curobo` extras
同时使用 `>=` 声明求解器最低版本。只安装需要的 extra，例如
`python -m pip install 'fastsim-plugin-mission[navigation]==0.1.29'`。
cuRobo 项目 fork 和 Isaac Sim 仍按各自安装流程配置；Mission 不自动安装 Isaac Sim。
cuRobo 开发版本来自项目 fork 的 Git 历史，可能需要本地构建。

提高求解器最低版本时，必须发布新的 Mission 版本，同步修改映射、对应 extra 和双语
版本表，并运行版本契约测试及原生集成测试。保留旧注册表清单，更新新发布清单的摘要。
求解器库保持独立，不反向依赖 Mission。每个 Mission 发布声明各 Provider 的最低版本；
安装更新的求解器不需要修改 Mission。通过版本检查不替代原生 API 和集成验证。

物理关节计时从公开 `run.info` 服务读取冻结的 `physics_hz` 与 `rate_policy`
（Core >=0.1.0a44），缺失时钟元数据时明确拒绝。`exact` 下将限速后的区间向上
对齐到整数物理 tick；`accumulate` 下由 Core 向上映射连续的 authored 时间。
两条路径都保证帧间隔至少一个物理 tick，并遵守目标最高命令频率。映射后的总时长
必须在 `motion_timeout_s` 内留出完成时间。每次重新采集后都按实际起点重新计时。
计时事件报告 `requested_duration_s`、`velocity_limited_duration_s`、最终提交的
`duration_s`、`scheduled_duration_s`、`physics_hz` 和 `rate_policy`。
缺失速度限值时保留 authored 时长下限，同时仍应用上述时钟与频率约束。

静止判断使用 Core 的公共场景状态查询。集成要求见[后端公共契约](../../docs/backend-performance-contract.zh-CN.md)，其中 Record 的几何订阅扩展需单独验证。

cuRobo 碰撞数据读回会保留独立的网格顶点与索引设备副本，只有与当前设备内容逐值精确比较相同后，才复用已验证的 CPU 几何数据。原地修改网格仍会触发完整读回和校验；名称、ID、尺寸、启用标志和位姿每次都重新检查。缓存随求解器释放，以额外显存减少重复下载和 Python 几何转换。

已加载网格首次完整验证后，相同的深不可变 CPU tuple 树可以复用验证结果。缓存强引用
原树；即使数值相等，新树仍完整检查。该有界 CPU 缓存随求解器清空，不替代设备当前
内容比较、元数据、位姿或表面核验；淘汰只会使后续重新执行验证。

可通过 `settling: {window_s: 0.2, linear_m: 0.0001, angular_rad: 0.0002, timeout_s: 60.0}` 启用静止检测。顺序 Action Blueprint 在首次动作前及每次报告动作完成前，检查能力范围内实体和连杆世界位姿，包含被动连杆及释放后的物体。至少三个不同样本在仿真时间窗口内保持位移、角度变化不超过阈值，满足即返回。已有观测 tick 通知唤醒检测，不额外生成场景增量流；取消关闭订阅，身份变化或实际时间超时明确失败。启用时拒绝并发及非线性 Blueprint。规划复核不变。

动作静止检测使用公开 `SceneQueryService.state()` 契约，比较已提交场景快照中的
权限范围内实体/连杆位姿，包括被动连杆。该读取可能刷新权限范围内的场景发布。运动进度事件列出变化最明显的最多五个
实体/连杆及移动对象总数；完成事件包含读取次数、窗口重置次数和实际覆盖的仿真时长。
全场景覆盖、三个不同样本和位姿阈值保持不变。

直接物理关节轨迹统一使用目录中的有效 `max_velocity` 限制，不区分关节名字或类型。
每个线性段以任务配置时长为下限，必要时延长；缺失限速时保留配置时长，并在
`mission.motion.time_parameterized` 中明确列出缺失项，不猜测物理速度。该时间参数化
不替代碰撞规划、控制完成或动作静止检测。


基于采集状态执行控制失败时，如终态结果包含控制诊断消息，Mission 会将其与原失败码
一同保留，便于定位指令被拒绝的原因。

Mission 0.1.22 要求 FastSim >=0.1.0a44。无求解器的关节及导航目标通过原有采集控制事务
显式使用 `motion_contract="physical-joints"`；求解器轨迹保持默认的 `tree-planned`
契约及闭环锁定。选择依据是运动语义，不识别关节名称或机器人类型。重验证、限位、取消、
收敛和执行后检查继续启用；物理执行不代表已经过碰撞规划。

所有 Motion 的关节自由度和当前值保持遵循[统一规则](docs/reference/motion-joint-policy.zh-CN.md)。

cuRobo 附着物 attach/detach 同步与手臂规划使用相同的平面底盘坐标转换：数值底盘从零位
开始，采集到的平移和 yaw 保留在求解器根位姿中，固定底盘的 profile 也遵循这一规则。
碰撞几何和严格 FK 对齐检查保持不变；坐标顺序错误或缺少根连杆事实时明确拒绝。

物理关节保持状态与裁剪后的数值坐标分离，见[通用关节保持接口](docs/interfaces/joint-holds.zh-CN.md)。

[固定模型数值接口](docs/interfaces/fixed-model.zh-CN.md)支持具名单/双 EE 目标、固定关节
空间内的锁定与限速更新，同一求解器实例持续复用。原生 `move` Action 还支持通过
`targets` 同时指定多个末端目标，见[Action 契约](docs/reference/actions.zh-CN.md#多末端同时目标)
和[双末端示例](examples/blueprint/dual-ee-move.yaml)。profile 资产沿用现有契约；
双手独立持物仍不支持。

使用实时锁定关节的 Lula 配置需要同级 `FastSim-Kinematics` 仓库。先在 Plugins
仓库根目录执行 `conda run -n isaac6 python -m pip install -e ../FastSim-Kinematics`，
再安装 `./packages/fastsim-plugin-mission[kinematics]`。该库提供常驻 FK/IK 和笛卡尔
路径采样，原生 Lula 关节轨迹生成器也保持常驻。

同一 Mission 中 cuRobo 之后的 Lula 路径，在全部帧应用并收敛后，会用末帧目标更新
该会话保存的驱动目标；后续门 QP 因而沿用接触指令，而不是更早的接近指令。
部分应用或无法确认应用结果时，仅清除受影响的本会话引用；未提交指令的同状态
规划保留原引用。仅使用 Lula 的任务不需要额外开启 QP 会话。此行为不放宽限位、
碰撞检查或控制到位判定。

三层机器人配置与共享 cuRobo 生命周期见 [机器人配置资产](docs/reference/robot-configuration.zh-CN.md)。

`PoseMotion` 与 `JointMotion` 支持可选的[每次运动 `hold_axis` 参数](docs/reference/axis-hold.zh-CN.md)，保持捕获的轴向并允许绕轴旋转。

[English](README.md) | [简体中文](README.zh-CN.md)

协作开门可使用 `handoff`，由 Mission 根据尖端预设、门板相对 Pose 和实测几何完成
拉门、释放、推门切换，不依赖力反馈。见[开门契约](docs/reference/revolute-door-motion.zh-CN.md)。


Mission Blueprint 包含版本化 YAML 编译器、结构化调度器、指标评测、公开服务
执行适配器，以及独立构建的[图形编辑器](editor/README.zh-CN.md)。编辑器支持
作者编辑、离线校验、条件保存、已有 Mission 执行的调试与本地历史报告查看，不启动新 Run 或恢复
checkpoint。[v2 集成与原生验收](docs/design/blueprint-v2-acceptance.zh-CN.md)
记录已验证用例及其范围。
参见[设计与当前语法](docs/design/blueprint.zh-CN.md)和[编写示例](examples/blueprint/README.zh-CN.md)。

标准 Action 使用最简核心参数，复杂流程使用 `custom` Motion 列表；Action 或 Motion 直接指定 `robot` 和 `solver_profile`，笛卡尔目标额外指定 `ee`。参见[Action 配置](docs/reference/actions.zh-CN.md)。

物理执行遵守 **Mission → Action → Motion**。Blueprint 以 `ACTION_REQUIRED`
拒绝直接 `motion` 和 `coordinated_motion` 节点；标准 Action 编译为 Motion；自定义 Motion 必须放在 custom Action 内。
`RevoluteDoorMotion` 由 `revolute` 或 custom Action 调用，使用独立的 `wholebody_qp` 后端，保留单手开门，
也可给同一避障 QP 增加另一只手的 EE 位置目标。完成条件是实测门角度。
参见[门交互 Motion 契约](docs/reference/revolute-door-motion.zh-CN.md)。

单手开门可在 `wholebody_qp` profile 中启用实验选项 `pipelined_execution: true`，
在当前指令执行期间准备一条新的观测和 QP 候选。只有上一条指令全部执行并确认终点后，
才提交下一条。该选项不改变 `dt`、插值、碰撞检查或观测新鲜度限制；准备时间长于当前指令段时，
仍会存在段间等待。默认 `false`，暂不支持另一只手的目标或交接动作。
平滑强度 `velocity_smoothing_scale` 独立配置，默认保持 `1.0`。

同时设置实验选项 `continuation_horizon_s: 0.1` 可启用有限续行，默认 `0`，上限 `0.1` 秒。
每段指令附带经过检查的恒速尾段和三个控制间隔的制动尾段；几何约束、目标距离或关节限位
可能缩短或禁止续行。新候选从旧轨迹接续点的位置和进入速度积分，使用新鲜实测观测，
不改变 QP `dt` 或平滑权重。要求 SDK 支持 `ControlChunk.continuation_of`：在指定物理时刻
核对旧指令身份、资源所有权、位置和首段速度，再原子切换，中间不插入 HOLD。
保证的是接续点的指令参考连续，不代表实测跟踪误差为零或加速度连续。
晚到或检查失败的候选不会替换旧段；先执行完已检查的制动尾段，再从静止参考和新观测重规划。
拼接后的整条轨迹使用原有关节空间采样分辨率检查碰撞，运动障碍按观测速度预测，保留原有
接触权限和距离阈值；这属于采样验证，不是连续碰撞证明。仅支持精确物理时钟、与控制网格
对齐的 `dt`/续行时间，以及单手保持抓取的开门动作。

全身求解的场景准备通过公开的批量租约接口解析网格资源，并按字节上限分批读取。每个网格仍校验
身份、字节数与 SHA-256，三角网格保留空腔。成功、校验失败或取消时均释放资源；批量读取不删除
障碍物，也不增加接触豁免。
既有的底盘一米保守筛选也会在构造原生障碍物之前执行，每步使用当前几何位姿和实测底盘位置；
边缘进入范围的大型物体仍被纳入。静态几何跳过零速度的重复计算，运动部件保留各点的速度。
门动作的采样准备或重新校验返回 `CAPTURE_STALE` 时，先关闭本次资源，再按既有的有限重试预算
重新采样。只有新状态通过校验后才推进数值求解与控制；重置、撤销和资源关闭错误仍直接失败。
首条尚未执行的命令若因状态过期而被拒绝，也会关闭数值会话，再从新采样重启，并使用不同的
命令标识和同样的有限重试预算。控制开始后，串行交接可保留明确被拒绝且尚未应用的候选，
在新授权下重验证，不增加求解步骤或更改执行器目标；仍须通过跟踪、完整几何、原世界保持
及原期限检查。其他过期提交仍会停止动作，不会静默重置
已经执行的数值历史。

门控制接替接近轨迹时，会保留同一控制会话中最后完整执行的位置目标；抓握几何仍以实测采样为准。
这样可保留机器人承载时所需的伺服位置偏差，避免将驱动目标重置为实测关节位置。目标记录按运行、
代次、会话、实体和关节隔离；部分执行会使相关轴的记录失效，取消或关闭会话会清空记录。
碰撞、跟踪误差和采样准入检查保持有效。
零力矩的被动关节必须保持不可驱动；每次求解从新的实测采样刷新其坐标，并在本次求解中固定，
避免接触引起的连杆运动产生虚构的回位命令。可驱动关节的保持目标仍沿用原有参考值。

任务 `limits.timeout_s` 默认是 3600 秒墙钟时间，可以显式配置为不超过 86400 秒的
有限正数。长串行任务的总预算需要覆盖全部运动和稳定等待阶段；单次运动、稳定等待
以及显式节点超时仍各自独立生效。

`scenario.behavior.task` 只接受 `mission-blueprint/3`。节点直接放在 `task` 下，
各节点用 `next: {出口: [目标, ...]}` 声明后继，没有 `nodes` 层或 `edges` 表。
同一出口的全部目标同时分发。`switch` 用有序条件选择第一个或全部命中出口，
出口名称可自定义；AND/OR 汇合合并分支结果，重复执行使用回边，恢复由显式 checkpoint 节点负责。
详见[配置契约](docs/design/blueprint.zh-CN.md)。

`scenario.evaluation` 独立声明指标目录。Evaluation 支持 `measure`、`check`、
`await`、`maintain`，最终报告可选。Action 完成不代表评测通过。
`ready_after` 等待订阅就绪，`stop_when` 对应同级节点逻辑完成，严格物理 tick 边界
仍不支持。原 Action 列表和 Blueprint 1/2 在入口拒绝；评测目录的版本独立管理。

只包含 Evaluation 与控制流的图使用 `plugin://fastsim/mission-evaluation`。
该入口复用 Mission 运行时，角色为 `data_consumer`，不要求控制服务、机器人绑定或
控制组；配置仅接受 `blueprint`，物理节点在接纳前拒绝。混合图继续使用
`plugin://fastsim/mission` 控制生产者入口。

蓝图运行设置位于 `plugins.mission.config.blueprint`：

```yaml
blueprint:
  inputs: {}
  require_evaluation_pass: false
  control_enabled: true
```

可选的 `artifact_directory` 指定绝对路径的可信输出目录；默认使用系统临时目录。
每次执行拥有新子目录、本地控制 socket 和最终 JSON 报告，报告事件提供路径、
摘要和大小。Socket 请求携带 Run、插件、Plan、Blueprint 和 execution 身份。
暂停派发、单步与取消不会改写冻结的 YAML。运行记录、编辑器布局和作者配置各自
保存；较大结果通过摘要引用和有界分页读取，最终报告保留完整值目录供离线查看。

物理节点根据实际 entity/joint 身份识别资源冲突。直接控制在每个 Motion 前读取
当前公开场景状态，取消后再次执行也使用实际起点。资源独立的分支可并发运行；
各分支执行自己的 Action 配方，并发 Action 不保证共用控制 chunk 或同步起步。
独立规划运动保留严格世界重校验，动态世界中的证据可能失效而导致失败。
配置式粒子发射器只能使用一次，直到显式 checkpoint 恢复回退其状态；普通回边不重置发射计数。
控制或效果无法证明已经结束时，整个执行终止。`checkpoint.before_node` 只支持
编译器证明为单条固定 Action 路径的启动恢复。显式设置默认关闭的
`checkpoint.allow_simulation_wait: true` 后，同一条静态路径也可以包含
`simulation_wait`。快照仍只在 Action 开始前保存和恢复；恢复时跳过前缀等待，
后缀等待保留原模拟时长和墙钟超时。等待不计入 Action 或 Motion 数。
分支、并发、循环、子图及动态工作流状态仍拒绝。恢复要求原 Plan、backend 和 world
一致；检查点后缀只是诊断回放，不能计作从初始化开始的全流程成功。运行中恢复使用 `kind: checkpoint`，
声明 `operation: save/restore`；只有恢复节点设置 `max_restores` 和 `exhausted` 出口。
参见[完整示例](examples/blueprint/checkpoint-recovery.yaml)。

不启动仿真器即可验证编写契约：

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/single-robot-parts.yaml --json
```

该命令验证图与指标语义，不验证物理能力、资产、碰撞安全或外围 FastSim Run 配置。

FastSim Mission 是一个可独立安装的 FastSim `control_producer` 插件。它只通过
FastSim 公共 `scenario.read` 服务读取不可变 Scenario，接纳
`scenario.behavior.task`，并通过公共 scoped 服务提交有界控制。连贯的实时 world
capture 必须显式开启，因此默认 direct-joint 路径不会承担 planning 或碰撞几何
capture 的额外开销。但任何带 `solver_profile` 的 Motion 都会强制使用
collision-aware planning capture。带 profile 的导航会在提交控制轨迹前使用 FastSim
标准 strict revalidation；带 profile 的 cuRobo `JointMotion` 与 `PoseMotion` 也会在
任何非静止手臂轨迹提交前使用同一公共 revalidation seal。

distribution 为 `fastsim-plugin-mission`，组件 URI 为
`plugin://fastsim/mission`。wheel 只发布 Core 要求的两组 entry point：
`fastsim.components` 与 `fastsim.plugins`。

Task 持有的求解器在 Mission 插件私有
`plugins.mission.config.solvers` mapping 中声明。原生导航 backend 默认允许后退和
原地旋转，因此通常不需要调整参数：

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      solvers:
        navigation:
          robot: g2
          solver: /path/to/solvers/fastsim_navigation.yaml
          motion:
            lock_joints: []
      robots:
        g2:
          model: /path/to/robot.yaml
          tool_frames:
          - tool
          limits:
            acceleration: 4.0
            jerk: 60.0
```

Motion 通过 key 选择该声明；目标是 captured world frame 下的绝对位姿：

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: navigate
      navigate:
        kind: action
        action:
          type: custom
          motions:
          - name: navigate
            kind: navigation
            solver_profile: navigation
            pose:
              x: 4.85
              y: 2.3
              yaw: 0.0
            robot: mobile_robot
          robot: mobile_robot
```

不存在导航 world 配置块。Mission 通过固定运行时策略从 captured world 派生机器人
垂向碰撞区间、costmap 尺寸、栅格化、footprint、时间参数化与 debug 输出；不存在
floor、costmap 或 footprint YAML。

若要诊断 direct Motion 或验收公共合同，仍可显式开启可选 world-capture 路径：

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      world_capture:
        enabled: true
        geometry: true
```

开启后，每个 direct Motion 都通过 FastSim 公共 `PluginClient` 捕获实时关节、entity、link、
articulation 和 frame 状态。`geometry: true` 还会捕获几何变换，并通过公共 batch 契约
以有界 bytes 解析摘要固定的资源。提交现有 direct joint Motion 前会重新验证同一个一次性 capture；
reset 或 world change 会 fail closed，不会提交旧命令。控制器收敛后，Mission 会再获取
一个 static capture，验证最终关节状态，并把观测值提交为下一 Motion 的内部状态。
该可选设置不会选择 solver，也不能关闭带 profile Motion 所必需的 capture。
任务中存在带 profile 的导航、cuRobo 或 attachment Motion，也不会把无关的 direct Motion
升级成 collision-aware capture；direct 路径是否捕获 geometry 只由
`world_capture.geometry` 控制。

Checkpoint 默认关闭，省略配置等价于 `{enabled: false}`，不要求检查点服务。
启用后，`before_node` 选择固定 Action 串行 success 路径中的节点边界。
并行、条件和依赖动态数据的图明确拒绝恢复。配置迁移后需要重建 Plan 和物理检查点。

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      checkpoint:
        enabled: true
        before_node: place-object
        path: /trusted/run-artifacts/before-place.fsc
        additional:
          - before_node: detach-object
            path: /trusted/run-artifacts/before-detach.fsc
```

Mission 会在每个已配置边界的空闲点保存 checkpoint。使用同一个 Plan 和其中任意 `.fsc`
启动时，Mission 会把恢复 identity 与配置路径匹配，跳过已经完成的 Action 前缀，保留原
motion ordinal，并根据该前缀重建显式 cuRobo payload 选择。边界名称和路径必须唯一，并按
Action 顺序排列。Core 策略仍会拒绝与 checkpoint 不同的 Plan。

## 带 profile 的原生导航

每个带 profile 的 Navigation Motion 规划前，Mission 都会获取一次连贯的
collision-aware planning capture（`C0`）。它选择能与运动机器人相互碰撞的真实
`collision` geometry，从障碍物集合中剔除目标机器人及其 attached payload，并
从它们完整的 captured collision assembly 派生 world-Z 查询区间。下界增加 0.1 mm
contact epsilon 以剔除支撑地板，上界增加 5 cm 余量；只有与该区间严格正重叠的障碍物
才会投影并栅格化为有界二维 `NavigationCostmap`。目标机器人的真实 collider 与 attached
payload collider 则转换到机器人局部坐标，组成 `MultiPolygonFootprint`。实际 moving
`COLLISION` 集合中的每个 polygon 在投影后都会与轴对齐的 5 mm 正方形执行精确
Minkowski sum，形成固定的 5 mm L∞ 安全包络；这是 Mission 运行时策略，不是配置字段。

Mission 通过 FastSim `0.1.0a20` 的公共 batch geometry resolve/read 契约获取由摘要固定
的 mesh resource。catalog 提供 identity、provenance、schema、byte size 与 digest 证据，
不提供 Mission 专用的 `local_bounds` 字段。Mission 校验规范化 resource bytes，解析受
支持的 mesh schema，并在自身内部计算投影和保守筛选所需的局部 bounds。校验后的原始
payload 存入有界 digest-keyed LRU。FastSim `0.1.0a20` 每次 capture 仍会发布完整 coherent
catalog、transforms、resource refs 与动态状态。独立的 `scene.geometry@2` API 已支持按 ID
读取 transform 与有界 delta，但当前导航链没有订阅该服务。Mission 按 ID 消费 capture 事实，
而不变刚体 mesh payload 只会按缓存
`resolution_key` resolve/read 一次；冷缓存且被选中的障碍在同一次 decode 中完成 metadata 与栅格化，展开后的
Python mesh 不会常驻。公共 planning catalog 已描述生效后的物理几何：provider 应用的
entity-root scale 已进入 collider scale、local/compound offset 与捕获的 world pose。
Mission 因而原样转发这些已校验事实，绝不会再次乘 locked Scenario scale。locked uniform
scale 事实仍作为 admission 一致性检查；无需新增导航 scale 或 bounds 字段。这些策略不会
修改 FastSim、UniRoboSim、solver 或 YAML 契约。

Mission 把这些不可变值推入选中的 `fastsim_navigation` session，并调用 Hybrid A*
规划器。cells、frame、分辨率和原点完全相同时复用已有 native 地图与 planner，但请求使用
新捕获的 map revision；内容或坐标定义改变时才重建 native 地图。
返回的 `NavigationPath` 会转成经过时间参数化的多帧 `ControlTrack`，不会再
压缩成一个 base-joint target。用户必须通过 `trajectory_limits[solver_profile]` 显式提供
每个关节的速度、加速度、加加速度上限和起点静止速度容差，不使用默认物理参数。
可复用的本地 Ruckig 模块保留规划器的直线、圆弧、Bezier 过渡和原地旋转段，将几何导数
计入加速度和加加速度。Navigation >=0.1.7 优先生成经过碰撞验证的平滑过渡；几何、空间
或可选优化预算不允许时，保留并报告停车点。Mission 在 C2 连续交界共享非零速度，直线段
按局部限制加速，在剩余的不连续交界或方向切换处停稳，按公共 target 的
`max_command_rate_hz` 采样。`motion_duration_s` 是最短执行时间，`motion_timeout_s`
仍是端到端预算。单位、位置边界、失败语义以及仅位置回放的限制见
[轨迹接口和配置](docs/interfaces/trajectory.zh-CN.md)。

Mission 在规划、debug 生成和控制交接期间保留并续租原始 collision-aware 规划租约
（`C0`）。计算结束后，通过公共规划权威接口直接复核同一租约，确认规划依赖未变，
取得新验证的 capture 和一次性 `PlanningSubmissionHandle`。Mission 快速比较当前底盘
位置及环绕后的朝向与算法起点（容差为 1e-6 m/rad），保留算法输出的完整路径几何，
只将 yaw 转换到当前关节的连续角度分支。

最终封存后不再修改首点，也不重复整条路径碰撞检查、网格栅格化或 focused delta-map
验证。算法的碰撞保证与未变的规划依赖绑定。依赖变化或起点偏移触发有界整轮重新规划；
只有官方确认未执行的 freshness 拒绝才重试同一计划的封存。其他 capture、solver、
authority 或 control 错误均 fail closed。成功、失败和取消时均关闭租约。规划、debug、
重试与控制器收敛共享一个端到端 `motion_timeout_s`。保留既有计时事件，其中该流程的
`focused_revalidation_ms=0`。

FastSim `0.1.0a20` 的 strict revalidation 会比较完整 planning publication；
`expected_motion_entities` 不会缩小该比较范围。如果无关事实在每次 handoff 都持续超出
容差，Mission 会在有界重试后 fail closed，且不会提交控制；选择性 geometry 读取不能
替代一次性 authority seal。

每次完整规划尝试都会在请求最终 authority seal 前原子写入独立 PNG，并立即发布
`mission.navigation.debug.attempt`（`final: false`），因此 stale 或被拒绝的尝试也保留
可定位证据。提交成功后，`mission.navigation.debug` 为同一文件发布最终证据
（`final: true`）。两个事件都报告绝对路径、SHA-256、byte size、图像尺寸及 map/path
revision。黑色表示 lethal obstacle occupancy；青色轮廓是沿路径抽样的机器人 footprint，
不是障碍物重影或运动历史轨迹。PNG 内嵌 metadata 还保留无损 zlib/base64 行优先 uint8 栅格及精确的圆形或多边形机器人轮廓，供离线导航复查；数据量受已有图像尺寸上限约束。metadata 包含 costmap origin、resolution、width
与 height。路径为
`<tempdir>/fastsim-navigation-debug/<sha256(run_id)[:16]>/mission-navigation-ordinal-<ordinal:08d>-attempt-<attempt:04d>.png`
（常见 Linux 环境中 `<tempdir>` 为 `/tmp`）。debug 在最终 authority seal 之前完成，不占用
最终提交的 freshness window；写图仍是无配置开关的强制、原子证据步骤。

导航尝试在成功与失败路径都分别报告 `world_build_ms`、`solver_plan_ms` 和
`debug_write_ms`。`solver_plan_ms` 测量 retained solver job 的墙钟时间（包含 costmap
应用、planner 调用及线程交接），在 debug 序列化前停止计时，并非纯 CPU/GPU 计算时间。
导航适配层在 `NavigationPath.diagnostics` 或 `NavigationError.diagnostics` 中保留原生
`PlannerDiagnostics`：`total_time_ms`、`search_time_ms`、`obstacle_heuristic_time_ms`、
`kinematic_heuristic_time_ms`、`collision_check_time_ms`、`analytic_expansion_time_ms`、
`smoothing_time_ms`，以及缓存命中状态、节点/碰撞/路径计数。原生分项保留毫秒单位，且可能
互相包含，不应与 Mission 墙钟总耗时相加。原生字段缺失时不输出该字段，不伪造零值。
这些原生字段属于 solver 返回值的 diagnostics，不是新增的 Mission 事件字段。

## 带 profile 的 cuRobo 手臂对齐

手臂规划和显式 cuRobo 附件切换都在保留的工作线程中应用求解器上下文并捕获对齐事实，
使事件循环能够继续发送心跳。取消时先请求求解器取消，并等待该线程退出，再关闭规划
租约。只有这两个同步步骤都成功后，才更新附件选择并发布 settled 事件。

Mission 在 cuRobo 规划尝试与 attachment Motion 之间共享有界的、已验证的**局部资源网格**
内存缓存。每次 capture 仍通过公共接口取得新的资源 batch，并在查询缓存前核验 batch
开放状态、descriptor、catalog 身份、内容摘要与解释方式。缓存按 Run、Plan、generation、
plugin、control session、authorization digest 和 environment 隔离；内容 key 包含 SHA-256、
representation、mesh schema 与轴约定。同一 batch 中匹配的资源引用只读取/解码一次。
热命中跳过资源字节读取与 mesh 解码，不跳过权限检查，也不在缓存中保留活租约。

LRU 最多保留 4096 项，Python 对象采用保守的 256 MiB 计费预算。超过预算的单个网格仍正常
处理，但不驻留缓存。solver 清理时释放缓存网格，包括失败和取消后的清理。

另一个逐 geometry LRU 使用 1 GiB 计费预算、最多 4096 项，保留局部形状、OBJ 物化结果和
世界坐标 alignment 网格。更大的预算覆盖同一几何的解码、缩放和投影副本。每次 capture
先取得全部仍驻留的缓存命中，再插入未命中项，避免大于缓存容量的场景在顺序遍历中提前
淘汰稍后需要的条目。内容不变则复用形状；世界位姿不变则复用投影顶点与内容摘要。一个障碍物移动时只重算
该障碍物，不重算静态房间。机器人/link 位姿、attachment 选择、碰撞过滤和 revision 元数据
仍来自每次新 capture。外部可访问的 OBJ 文件仍做流式字节摘要核验：热命中省略序列化和解析，
不省略文件完整性检查。两个缓存均在 solver 清理时释放，不保留活 capture 租约。

已加载几何的表面比较另有 256 MiB、4096 项的 LRU。每次尝试仍读取当前 checker，并核验
native ID、存储、尺寸和位姿。只有新读出的全部顶点、三角面索引、预期几何和比较容差均
完全相同，才省去重复的表面规范化。缓存只保存不可变的比较输入，不保存实时读回或准入
结论，并在 backend 关闭时清空。顶点投影还省去了逐点构造刚体变换和未使用的朝向，保持
相同的位置运算。

cuRobo adapter 还保留局部 mesh 物化 LRU（256 MiB、4096 项），以及计费不超过 256 MiB 的
一份详细输入场景。最近一次加载场景也受相同预算限制，内容相同时共享对象而不复制。
环境内容完全相同时，不因捕获时钟推进重新装载 native world。当准入 ID、
形状与 mesh 身份不变时，通过 cuRobo V2 公开的 `update_obstacle_pose` 只更新变化的
robot-root-relative 位姿，保留 native mesh slots，并清理 graph planner 的世界相关搜索缓冲。
机器人 root 移动可能要求更新所有已准入障碍的相对位姿，但不要求重新读取、解码资源网格。
topology、形状、准入集合改变或没有 pose-update 能力时沿用完整同步路径；局部更新失败则
拒绝并丢弃 solver，不静默切换同步策略重试。

attachment 几何和关节状态不变时，保留已拟合、上传的球集合，不重复 detach、拟合、上传；
仍读取当前 native 局部球和 FK，生成新鲜 attestation。数值 alignment、loaded-checker
readback 与 sealed submission 检查继续保留。没有关闭 artifact/visualization 或将其后台化，
也不会用猜测 delta 替代后端 capture。上述预算是保守的驻留对象计费，不是 RSS 上限；过大的
几何仍正常处理，但不缓存。

对于参与规划的移动底盘，Mission 在绑定 locked joints 和投影碰撞几何前检查 C0 关节状态。
有限的速度读数超过 0.02 SI/s 门限（x/y 为 m/s，yaw 为 rad/s）时，必须另有
以该确切 C0 或 C1 捕获为终点的已提交
位置观测窗口才能放行：至少覆盖 0.2 秒仿真时间、至少三个样本、相邻间隔不超过 1/30 秒；
每段观测位移速度不超过 0.02 SI/s，全窗 x/y/yaw 跨度不超过 0.0001 米/0.0001 米/0.0002 弧度。
观测缺失、身份变化和真实运动不能放行。诊断保留原速度读数，并记录位移证据的样本摘要。
每个动作拥有并关闭自己的有界观测 tick 订阅，唤醒时读取已提交场景状态，不创建场景增量流。
规划耗时较长时，C0 证据仅绑定原捕获状态，不能
代替独立的 C1 检查。C0 不合格时先关闭租约，再进入既有有界重试；物理驱动、碰撞检查和
sealed revalidation 保持不变。这是观测静止证据，不是连续运动证明。

FastSim cuRobo adapter 接纳指定 arm-role solver profile 的 `JointMotion` 与
`PoseMotion`。solver 声明位于 `plugins.mission.config.solvers`；Scenario Motion 只包含
用于选择声明的 `solver_profile` key。每个 `PoseMotion` 都只有一个 `target`：一个具名
根 `pose`，后接有限的 `trans` 列表。根 pose 的具名 candidate 集合在
admission 时冻结，并依据同一次 coherent planning capture 解析 `world`、`robot`、
`object`、`object_link` 或 `ee` frame。名称直接表达变换方向，例如
`world_to_place`、`place_to_cup`、`cup_to_ee`；相邻名称必须闭合，计算恒为
`world_T_next = world_T_current * current_T_next`。空列表就是直接 pose target。trans
可以是常量、绕自身 Z 轴采样自由 yaw，或通过 `from_object`/`to_link` 从同一次 capture
的实时 attachment 求相对位姿；最后一种不会读取 object 当前 world pose。target 计算本身
不选择 solver，也不声明被控 link；PoseMotion adapter 只把最终 pose candidates 交给 solver。

每个带 profile 的手臂 Motion 都会获取一次完整 collision-aware capture，并从中派生
world collision set、captured joints 与 solver root。root 来自 solver model 物理根 link
在 capture 中的 world pose；G2 split model 使用 `mobile_base_link`，whole-body model 使用
`base_link`，不会假定 Scenario pose 或 entity-root pose。cuRobo 接收 robot-root 坐标下的
world，因此 solver 内部 base 原点为 `(0, 0, 0)`。这个原点只是 frame normalization，
不是控制命令：base axis 会从 solver trajectory 排除，也绝不下发。

robot YAML 与公共 `CuroboConfig.locked_joints` overlay 声明在 cuRobo 中固定、因而不参与
优化的不可变关节名称集合。字段中的数值只是启动/回退值，并不要求 simulator 保持该
pose。overlay 会覆盖 file 中的同名项；cspace 外名称只有在 resolved URDF 能证明它是从
configured root 可达、非 fixed、无 mimic 的独立关节时才能加入。运行时不能增加或删除
这个名称集合。G2 whole-body profile 的集合包含 mobile x/y/yaw 与所选 gripper leader，
因此得到原生十二轴 upper-body layout（五个 body 关节加所选侧七轴手臂链）。验收 layout
以 backend 解析 overlay 后的 descriptor 为准，不会把 source YAML 中 raw cspace 声明的
长度当作规划轴数。

每次带 profile 的手臂规划尝试都始于同一次包含完整 articulation 状态的 coherent
simulator capture（`C1`）。Mission 会消费 resolved cuRobo model 声明的每根 axis：active
axis 构成 planner start state；每个非 carrier locked joint 的位置绑定为 cuRobo fixed
transform；有效 locked positions 改变时，才在 materialize geometry 前重建原生 robot model
与 solver cache。有效值完全相同时复用模型，不新增容差来忽略真实关节运动。这是
FastSim adapter 的内存内操作，不需要修改第三方 cuRobo。simulator 中刻意未纳入 cuRobo
model 的独立关节只保留在 capture 中，不会被静默提升为 lock。当前 G2 profile 的八个车轮
转向/滚动关节属于这类 model-excluded axis；轮子由固定在 `mobile_base_link` 上的四个碰撞
球代理表示。embedded carrier x/y/yaw 是另一例外：其求解值在重定位后的捕获坐标系中为 `0.0`，物理位置保持捕获值，
复核允许最多 `0.001` SI 漂移，实测速度须在 `0.02` SI/s 以内。其他 captured locked
joint velocity 必须有限，但只作为诊断，因为 PhysX/TGS 可能为位置稳定的关节报告非零
瞬时速度。随后 Mission 针对 `C1` 绑定的有效 lock map 发布
`mission.curobo.locked_state.verified`。sealed `C2` capture 不会刷新该 map 或重建 model；
它只校验每个 locked joint 相对其 `C1` 值仍处于固定 `5e-4` SI position 包络内，并把
观测到的 `C1` 到 `C2` secant drift 投影一个最小 target command interval，要求仍处于
同一包络。这证明的是 handoff envelope，而不是整段 trajectory 的物理 hold 合同。当前
production 路径仍不支持未经认证的 periodic carrier lift。该 Mission
手臂路径不会调用通用 projection/restoration 的 periodic lift 或 turn 代码，因此其单测
不能作为 production `+/-pi` 或多圈能力证据。

如果后续 sealed capture 中的非 carrier locked position 超出已绑定模型的包络，Mission
会丢弃尚未下发的规划，通过已有的有界 stale-capture 重试重新采集物理状态、绑定并规划。
固定容差、carrier 检查、同一时刻矛盾和非法状态拒绝保持不变；重试耗尽时失败，不下发
过期轨迹。规范碰撞表面校验在每次调用内只量化一次被引用的顶点，保留 float32 语义、
winding 和原有摘要。

capture 不会预先应用配置半径。它在 collision filter 与运动 robot/payload exclusion
之后，闭合 FastSim 公开 composed-Stage collision capture 暴露的完整合格
`COLLISION` geometry 集合；这条路径不是 legacy `UsdHelper` Stage 扫描。只有 cuRobo materializer 应用
强制的 `world_filter_radius: 3.0`：当 collider 的 conservative shape bound 与以 captured
cuRobo solver root 为球心、半径 3 m 的闭合三维球相交时才接纳。随后，如果整个
collider 相对 captured native robot-entity root 的已验证最高点小于等于 `+0.15 m`，
则整项省略。这个固定的 15 cm 支撑地板阈值不可配置；跨过该平面的 collider 会完整
保留。只有这项 maximum-Z 判断使用 native root；obstacle pose、半径过滤、运动学和
goal 仍以 solver root 为参考。materializer 的 admitted 与
excluded ID 集合互斥，二者并集必须精确等于 captured expected set；不存在静默丢弃或
第二次半径筛选。

cuRobo v2 不会在这条 Scene 路径中加载 analytic primitive bucket。因此 cuboid
保持原生 cuboid，sphere、cylinder 与 capsule 则以确定性的保守外包三角 mesh
提交，而不是会缩小几何的内接近似。native-mesh signature 把每个 `collision_id`
与 shape 内容、scale 和 source identity 绑定；任一项变化都会重建 cuRobo 按名称键控的
Warp mesh cache，而只改 pose 可以复用缓存。Mission 会先同步并 attest 这份
materialization，再由 Mission 私有、版本锁定的 checker-data adapter 冻结同一 solver 的
active collision slot 与 Warp BVH，并立即转换成 Mission 自有的 `WorldMeshProjection`。
任何 cuRobo snapshot 类型都不会越过 backend 边界，`CollisionWorld` 仍是规划中心数据结构。

payload collision 同样只由中心 `CollisionWorld` 与 `RobotAttachmentState` 事实驱动。
对于一个已 attach 的 payload，Mission 保留其完整 captured collision geometry，将其从
environment obstacle 集合排除，并调用 cuRobo 公共 `fit_spheres_to_mesh` 与
attachment-manager API。`attached_object_sphere_budget` 是正整数的显式拟合预算与 native
slot 配额；robot 文件声明 `attached_object` extra link 时默认值为 16。cuRobo 实际返回的
active sphere 可以少于预算。Mission 校验精确实际数量、有限正半径、link-local readback、
公共 FK 与 sphere-set digest；coverage、surface gap、protrusion 和 volume metric 只作为
证据记录，不设置全覆盖阈值。实际数量超过容量时会拒绝，不会截断。

`attached_object_sphere_fit_type` 默认是 `fast`。选择 `bounded` 并设置
`attached_object_max_protrusion_m`，可要求 cuRobo 公共拟合 API 返回完整体积覆盖与
外凸距离上界证明。该上界与 `attached_object_max_bottom_protrusion_m` 都必须大于
`1e-5` 米，并采用两者中较严格的上界。底部上界接受 [0, 0.015] m 内的有限数值，
默认仍为 0.002 m。显式增加该值允许更多物体局部底部突出量，不改变接触容差或
碰撞检查。Mission 拒绝缺失或不一致的证明，不把采样
质量指标当作全覆盖证明。此可选模式要求 cuRobo 提供 `SphereFitType.BOUNDED`，
可能需要更大的显式球容量；不支持的几何与容量不足会明确失败。现有 `fast` 配置
保留原行为。

每次调用 planner 前，Mission 都执行 fail-closed 的固定 alignment gate。它比较精确的
model/layout 与 joint-state digest、原生 FK link pose、全部配置 collision sphere，以及
每个 admitted mesh 的 world 坐标。四元数角差使用稳定的差/和 `atan2` 公式，使相同旋转
及其符号相反的等价四元数在归一化存在舍入误差时仍得到零角差。附着变换身份阈值仍为
1e-9 m 和 1e-9 rad；真实差异超过原阈值仍然拒绝。不可配置的阈值为：root 1 µm/1 µrad，link
2 mm/0.5 度，sphere center/radius 2 mm/1 µm，obstacle vertex 1 mm；obstacle ID 与
source-asset digest 必须精确相等；collision geometry 先在 materializer 与 loaded checker
之间以每坐标 1 µm 的边界闭合 oriented float32 surface。loaded pose 的平移对每个
obstacle 独立使用 L∞ 上界
`32 * float32_ulp(max(1 m, max(abs(expected_position))))`，姿态角仍限制为 1 µrad。
alignment event 会逐 sample 记录平移误差的 p50/p95/p99/max、各轴/L2/角度最大值、
阈值范围，以及最差 object 的 delta、position scale、float32 ULP、multiplier 和最终阈值。
vertex ID、face 顺序、同向重复面以及 cuRobo `process=True`
的 vertex 合并不影响该 identity；反向 winding 仍不同。world-space 比较再使用对称
1 mm nearest-surface gate。loaded world content digest 是证据；它与 source-world digest 不等及
raw indexed-topology 差异只是 diagnostics。G2 左、右验收 profile 各包含 154 个机器人基础
collision sphere 和八个规划 axis（七个手臂关节加对应 inner-gripper joint）；alignment
sample 还会包含实际 active 的 attached-payload sphere。Mission 通过公共 visualization
API 发布每个 sample 及其 overlay，并发布仅在状态转换时触发的 alarm：首次拒绝立即告警，
连续三个 accepted sample 后才报告恢复。

FastSim 公开 composed-Stage collision capture 与 materialize 给 cuRobo 的 world 都保留
完整的索引三角 surface；送入 solver 的几何没有被转成线。最终证据来自实际
loaded collision checker，不是用 materializer 输入重建。公共 overlay 直接使用
resource-backed mesh instance 显示 admitted 碰撞体，并以共享 unit-sphere resource
实例化机器人和 attached payload 的实际 collision sphere；不再绘制 mesh/球线框、
root 坐标轴或 link-error 线段。`world_filter_radius` 的闭区间与对象保守 bound 有交集时
保留对象；完全位于 bound 外的对象不会进入 loaded checker、数值校验或实体 overlay。
alignment 使用内存中的 loaded-checker facts 和固定数值 gate。Mission 保留 sample
事件、content digest、metric、alarm 和实时实体 overlay；不再导出离线碰撞 PLY、
object manifest 或预览 PNG，也不再发布 `mission.curobo.alignment.artifact`。
alignment observation 完成后即可进入规划，不再经过离线导出阶段。

同状态请求通过 gate 后仍会真实调用 cuRobo v2 planner；Mission 校验返回的每个
waypoint 都保持 captured state，并在不提交控制的情况下记录成功。对于非同状态 cspace
或 pose plan，Mission 会严格 revalidate planning capture，把精确多帧手臂
`ControlChunk` 与所得 one-shot `PlanningSubmissionHandle` 绑定，通过 scoped control
session 提交并要求 controller convergence。frozen profile 不提交物理 base control。
当 backend 的 effective model 自身把完整 manifest `(x, y, yaw)` carrier 作为有序前缀时，
这些轴无需额外 Mission 权限开关即为 active。Mission 会把 captured 物理底盘重锚成
cuRobo 请求中的 `(0, 0, 0)`，再把返回的 SE(2) 采样恢复为物理关节坐标，并把底盘与其余 model axis 放进
同一个原子 `ControlTrack`。stale handoff evidence 只在固定界限内重试；其他 authority、alignment、trajectory
或 control failure 均 fail closed。
mobile-manipulation 与 navigation group 的重叠轴只支持在一个 Mission execution 内串行
复用；Run 不得再把这些物理别名轴授予另一个并发 control producer。

配套 G2 验收矩阵精确包含四份配置：`split_left.yml`、`split_right.yml`、
`whole_body_left.yml` 与 `whole_body_right.yml`。split profile 使用原生八轴 group；
whole-body profile 使用上述最终有效的原生十二轴 upper-body group，并把 mobile x/y/yaw
锁为零、把所选 inner-gripper leader 锁为 `-0.7`；Mission resource group 与最终原生
descriptor 精确一致。四个验收 profile 都保持 frozen carrier，且不下发任何物理 base
control。G2 资产矩阵另外加载 `base_navigation.yml` 与
`mobile_manipulation_left.yml` / `mobile_manipulation_right.yml`，分别暴露三轴活动底盘
和十轴底盘加单臂 layout。只有 resource group 与 backend effective descriptor 精确
匹配时，Mission 才接纳它们；不再需要 `planned_carrier` 配置。部分、乱序、被锁定、非 SI 或非前缀
carrier 均 fail closed。当前 production 路径也拒绝未经认证的 yaw branch 跨越与完整转圈，
不声称支持通用 periodic projection。现有 `run.yaml` 仍是导航 demo，特意保持不变。当前 checkout 中的
第三方 cuRobo 已在 Warp 1.13 兼容边界更新：旧的
`wp.torch.device_from_torch` 调用已改用公共
`wp.device_from_torch` API，CPU 与真实 CUDA mesh-cache 回归均已通过。这已
解除当前 checkout 中该项具体依赖 blocker，但不等于声称 G2 十四个 matrix case
已全部端到端通过。把 Scene 转为 OBB、关闭 mesh collision 或静默丢弃 mesh 仍是
不可接受的降级，因为它们都会削弱 collision 与 alignment contract。

导航、CuRobo 重锚和通用投影共用求解器无关、不可变的
`task.planar.PlanarMapping`。映射保留其余关节列，并使用固定锚点旋转位置导数。
角度策略仍然显式区分：导航连续展开 wrapped 采样；CuRobo 产品路径要求**每个**采样
相对捕获起点的 yaw 差均不超过 pi（加校验容差），同时拒绝相邻采样跨分支。
因此，即使终点回到起点，中途转一整圈再转回的轨迹也会被拒绝。
通用投影仍保留显式周期转圈意图契约，这不代表 CuRobo 产品路径开放了整圈能力。
重锚保留 `simulator_alignment` 中的原始物理观测，派生比较视图单独存于
`projected_alignment`，由 `planning_alignment` 显式选取；已经重锚的捕获不能再次重锚。
捕获原点的 x/y/yaw 统一使用精确正零，防止朝向相关的负零在重新应用捕获锁定值时改变模型身份。
其他关节值及变换后的导数保持不变。

## 唯一 Scenario 结构

对于已单独验证的负载拟合，cuRobo profile 可用
`config.attached_object_sphere_clip_planes` 将精确碰撞物体 ID（例如
`objects.mug_a`）映射到 `[[nx, ny, nz], offset]`。法向量必须为单位向量，
坐标位于组装后的负载网格局部坐标系，长度单位为米。仅指定物体会收到 cuRobo
公共拟合接口的 `clip_plane` 参数；其他物体保留默认拟合。这只改变几何近似，
不改变环境碰撞检测或负载接触权限。使用前必须验证网格覆盖和净空。当前固定版本
的原生拟合器会在 offset 上增加 0.02 m 的向内裁剪余量；配置值原样传递，
因此它本身并非最终球面边界。
此配置要求使用默认 MorphIt 拟合，不可同时指定固定球半径。

`behavior` 只包含 `task`，其值是平铺的 `mission-blueprint/3` 图。
原 Action 配方和参数放在 `kind: action` 节点的 `action` 字段中。

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: close
      close:
        kind: action
        action:
          type: custom
          motions:
          - name: close
            kind: joints
            joints:
              joint1: 0.0
              joint2: 0.0
            robot: arm
          robot: arm
```

FastSim 要求 `behavior` 是 mapping，并把它锁进 ExecutionPlan。Mission 会拒绝
未知的 `behavior` 字段和空 Task 列表。

物理 attachment 与 cuRobo attachment 是两个独立 Action。它们严格在 Task 中作者写下的
位置执行，Mission 不强制两份状态同步：

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: physically-attach-dish
      physically-attach-dish:
        kind: action
        action:
          type: custom
          motions:
          - name: change
            kind: physical_attachment
            operation: attach
            object: dish
            link: ee
            robot: g2
          robot: g2
        next:
          success:
          - add-dish-to-curobo
      add-dish-to-curobo:
        kind: action
        action:
          type: custom
          motions:
          - name: change
            kind: curobo_attachment
            solver_profile: left_curobo
            operation: attach
            object: dish
            robot: g2
          robot: g2
```

object 名称只能通过锁定的 Scenario alias map 解析。物理 `link` 同时支持声明过的语义
frame 名称和直接 authored link 名称。Mission 派生确定性的 command 与
attachment ID，调用已授权的公共 `scene.command` 服务，再用更新的 coherent capture
校验已 settle 的 scene/geometry attachment record；物理 detach 不写 `link`。cuRobo
Motion 没有 `arm` 或 `link`，原生 attachment link 由所选 solver 配置持有。运动学 Motion
与 FluidMotion 都会拒绝 `attachment` 字段。

用水杯视觉打水是独立的 `fill` Action。精确配方为
`pose:pre_fill? -> pose:fill -> fluid:dispense -> pose:retreat?`。必需的
`fill` Pose 负责定位；必需的 `dispense` FluidMotion 随后作为独立有序步骤执行，
再进入已声明的 `retreat`：

```yaml
- name: fill-cup
  type: fill
  robot: mobile_manipulator
  motions:
    pre_fill: null
    fill:
      kind: pose
      robot: mobile_manipulator
      ee: left_tool
      solver_profile: left_curobo
      target:
        name: world_to_ee
        pose: {source: inline, frame: world, data: [...]}
        trans: []
    dispense:
      kind: fluid
      verification: visual_only
      renderer: visualization_overlay
      source:
        kind: entity
        entity: faucet
        position_m: [0.0, 0.0, 0.8]
        direction: [0.0, 0.0, -1.0]
        inherit_velocity: false
      fluid: water
      rate_ml_s: 40.0
      volume_ml: 24.0
      seed: 23
    retreat: null
```

物理 `particle_emitter` 的出口和全部物理参数属于 FastSim Core 的锁定 Scene 声明；
Mission 的 `dispense` FluidMotion 除通用的 `verification` 和 `renderer` 外，只保留精确的
fluid/emitter 引用：

```yaml
scenario:
  scene:
    fluids:
      water:
        use: fluid://water
        emitters:
          fill_cup:
            bind:
              entity: faucet
            position_m:
            - 0.0
            - 0.0
            - 0.8
            direction:
            - 0.0
            - 0.0
            - -1.0
            flow:
              rate_ml_s: 40.0
              speed_m_s: 0.35
              spread_radius_m: 0.006
              spray_half_angle_deg: 6.0
            limit:
              volume_ml: 24.0
            trigger:
              mode: manual
            enabled: false
            seed: 23
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: fill-cup
      fill-cup:
        kind: action
        action:
          type: custom
          motions:
          - name: fill
            kind: pose
            solver_profile: left_curobo
            target:
              name: world_to_ee
              pose:
                source: inline
                frame: world
                data:
                - '...'
              trans: []
            robot: mobile_manipulator
            ee: left_curobo
          - name: dispense
            kind: fluid
            verification: visual_only
            renderer: particle_emitter
            fluid: water
            emitter: fill_cup
            robot: mobile_manipulator
          robot: mobile_manipulator
```

FluidMotion 的 effect 字段与 `kind` 同级，不存在 `effect` 包装层，也不再接受
`special.liquid`。FluidMotion 没有 `arm`、`solver_profile` 或 `attachment`；流体发射既不
提交运动学 target，也不改变 attachment 状态，因此封闭 codec 会拒绝这三个字段。在
`fill` recipe 中，adapter 从必需且先执行的 `fill` Pose 派生内部 capture target；该 Pose
仍照常声明自己的 `arm`。旧 `receiver` 字段不属于任何 renderer 的封闭 schema，必须
拒绝。`renderer` 必须显式
填写，不存在隐式回退。`visualization_overlay` 通过 FastSim 公共
`visualization` 服务显示纯视觉水流；`particle_emitter` 则使用公共 `fluid.emitters`。
overlay 只接受 `volume_ml` 或 `duration_s`，不接受 `particle_count`；volume 会按
`volume_ml / rate_ml_s` 换算为显示时长。Mission 会在 prepare 阶段编译并检查该计划的
预算；显示时长大于或等于 `motion_timeout_s` 时，会在任何 control 或 effect-service
副作用之前拒绝。其 `fluid: water` 只是语义标签，不是 Scenario 液体 alias。Mission
只从锁定 Scenario 解析可选的 entity/link source。由于
overlay 是静态点层，entity/link source 必须显式设置 `inherit_velocity: false`；作者配置的
`spray_half_angle_deg` 会在固定边界内扩大水流的横向散射。

overlay 会在新鲜 capture 的静态 source frame 中发布一条有界、由请求摘要确定的点流，
要求
publish 回执完整且无丢失，在有界时钟内保持显示，再凭严格 clear 回执清除完全相同的
primitive。它不会申请 `fluid.emitters`、创建粒子、消耗 reservoir，也不声称流体落点或
任何容器的接收量。取消或失败会先 drain 正在执行的公共调用，并尝试清除同一 primitive，然后
继续传播原始异常。

使用 `particle_emitter` 时，Mission 在 `prepare` 阶段只从锁定的
`scenario.scene.fluids` 声明解析 `fluid + emitter`；Action 中内联的 source、flow、limit、
trigger 与 seed 会被拒绝。被引用 emitter 必须位于启用的 fluid 上，且为 disabled、manual、
不绑定 reservoir、使用毫升流率，并且恰好声明一个有限的 volume、duration 或 particle
limit。一个 Task 最多引用同一 configured emitter 一次；同一 Run 内的 Mission 实例还会
持有进程内排他 claim。稳定的 Mission `operation_id` 与 Core 物理 `emitter_id` 分离，其
摘要同时固定 Plan/Scenario identity 与 canonical declaration。

`emitter: fill_cup` 是 `scenario.scene.fluids.water.emitters` 下的声明 ID，不是触发时间。
configured emitter 保持 `trigger.mode: manual` 和 `enabled: false`；Mission 只有在有序执行
到 `dispense` Motion 时才调用 `set_enabled(true)`。如果按时间限制出液，应在 Scene 声明
中填写 `limit.duration_s`；也可以改用 `limit.volume_ml` 或粒子数量限制，但必须且只能有
一个有限 limit。

Core 在 generation 启动时创建 configured emitter，因此 Mission 依次执行 `status`、
使用必需 `fill` Pose 派生的内部 target 执行 fresh static source identity/frame capture、
`set_enabled(true)` 和 status polling，绝不会
在该路径调用 `start`。首次接管必须看到零计数、不出水的 `PAUSED`。新鲜 capture
只证明 configured outlet 的 entity/link source 有唯一 authored identity 和稳定 source
frame；Core emitter 的 `bind` 表示该出口 source，不是 receiver。Mission
在发布 `mission.liquid.requested` 并同步激活同一物理 emitter 时保持 capture lease 打开。
Core reset 后只允许把新的零计数 `PAUSED` generation 重新接管；其他未拥有或 identity
不一致的状态会被拒绝，且不会被修改。

requested、started、settled、failed 与 settlement-unknown 事件保留 renderer/evidence
mode、Action identity/ordinal、FluidMotion identity/global ordinal、请求摘要、capture
identity、generation/tick 和 source identity，不携带 receiver 或 attachment identity。
每个 particle-emitter 事件都显式设置 `claims_particle_state: true`，因为公共
emitter 状态与计数构成粒子状态证据；同时保持 `claims_reservoir_state: false` 与
`claims_received_volume: false`。overlay 的 started/settled 还保留完整 publish 回执，
settled 保留 clear 回执，且 overlay 事件的三项 claim flag 均为 false。对 particle
renderer，取消或失败会先重新核对 configured identity，再调用
`set_enabled(..., false)`。已验证的 `PAUSED`、不出水状态会保留计数，使同一 generation
仍可重试；只有同一已验证 emitter 在 pause 后仍出水时，才把 `stop` 用作二级 containment。
identity 或 generation 证据未知时不会继续修改。失败事件会携带物理 `emitter_id` 与最佳
可信计数；失败事件发布是 best effort，绝不会覆盖原始取消或执行异常。

当前公共 capture 与 fluid-emitter 服务没有可传给 `set_enabled` 的共享 authority token。
保持 fresh capture lease 打开并同步激活，可关闭 Mission 层面的 await 级 TOCTOU 窗口，
但无法从形式上排除另一个独立写入者在 capture 校验与激活之间并发修改 source identity；真正
的跨服务原子性仍需要未来的 Core authority-token 扩展。Mission 的进程内 claim 也不能
替代 Core claim/lease；当非 Mission 消费者可能控制同一 emitter 时仍需扩展 Core 契约。

`visual_only` 是有意限定：overlay 只证明 developer visualization 已被接受并清除，
emitter 计数也只证明有界视觉出水；二者都不能证明流体落点、容器关联或接收体积，这些
均不属于 FluidMotion 契约。原有
`pour` 仍只是 pose 配方，不是 FluidMotion 的别名。

## 已完成的 FastSim 对接

- 静态 `fastsim-component/2` catalog 与摘要校验的 component index；
- 符合 `fastsim-plugin-runtime/1` 的 installed `PluginFactory`；
- 正式 `prepare/start/stop/close` 生命周期；
- 精确校验锁定的 Scenario identity，并读取 `scene`/`behavior`；
- 使用编译期生成的动态 robot/articulation binding 与 scoped control grant；
- 必需的 `control`、`control.targets`、`event.publish`、`run.lifecycle`、
  `scenario.read` 公共服务，以及 catalog 中可选、但在 Motion 选择 solver 后按需
  必须可用的 `fluid.emitters`、`planning.capture`、`scene.command` 与
  `visualization` 依赖（`particle_emitter` FluidMotion 需要 `fluid.emitters`，
  `visualization_overlay` FluidMotion 与带 profile 的 cuRobo 手臂 alignment 需要
  `visualization`）；
- 从锁定后的 Scenario pose 与初始关节状态建立确定性的直接 Motion 状态，并用权威
  control-session context 提交每一个 `joint.position@1`；
- 每个运动学 Motion 必须到达控制器收敛终态并完成 postprocess；每个 FluidMotion
  必须取得有界 renderer settlement，之后才能显式完成 Motion/Action 并进入 Mission
  终态收尾；
- 公共 planning capture：包含实时 joints、scene/link/articulation 状态、frames、
  geometry transforms、有界资源读取、SHA-256 校验、revalidation 和带 planning
  authority 的 control submission；direct Motion 可选，带 profile 的导航或手臂求解
  则强制使用 collision-aware capture；
- 实时 collision projection、原生 Hybrid A* 规划、确定性 debug evidence 与多帧
  navigation control；
- 带 profile 的 cuRobo `JointMotion` 与 `PoseMotion`：执行原生 v2 cspace/pose 规划、
  固定 world alignment gate、公共 overlay、strict planning revalidation，以及针对非静止
  结果的 sealed 多帧手臂 control；
- 通过公共 `scene.command` 执行独立的物理 attach/detach Motion，并在
  `mission.motion.completed` 前用权威 collision-aware capture 校验完整 attachment record；
- 执行由 `fill` 组合的类型化纯视觉 FluidMotion emission，并显式选择公共 renderer：
  严格 publish/hold/clear 的 `visualization` overlay，或先 PAUSED 预留、再通过静态
  source capture gate 激活的 `fluid.emitters` 操作；两种模式都在可选 retreat 或
  Action 完成前结束；
- 发布有界的进度、capture 和终态事件，供应用通过公共接口验证完成状态；
- 通过 `run.lifecycle` 精确提交一次终态请求：所有 Action 与资源清理成功后提交成功，
  执行无法完成时提交失败或取消；
- 由 Host 追踪的后台执行、有界 timeout、取消与清理。

joint 与 navigation Motion 都可以在不带 solver profile 时直接到达 control。直接导航
会把 world `x/y/yaw` 目标映射到唯一一个由 Manifest 声明的 holonomic
embedded-base group，不执行避障规划。带 profile 的导航则执行上面的 collision-aware
Hybrid A* 链路。只有控制器已收敛并通过后处理的 segment 才会推进 Mission 内部状态。
无法支持的 Task 内容会在 `prepare` 阶段明确失败，绝不静默降级。

## FastSim Core 仍缺的接口

当前公共插件接口仍未提供：

- planner 发现与锁定后的 planner grant；
- 通用 Task/pose resource grant；
- dynamic plugin 的 object binding。

Mission 会把这些剩余情况报告成明确的 admission failure。inline 带 profile pose 规划、
sealed cuRobo 手臂提交与 attachment mutation 不依赖上述缺口：Mission 持有所声明的
UniSolver session，使用 Core 标准 planning submission handle，并且只通过已授权的
`scene.command` 服务执行物理 attachment Motion。原生带 profile 导航路径保持不变，也不依赖
Core planner grant。

## 安装与验证

使用 Python 3.11 或 3.12，并安装 FastSim `>=0.1.0a27,<0.2` 与 Producer Kit
`>=0.2.8,<0.3`：

```bash
python -m pip install .

# 一并安装 fastsim-navigation 和本地 Ruckig，以使用带规划器的导航。
python -m pip install '.[navigation]'

fastsim plugins list examples/scenario.yaml \
  --registry examples/robot-index.yaml --offline --json
fastsim plugins diagnose examples/scenario.yaml \
  --registry examples/robot-index.yaml --offline --json
```

源码验证：

```bash
python -m pip install -e '.[dev,navigation]'
python -m pytest -q
python -m ruff check src tests
python -m mypy --config-file pyproject.toml src/fastsim_plugin_mission
python -m build
```

`examples/` 中的 robot 只有用于发现与编译的 metadata，不是 backend 可加载的物理资产。

## Blueprint 编辑器

[`editor/`](editor/README.zh-CN.md) 中的独立前端使用 React Flow 画布和 YAML 文档层
进行作者编辑，通过包内的本地 HTTP bridge 完成校验、条件保存与已有执行的调试。
使用 `isaac6` 中的 Node/npm 构建后，通过 bridge 的 `--assets` 选项提供
`editor/dist`。[编辑器指南](editor/README.zh-CN.md) 说明 workspace/run 根目录、
会话 URL、文档与布局冲突处理，以及公开 Mission 控制和本地历史报告的使用方式。

编辑器连接已启动的 Run，不启动新 Run、不恢复 checkpoint，也不将修改后的草稿
应用到正在运行的冻结定义。

常驻求解器与世界增量更新详见 [Mission 缓存生命周期](docs/reference/cache-lifecycle.zh-CN.md)。

可选 GPU 碰撞计算使用 `wholebody-gpu` extra，并在 `wholebody_qp` profile 中设置
`config.geometry_backend: cuda`。Mission 继续传递相同的捕获数值，默认仍为 CPU。
详见 [GPU 几何选项](docs/reference/revolute-door-motion.zh-CN.md#gpu-几何选项)。

设置 `plugins.mission.config.debug_draw: false` 可关闭 cuRobo 对齐调试几何的发布和清理（默认 true）。对齐校验、失败拒绝和告警事件仍然有效，仍需 visualization 服务。该开关不影响流体覆盖效果或场景渲染。

部分关节终点目标、显式自由关节和有界采样见 [关节与导航 GoalSet](docs/reference/goalsets.zh-CN.md)。

## 树形手臂规划器与闭环夹爪

要求 FastSim >=0.1.0a44。使用 profile 的手臂规划从 `scene_catalog.point_closures` 按目标实体选取闭环，并取各约束 `coupled_joint_ids` 的并集，拒绝独立移动这些轴。cuRobo 捕获路径还要求所有耦合轴都进入从现场捕获的关节锁定集合，随后才绑定模型。闭环夹爪仅驱动实际执行器，其余连杆保持被动；改变开口使用单独的直接夹爪动作。这支持夹爪保持姿态时的手臂规划，不代表支持同时规划非线性夹爪运动。

原生 cuRobo MotionPlanner 适配器会将 `MotionPlanOptions.timeout_s` 传给位姿、
关节及姿态规划；多个候选位姿组合共享同一请求预算。原生 `TimeoutError` 映射为
不含轨迹的 `PlanStatus.TIMEOUT`，不会被归类为几何不可行。这要求 cuRobo 提供支持
预算的规划接口。检查在原生工作分段之间执行，不能抢占正在执行的 CUDA 操作。

取消仍会丢弃晚到的手臂轨迹。取消错误消息保留底层调用结束后的状态、规划耗时、超时原因或后端异常，避免取消流程抹掉失败原因。

导航时间参数化先预留末端保持所需的帧数。仅在采样帧预算不足时，Mission 才会
按最大指令频率的有界整数分频重新计算解析轨迹时间律。几何路径、扫掠步长、速度、
加速度、加加速度、时长和控制帧数限制仍然生效；时长或其他规划失败不会放宽约束重试。

## 在线原子任务和批次评测（0.1.26）

任务数量、指标、相机通道和批次输入由YAML配置。已有 `mission_evaluation` 实例支持原子完成锁存、
控制器失败保留已完成得分、逐原子/整条的实时均分与成功率、相机页面、JSON/CSV、结果图片与完整视频。
实现均位于 `fastsim_plugin_mission.evaluation`，不需要独立评测包。

安装 `fastsim-plugin-mission[evaluation-video,evaluation-dashboard]` 后运行
`fastsim-mission-evaluate run evaluation-batch.yaml`，自动启动 `http://127.0.0.1:8766/` 实时画面。
每条结束都自动保存与实时页同模板的 `dashboard.png` 和内嵌数据的 `dashboard.html`，
批次根目录还保存最终结果图和离线页面；结束后网页服务继续保留。
完整配置、数据路径、判定规则和产物说明见[在线原子评测文档](docs/atomic-online-evaluation.zh-CN.md)。

双手分别持物的规划碰撞使用独立的 `attached_object_*` 槽，单臂规划也保留另一侧物体。
登记与移除仅改变规划负载，不创建物理 attach，详见[双手独立规划负载](docs/reference/planning-payloads.zh-CN.md)。

同锚点组合规划负载需显式启用 `compound_payloads: true`，默认关闭，详见
[同步运动的规划负载](docs/compliant-connections.zh-CN.md)。它不创建物理连接。

`preserve_direct_joint_reference` 默认 `false`。开启后，无 profile 且使用
`completion: all_frames_applied` 的普通 `joints` 动作，显式指令轴从本会话上次完整
确认的驱动目标开始，避免突然卸载接触压缩的夹爪。首条指令使用实测起点；捕获位置、
保持轴与物理边界仍权威。不完整、无效或应用情况不明的参考被拒绝。手臂规划、导航
和专用物理释放路径不变；该选项不构成抓持约束或力覆盖。

`attached_object_max_protrusion_overrides` 按精确物体 ID 指定更严格的 bounded
拟合外扩界限（米），须大于 `1e-5` 且不超过两项全局外扩上限，同时收紧上下界并进入
缓存标识，不放宽碰撞准入。`attached_object_sphere_budget_overrides` 为物体指定
不超过实际槽容量的拟合球预算；未指定时沿用全局预算。rim 仍要求 4–50 球。

位姿动作可选 `stationary_contact_links`，列出精确机器人连杆名。需配套原生 cuRobo
接口，仅保持捕获到的已有接触，初始穿透上限 2 mm，球几何在 IK 和轨迹中保持固定，
数值容差 `1e-5`。其他碰撞仍检查，默认空列表保持旧行为。允许与不相交的 start
离开接触组合；拒绝 end/both、withdrawal、关节动作及不支持的后端。此能力仍需手机
插接物理验证，不保证完整任务成功。

捕获的资产碰撞过滤元数据进入世界与载荷摘要。仅显式启用求解配置
`preserve_authored_payload_collision_filters: true` 时，才通过 cuRobo 公开接口
过滤声明的载荷球与环境障碍对；其他机器人球仍检查同一障碍。默认 `false` 保持旧
碰撞策略。释放与回滚清理豁免，组合拟合内过滤不一致会明确拒绝，缺少必要接口也失败。

可选 `position_tolerance`（米）、`orientation_tolerance`（弧度）原样传给公开
`MotionPlannerCfg.create`；省略保持原生默认值，显式值须有限且为正，不支持时拒绝。
这是规划终点容差，不保证物理跟踪或插接。`arm_capture_stale_retries` 可设 0–16，
限制每次带 profile 手臂规划的重新捕获次数；2 表示初次加两次重试，耗尽仍失败，省略
保留旧策略。它不改变 cuRobo 内部尝试数、导航重试或新鲜度容差。

`pause_during_arm_planning: true` 显式使用 Core 公开 `physics.pause@1` 服务，
默认关闭，要求唯一控制生产者授权。仅覆盖固定载体上的顺序 cuRobo 手臂动作和逻辑
负载转换，在捕获、规划、重验前冻结物理，经原生边界执行已准入的 sealed chunk 后
释放租约；成功、失败、取消均清理。不支持服务时准备失败，不改变碰撞容差或物理连接。
已有 settling 仍在租约外以活跃物理执行。有意包含运动柔性体的任务可不使用全局静止
前置条件，但必须另行验证实测抓持、碰撞、插接与连接保持。手机场景尚未通过生产验收。

### 实验性整段单手开门轨迹

可选配置 `wholebody_qp.config.full_trajectory_posture_weights` 为开门开始时的实测
关节姿态增加软参考，默认空映射。沿门角弧长使用归一化梯形积分，避免代价随轨迹
节点数增加。已测试的 G2 配置将 `idx01_body_joint1` 至 `idx05_body_joint5` 分别
设为 `700.0`，底盘关节不加入此映射。这是独立的姿态保持代价，不是把原有运动
权重改成700；不锁腰，也不改变抓取、碰撞或1度验收。

姿态修复在 storagefurniture088、refrigerator025 两个开发例子上迭代。之后的20资产
落地场景、40次配对实验在开始前冻结了两个控制器和物理输入，正式实验期间未调参：
固定 GitHub `51a07aec` 仅统一1度验收的基线通过8/20，启用姿态代价的版本通过19/20，
原版通过而新版失败为0。该结果只描述当时的场景及抓取位姿，不保证新位姿或新资产。
此前成功案例另做了捕获输入的离线重规划回归，并非重新执行那些原生仿真。

`wholebody_qp.config.full_trajectory_duration_s: 20.0` 启用整段规划；默认 `0.0` 关闭。
`full_trajectory_knots: 61` 指定整条门角路径的节点数。此模式与流水/续行互斥，限于单手保持抓取、无交接的实验。
接近把手与夹紧是准备动作；从抓稳到指定门角的路径全部求出并检查后，才提交一个连续 `ControlChunk`。

密集播放验证为每次捕获建立独立上下文，复用冻结的障碍物对象、包围盒、碰撞对与接触豁免；
每个采样点只更新门部件沿真实铰链旋转后的位姿。全部播放采样、原生距离检查和拒绝阈值继续生效。
上下文在规划结束后丢弃，不跨捕获复用。

连续执行期间，抓取监测将每次新鲜、一致的捕获投影为独立的 `SingleGraspObservation`，
只构造所选接触几何的障碍物对象。目录、机器人对齐、场景位姿／速度与抓取检查继续生效；
规划及末端控制仍使用包含完整场景的 `WholeBodyState`。监测频率保持不变。

实现位于 `task/motions/full_door_trajectory.py` 和 `_single_door_full_trajectory.py`。
所有节点的底盘、腰部、手臂关节坐标一起作为变量：以 TCP 沿铰链旋转的六维位姿误差为惩罚项，以全路径一阶/二阶差分为平滑代价，使用稀疏顺序 QP、关节限位和信赖域。
这借鉴 [TrajOpt 的顺序凸优化思想](https://rll.berkeley.edu/trajopt/doc/sphinx_build/html/)，并非集成 TrajOpt 软件包。
[TOPP-RA](https://arxiv.org/abs/1707.07239) 可用于后续时间优化；当前实现选择保形插值、全局五次时间律和统一延时，检查离散速度/加速度/jerk，不声称时间最优。

开始与结束的名义速度为零，内部节点没有停顿条件。SDK 仅支持位置线性插值，因此离散差分检查不代表连续时间硬加速度或 jerk 保证。
所有实际播放区间按物理帧/关节步长细分检查；门板和把手按真实铰链旋转，自碰撞策略和把手接触豁免沿用现有配置。
全路径节点及中点的原生碰撞距离不等式参与优化。对高度重叠的底盘—运动门板，额外计算原碰撞形状顶点的水平投影凸包分离约束，避免最近三维法向竖直时底盘没有可执行的避让方向。投影包络仅辅助优化，不替换碰撞网格。
最终仍进行原生三维网格的密集采样检查，不提供连续碰撞证明，也不求解接触力/力矩；水平包络可能偏保守，局部优化也不保证找到所有可行路径。
迭代上限时仅允许已达到位姿精度且通过完整采样检查的可行解，`optimization_step_converged` 单独报告是否达到优化步长收敛条件，不能据此宣称全局最优。

规划结束后重新获取控制授权，核验机器人、门、场景及已确认的初始控制目标，再连续下发完整主路径。
末尾先保持原关节驱动终点；实测门角在1°范围内时，额外给最多2秒保持机会。仍不满足验收或保持候选未通过碰撞检查时，可启用局部末端QP；额外末端阶段总预算10秒。主开门路径不重规划。
完成验收与单手对照执行共用 `single_grasp_acceptance.py`：实测门角误差不超过 **1°**，保持原抓取接触／漂移与轴倾斜判据，终点在原有窄稳定带内持续至少 `max(0.5, 5*dt)` 秒并包含至少3次新鲜观测。重复时间戳不重复计数。整段执行中在线检查抓取，失败时取消并等待控制操作结束。

本功能沿用原Mission接口；默认 `full_trajectory_duration_s: 0.0` 仍走原执行路径，需要显式配置正时长启用整段规划。
详细接入步骤及依赖兼容处理见下方“接收端 Codex 接入说明”。


### 接收端 Codex 接入说明

本节说明应在**同事自己的工作区**执行的修改。本机正在进行实验，不要修改或重启本机测试进程。
本分支归档物理实验使用的控制器源码；合入主线时已采用下述标准依赖兼容处理。

#### 调用接口与配置

沿用原有 Mission Blueprint、`kind: revolute_door`、机器人绑定、抓取 pose 和 `solver_profile`。
不需要新的开门 API，但必须在原 `wholebody_qp` 求解器文件的 `config` 下合并以下字段：

```yaml
full_trajectory_duration_s: 20.0
full_trajectory_knots: 61
pipelined_execution: false
continuation_horizon_s: 0.0
velocity_smoothing_scale: 1.0
```

这只是需要合并的字段，不可覆盖原有 `urdf_path`、工具帧、碰撞策略、关节限制等配置。
时长默认0，表示不启用整段规划；20秒是名义运动时长，不含规划等待和额外末端保持，运动限制也可能使其延长。
要求单手 `contact.mode: grasp`，无 `secondary_ee`、handoff或外部释放动作。
资产、场景、机器人模型与抓取参数仍由调用方提供；把手网格表示沿用原场景，本功能不自动修改网格。

#### 本地依赖与标准依赖的差异

物理实验使用 FastSim `0.1.0a55`、Mission `0.1.47`、WholeBodyQP `0.2.2`、SciPy `1.17.0`、OSQP `1.0.5`。
本机的 WholeBodyQP 0.2.2 源码有未发布改动：增加 `SolverConfig.velocity_smoothing_scale`、在原平滑代价中使用该倍率，并缓存不变旋转矩阵的有效性校验。
标准0.2.2构造器没有这个新增参数，合入主线的插件默认不传该扩展参数，可使用标准0.2.2；非默认倍率仍需要支持该字段的QP版本。
默认倍率1不改变原平滑公式，可采用下面的兼容处理；标准依赖未使用本机缓存优化时，墙钟时间不保证与本机统计相同。

#### 主线已采用的兼容处理与接收端验证

1. 检查实际安装的 `fastsim_wholebody_qp.SolverConfig` 签名与包来源，不要只看版本号。
2. 在本插件以下两处 `SolverConfig(...)` 构造中，保留其他全部参数，将无条件的平滑倍率参数改为“非默认时才传”：
   - `src/fastsim_plugin_mission/task/unisolver/backends/wholebody_qp/backend.py`
   - `src/fastsim_plugin_mission/plugin.py` 的开门执行器初始化处。

   将 `velocity_smoothing_scale=config.velocity_smoothing_scale,` 替换为：

   ```python
   **({"velocity_smoothing_scale": config.velocity_smoothing_scale}
      if config.velocity_smoothing_scale != 1.0 else {}),
   ```

   默认1.0使用标准依赖原有的平滑行为。若要使用非默认倍率，应先确认依赖支持该字段；不支持时明确报错，不能静默忽略。
   若已有与本机一致的扩展QP依赖，可保留本分支当前的参数传递方式。

3. 单手对照与整段模式的门角容差统一为1°。当前实验源码初始化门角检测器时使用共享常量；若接收端还使用双手／handoff模式，并希望保留那些模式原来的0.005 rad容差，请在 `task/motions/door_execution.py` 初始化 `RevoluteMotion` 时按模式分开：

   ```python
   tolerance=SINGLE_GRASP_ANGLE_TOLERANCE if self.single_grasp_tracking else .005,
   ```

   该分支只影响非单手模式，不能改变本轮单手实验的1°标准，也不能放宽原稳定窗口。

4. 在接收端环境重新安装插件，再重启**接收端**加载插件的服务／仿真进程：

   ```bash
   python -m pip install -e './packages/fastsim-plugin-mission[wholebody]'
   ```

5. 先运行相关测试，再使用接收端的真实资产完成一次从导航、接近、夹紧到开门验收的冒烟测试。
   测试入口包括 `tests/task/test_full_door_trajectory.py`、`test_full_door_terminal.py`、`test_full_door_feasibility_restoration.py`、`test_single_grasp_acceptance.py`、`test_single_grasp_door.py`，以及 `tests/plugin/test_full_door_terminal_hold.py`、`test_wholebody_geometry.py`、`test_single_door_pipeline.py`。
   非默认平滑倍率测试需要扩展QP依赖；标准QP环境应验证默认1.0兼容路径，不应把缺少扩展参数误报成整段开门几何失败。
   完整双手测试还需要安装对应的 `fastsim-kinematics` 可选依赖。

接收端完成后，应记录依赖来源、实际提交SHA、配置与测试结果。若要求完全复现本机性能，需要另外同步对应的WholeBodyQP改动，不能仅凭同名0.2.2版本认定源码一致。

#### 已完成的物理验收范围

最终配对轮包含37个既有配置，两种方法分别运行：原版22/37通过，新版25/37通过；同轮没有原版成功而新版失败的配置。
此前任一轮原版曾成功的23个资产，本轮新版均通过任务和录像末角检查。
双方均成功的22组中，从开门节点开始规划到验收结束，仿真耗时逐对降幅中位数9.46%，墙钟耗时逐对降幅中位数7.25%。
这属于固定资产与机器上的实测，不保证任意资产成功；主路径的一般环境障碍按捕获位置建模，尚不覆盖任意动态环境的未来运动。

自定义 PoseMotion 的显式短距离 QP 接触退离见
[接触退离 Motion](docs/reference/contact-exit-motion.zh-CN.md)。
