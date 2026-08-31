# 导航路径规划契约

UniSolver 将 `fastsim-navigation` 暴露为 `fastsim_navigation` backend。该
backend 提供与仿真器无关的 SE(2) Hybrid A* 全局路径规划，并声明
`Capability.NAVIGATION_PATH_PLANNING` 与
`Capability.NAVIGATION_PATH_VALIDATION`；它不声明实时 MPC 能力。

`NavigationCostmap` 是该 backend 当前的公共 solver 输入。projection、高度过滤、
rasterization、有界地图策略与 footprint 构造属于上游 Mission adapter，不属于
`fastsim_plugin_mission.task.unisolver.core`，也不属于具体 solver。规划入口接收带
revision 的 `NavigationPlanningContext` 与 `NavigationPlanRequest`；独立验证入口接收
只包含带 frame 的 costmap、poses 和 footprint 的 `NavigationPathValidationRequest`。
两个入口都不会查询 FastSim，也不会持有第二份机器人或 world model。

## FastSim Mission adapter

每个带 `solver_profile` 的 Navigation Motion 规划前，Mission 都会强制获取一次连贯
的 collision-aware planning capture（`C0`）。它固定实时目标 joints、scene 与 frame
state、collision catalog、geometry world transform、attachment state 和 resource
lease。用户不提供地板高度、costmap、footprint、障碍物列表、collision ID、debug 路径
或 handoff/revalidation policy。

该 raw 公共 `C0` view 是构建 navigation world、调用 Hybrid A*、时间参数化并写入本次
attempt PNG 的唯一权威来源。handoff 开始前关闭 `C0` resource lease；随后只保留不可变
view、派生 navigation world、plan 与已校验 payload cache，作为 focused revalidation 的
`C0` 证据。

adapter 通过双向 collision filter 选择真实 `collision` entry，并从
障碍物集合中剔除目标机器人及其传递 attached payload。Mission 对目标机器人与全部
attached payload 的完整 `COLLISION` 集合应用捕获到的 pose、旋转和 scale，再由实际
world-Z 最小值与最大值派生高度查询区间。下界在 moving minimum 上严格提高固定
0.1 mm contact epsilon，因此仅与机器人接触的支撑地板会被剔除；上界是 moving maximum
加固定 5 cm 余量。只有与该区间存在严格正体积重叠的障碍物才会投影，完全位于其下方
或上方的几何会被剔除。

受支持的 inline box、sphere、capsule、cylinder 与 compound part 会分别进行高度检查，
并使用捕获到的三维 `quat_xyzw` transform 投影。convex mesh 与 triangle mesh 必须通过
有界 resource lease 读取并匹配 capture 中的 SHA-256 和 schema，随后按 triangle 做高度
筛选。区间外的水平 halfspace 会被剔除；与区间相交的无限 halfspace、不支持或不完整的
geometry 会 fail closed。派生的 moving 最小/最大高度及两个固定余量均写入 navigation
provenance，但都不是 YAML 或 solver 配置。

resource-backed entry 使用 FastSim `0.1.0a20` 的公共 batch geometry 契约。Mission
批量解析 descriptor 并有界读取规范化 bytes，校验 capture 中的 byte size、schema 与
SHA-256，且只解析受支持的 mesh layout。FastSim resource catalog 不携带局部几何
bounds；Mission 从经过校验的 bytes 私有计算 local AABB 与保守半径，并把校验后的原始
payload 保存在同时受条目数与字节数约束、按 FastSim immutable `resolution_key` 索引的
LRU 中；不会缓存展开后体积更大的 Python 顶点/三角形 tuple。FastSim `0.1.0a20` 的
collision-aware `planning.capture` 每次仍返回完整 coherent catalog、transforms、resource
refs 与动态状态。独立公共服务 `scene.geometry@2` 已提供
`GeometryQuery(entity_ids=...)` transform 读取和有界 delta subscription，但 Mission 当前
导航链没有申请该 optional service。Mission 按 entity/geometry ID 消费 capture 动态事实；
后续 capture 若声明相同 immutable key，则不再 resolve/read 同一刚体 mesh payload。冷缓存
障碍在一次 decode 内完成 bounds、垂向/窗口筛选和栅格化；digest 改变则使用新 key 重新读取
和校验。FastSim、UniRoboSim、solver input 与 Scenario YAML 都不会增加 bounds 字段。

Mission 还会按 canonical `entity_id` 从 locked Scenario 一次性解析 entity-root scale。
有效 collider scale 是 capture 中 geometry scale 与该不可变 root scale 的乘积；
parent-frame local translation 和 compound part offset 也一致缩放后再投影。这封闭了当前
Isaac 后端中“entity root 与 collider owner 共享的缩放未进入相对 collision entry”的情况。
非均匀 root scale 会明确拒绝，因为旋转后的 child 可能需要当前 `Pose + scale_xyz` 无法
表达的 shear；没有导航 scale 覆盖或降级配置。

缓存与动态状态始终按 geometry/entity ID 建索引，而不是一个不可选择的整世界 blob。
当前 control admission 仍要求 FastSim 的完整 coherent capture envelope；Mission 只会
resolve/decode moving 与 path-relevant projection 所需的不可变 mesh payload。未来 adapter
可以利用现有 `GeometryQuery(entity_ids=...)` seam 与 transform delta 避免上游全量 pose
publication，但 selective feeder 不是当前运行链。未来 deformable shape 必须走独立
revision 的 shape-update 契约，不能冒充 rigid pose delta。

机器人真实 collider 与全部 attached payload collider 不做障碍物高度裁剪，并通过 captured
base SE(2) pose 的逆变换，成为保守的机器人局部 `MultiPolygonFootprint`。障碍物多边形
按 Mission 固定 resolution 栅格化为有界 world-frame 地图；地图范围由 captured start
和用户编写的绝对 world goal 推导。占用 cell 使用原生致命代价 `254`，其余 cell 为
free。该策略是运行时逻辑，不是 solver 配置。

实际 moving `COLLISION` 集合投影出的每个 polygon 随后都会与轴对齐的
`[-0.005, 0.005]^2` 米正方形执行 Minkowski sum。这个精确的 5 mm L∞ 包络保守覆盖
planning 与 handoff 之间有界的 capture noise，且只属于 moving robot footprint；它
不是障碍物运动容差。其宽度是 Mission 固定策略，没有 YAML 或 solver 配置项。

Mission 把 context 推入 Task 持有的 `UniSolverSession`，再调用所选
`fastsim_navigation` Hybrid A* backend。成功返回的 `NavigationPath` 会从 world pose
转换为 Manifest 声明的 embedded-base `(m, m, rad)` joints，并进行时间参数化，形成
多帧 `ControlTrack`。Mission 固定的参考轨迹平移上限 `5.0 m/s`、偏航角速度上限
`3.0 rad/s` 与 `motion_duration_s` 共同确定每段最小间隔；Mission 从公共 target descriptor
的 `max_command_rate_hz` 读取运行时有效 cadence，并在内部计算
`ceil(minimum_interval * rate) / rate`。这个小型计算属于 Mission 实现策略，不是
FastSim 公共 helper、backend rate 或 YAML 字段。最终统一的 `index * dt` timeline 会在
量化后再与 `motion_timeout_s` 比较。

Mission 会先基于 `C0` map 与路径完整写出确定性 debug PNG，再请求 fresh
collision-aware handoff capture（`C1`），并立即调用公共标准 strict
`PlanningCaptureLease.revalidate(expected_motion_entities=...)`。成功结果是
`PlanningRevalidationLease`：其中 `validated_at` capture 是 `C2`，`submission` 是一次性
公共 `PlanningSubmissionHandle`。该链不调用 Easy 私有方法，也不借用 Core 内部 candidate。

Mission 把提交的 world path 重锚到真实 `C2` embedded-base 状态，以精确 raw `C2` joints
作为第一个 sample，并从该 raw branch 连续 lift 后续 yaw，避免 wrap 不连续。Mission
先通过原生独立 validator 在原 `C0` costmap 上验证完整重锚路径；其私有 world builder
再用 immutable-payload cache 与公共 `C2` batch resource lease，针对实际 submission path
执行 focused `C0`→`C2` delta 检查，包括 moving-footprint provenance 和路径相关变化
obstacle。resource-backed geometry 使用同样经过校验的公共 read 与 Mission 派生 bounds。

只有 focused evidence 为 current 时，Mission 才构造精确 `ControlChunk`，将其封闭绑定到
`C2` revalidation dependency 与 validated observation，并携带一次性 submission handle
通过公共 scoped control session 直接提交。FastSim 在 authority admission 时消费该 handle，
它不能授权第二个 Chunk。形成 `C2` 时 strict `CAPTURE_STALE`，或 authority admission 的
纯 freshness 拒绝，只会在有界次数内重新获取 `C1`/`C2`，复用同一 `C0` plan，不重新调用
Hybrid A*，也不重写 `C0` debug 图。只有 focused stale 才会让有界外层循环获取新 `C0`，
重建 costmap、footprint、Hybrid A* 路径、timeline 与 debug 证据。contract、resource、
solver、非 freshness authority、validation 或 control failure 均 fail closed，不会被误归类
为 stale。

authority 已接纳的 navigation Chunk 进入非成功终态后，Mission 会先发布
`mission.navigation.control.failed`，再继续传播原始 control error。该事件保留公共
`ChunkResult` 的 status、reason、生命周期 tick、applied-frame 计数、diagnostics、物理
base 指令目标与 submission digest。随后 Mission 只通过同一个公共
`ScopedControlSession.observe()` 取样；只有三根 position/velocity 逐轴 channel 的 target
entity、schema、unit、shape、fresh 同 generation envelope 与有限数值全部匹配时，才接受为
真实 base 状态。成功捕获的证据包含 commanded/observed `(base_x, base_y, base_yaw)`、速度、
带符号与绝对逐轴误差、转换后的 world SE(2) 以及 position/yaw 误差，并同时记录终态与取样
observation 的 identity 和 tick。取样可能晚于精确终态 observation，这两组 identity 会显式
保留该顺序。如果 observation 调用或严格解码失败，事件会报告
`observation_status: unavailable` 与有界错误证据，不会伪造实际状态。诊断收集或事件发布
失败也不会替换原始 control terminal error。

FastSim `0.1.0a20` 的 strict revalidation 会比较完整 publication；
`expected_motion_entities` 只绑定授权证据，不会缩小 scene、frame 或 collision facts 的比较
范围。因此，如果无关动态事实在每个 `C1` 与 `C2` 之间都持续超出公共容差，有界 handoff
循环会耗尽且不会提交控制。选择性 `scene.geometry@2` 读取能降低监视与 mesh 工作量，却不能
签发 `PlanningSubmissionHandle`，也不能替代该 authority 边界。真正按相关实体封闭的 handoff
需要 FastSim 增加 authority 契约，Mission 不能自行绕过。

所有 capture 与 resource lease 都会在成功、失败、取消和重试路径关闭。Task 持有的
`UniSolverSession` 在 run 终态幂等关闭。完整的 planning/debug、有界整轮重试与控制器
收敛共用一个端到端 `motion_timeout_s`。

每次规划尝试在 `C1` capture 之前把确定性 PNG 原子写入：
`<tempdir>/fastsim-navigation-debug/<sha256(run_id)[:16]>/mission-navigation-ordinal-<ordinal:08d>-attempt-<attempt:04d>.png`。
写完后立即发布 `mission.navigation.debug.attempt`，其中 `final: false`；即使该尝试随后
stale 或被拒绝，事件与文件也不会被下一次尝试覆盖。提交成功后，
`mission.navigation.debug` 为同一文件发布 `final: true` 的最终证据。两个事件均报告
绝对路径、SHA-256、byte size、图像尺寸、map/path revision 与 metadata digest。黑色像素
是 lethal obstacle cell；青色轮廓是沿路径抽样绘制的机器人 footprint，不是障碍物重影，
也不是运动历史轨迹。PNG 内嵌 `navigation_debug` metadata，包含 costmap origin、resolution、
width 与 height，可据此把 raster 与 world 坐标对齐比较。debug 生成不进入 fresh
`C1`/`C2` handoff window，仍是无配置开关的强制原子证据步骤。不带
`solver_profile` 的 Navigation Motion 仍属于独立的 direct embedded-base 路径，不会
调用该 adapter 或 Hybrid A*。

使用以下命令安装可选依赖：

```bash
python -m pip install -e '.[navigation]'
```

该 extra 要求 `fastsim-navigation>=0.1.3,<0.2`。0.1.3 是原生 Hybrid A* binding 在本地
可验证的最低版本。backend 还提供独立的 `CollisionChecker.validate_path`；该 solver
能力与 FastSim 标准 capture revalidation 相互独立。

backend 生命周期是显式的。构造过程只执行轻量工作，`build()` 加载原生
binding，`update_costmap()` 完整替换缓存的代价地图及其原生 planner。
`plan_path()` 不读取仿真器，也不修改代价地图。`validate_path()` 是独立入口：只使用
请求携带的 costmap，既不修改也不依赖缓存的 planning context。所有可能失败的操作均
返回 `Result`；无路径、超时、取消、无效输入、过期 revision 和缺少可选依赖均以类型化
的 `NavigationError` 值返回。

```python
from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import (
    FastSimNavigationBackend,
    FastSimNavigationConfig,
)
from fastsim_plugin_mission.task.unisolver.core import Err, FrameId, Ok
from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    NavigationCostmap,
    NavigationPlanRequest,
    NavigationPose2D,
)

frame = FrameId.world()
solver = FastSimNavigationBackend(FastSimNavigationConfig())

match solver.build():
    case Err(error):
        raise SystemExit(error.message)
    case Ok():
        pass

costmap = NavigationCostmap(
    frame_id=frame,
    cells=tuple(tuple(0 for _ in range(40)) for _ in range(40)),
    resolution=0.1,
    revision=1,
)
match solver.update_costmap(costmap):
    case Err(error):
        raise SystemExit(error.message)
    case Ok():
        pass

request = NavigationPlanRequest(
    start=NavigationPose2D(frame, 0.5, 0.5, 0.0),
    goal=NavigationPose2D(frame, 2.5, 2.5, 0.0),
    footprint=CircleFootprint(0.1),
    robot_revision=1,
    goal_revision=1,
)
match solver.plan_path(request):
    case Ok(path):
        print(path.poses)
    case Err(error):
        print(error.code, error.message)
```

代价地图使用行优先布局，`origin_x`/`origin_y` 在显式 `FrameId` 中定位第一行与
第一列。数值 `0`、`1..253`、`254` 和 `255` 分别表示自由区域、渐变代价、致命
障碍物和未知区域。长度单位为米，yaw 单位为弧度。路径只包含 Python 标量、tuple、
冻结 dataclass、enum 和不可变诊断 mapping。
