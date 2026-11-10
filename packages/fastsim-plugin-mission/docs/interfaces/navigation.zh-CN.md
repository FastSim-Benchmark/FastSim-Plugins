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

该 raw 公共 `C0` view 是实测几何与位姿的唯一权威来源。Mission 同时冻结本次 attempt 的
Task 显式 cuRobo 负载选择，以确定哪些实测物体计划随机器人移动，包括通过接触夹持、
没有物理 attachment 的物体。派生 world 用于调用 Hybrid A*、时间参数化并写入本次
attempt PNG。计算与 handoff 期间持续保留 `C0` resource lease；复核使用
同一租约，以及不可变 view、派生 world、plan 与已校验 payload cache。

adapter 通过双向 collision filter 选择真实 `collision` entry，并从
障碍物集合中剔除目标机器人、传递物理 attached payload 和经过校验的 Task 逻辑负载。
逻辑负载使用同一次 capture 中的实际几何与位姿；物理与逻辑选择重叠时只计入一次。
Mission 对目标机器人与全部 moving payload 的完整 `COLLISION` 集合应用捕获到的 pose、旋转和 scale，再由实际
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

相关 resource 数量与相关 geometry 共用 65,536 条上限，资源解析仍按每批最多 4,096 条
执行。单资源及总字节数限制继续生效，不会为满足数量上限而截断障碍物。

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

planning catalog 是生效物理几何的权威。provider 应用的 entity-root scale 已体现在捕获的
geometry scale、parent-frame local translation、compound part offset 与 world pose 中。
Mission 原样投影这些事实，不再二次乘 locked Scenario scale。locked uniform scale 事实仍
作为 admission 一致性检查；没有导航 scale 覆盖或降级配置。

缓存与动态状态始终按 geometry/entity ID 建索引，而不是一个不可选择的整世界 blob。
当前 control admission 仍要求 FastSim 的完整 coherent capture envelope；Mission 只会
resolve/decode moving 与 path-relevant projection 所需的不可变 mesh payload。未来 adapter
可以利用现有 `GeometryQuery(entity_ids=...)` seam 与 transform delta 避免上游全量 pose
publication，但 selective feeder 不是当前运行链。未来 deformable shape 必须走独立
revision 的 shape-update 契约，不能冒充 rigid pose delta。

机器人真实 collider 与全部物理或 Task 逻辑负载 collider 不做障碍物高度裁剪，并通过 captured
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
多帧 `ControlTrack`。[轨迹模块](trajectory.zh-CN.md) 要求在
`trajectory_limits[solver_profile]` 中显式提供所有目标轴的约束。本地 Ruckig 标量时间律
根据 `NavigationPath.segments` 保留真实 CUDA 运动段和规划器独立验证的过渡曲线，将几何导数计入
参考速度、加速度和加加速度。圆弧内部不停；剩余曲率突变、反向和旋转切换处的速度、加速度
均为零。每个连续行驶区间的时长向上取整到公共 target cadence，按 `dt = 1 / max_command_rate_hz`
采样。完整轨迹在最终 authority seal 之前计算，时长或样本数超限时直接拒绝，不放宽
约束。最终测得的关节速度还必须满足配置的静止容差。仅位置的线性控制回放不继承
连续参考轨迹的 jerk 保证。

Mission 在规划、debug 生成和控制交接期间保留并续租原始 collision-aware 规划租约
（`C0`）。计算结束后，通过公共规划权威接口直接复核同一租约，确认规划依赖未变，
取得新验证的 capture 和一次性 `PlanningSubmissionHandle`。Mission 快速比较当前底盘
位置及环绕后的朝向与算法起点（容差为 1e-6 m/rad），保留算法输出的完整路径几何，
只将 yaw 转换到当前关节的连续角度分支。

提交控制前，Mission 还会核对本次 attempt 的 Task 逻辑负载选择，以及新 capture 实测的
物体到锚点关系。选择变化、物体或 link 缺失或不唯一、frame 不一致，或相对位姿漂移超出
1 mm 时，拒绝 handoff。角度共用所选物体显式声明的
`planning_capture_tolerances.angular_rad`，由 FastSim 通过
`PlanningCaptureView.object_angular_tolerances` 投影；未声明时仍为 0.001rad。
该检查适用于包含 roll/pitch 的完整三维关系，例如 0.008726646259971648rad 为 0.5°。
两次 capture 的策略本身必须完全相同。缺少该公开字段的构建会明确拒绝，不额外
维护第二份 Mission 门槛。导航世界构造器也将该物体角度策略固定在实测锚点证据中；
复核时拒绝策略变化，并使用同一门槛比较新证据。retry 与 restore 会使对应逻辑视图失效。这项
Task 检查补充公共 planning seal，不放宽 Core 新鲜性检查，也不向 captured scene 写入
虚构的物理 attachment 事实。

逻辑负载选择记录规划意图，不创建刚性约束，也不证明物理夹持、保持或释放成功；这些
结果仍须通过接触仿真与任务验收确认。未被选择的自由物体继续作为障碍物。

最终封存后不修改首点。接触夹持的逻辑负载还通过 Task 复核检查派生 moving geometry
是否留在原规划 footprint 包络内，并对新观测的障碍物验证原路径；这项检查不替代公共
planning seal。仅有物理负载及空负载的路径保留原 seal-only handoff。算法的碰撞保证与
未变的规划依赖绑定。依赖变化或起点偏移触发有界整轮重新规划；
只有官方确认未执行的 freshness 拒绝才重试同一计划的封存。其他 capture、solver、
authority 或 control 错误均 fail closed。成功、失败和取消时均关闭租约。规划、debug、
重试与控制器收敛共享一个端到端 `motion_timeout_s`。保留既有计时事件，其中该流程的
仅有物理负载及空负载路径的 `focused_revalidation_ms=0`。

新障碍的走廊筛选使用原始扫掠路径段 AABB 的空间层次结构。只有障碍物的精确 fresh
bounds 与某节点的整体包围范围不相交时，才跳过该节点；与叶节点相交的障碍物仍进入
既有 fresh map 和路径检查。因此，即使 moving 高度包络仅变化一个浮点单位、需要重新
分类静态障碍物，也无需为远处障碍物逐一扫描全部路径段。高度和位姿仍做精确比较，真实
移动或高度包络变化引入的障碍物仍会检查。内部节点和叶节点的 AABB 测试共同消耗原有
2,000,000 次工作预算，超限仍然 fail closed；既有 4,096 个路径点上限将构建规模限制为
最多 4,095 个路径段叶节点、8,189 个层次节点。仅在障碍物需要查询时才构建；未变化或
与高度包络不相交的障碍物保留原快速路径。
碰撞几何、footprint 余量、authority seal 和复核容差均保持不变。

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
范围。因此，如果无关动态事实在每次原始规划 capture 与最终封存之间都持续超出公共容差，有界重新规划
循环会耗尽且不会提交控制。选择性 `scene.geometry@2` 读取能降低监视与 mesh 工作量，却不能
签发 `PlanningSubmissionHandle`，也不能替代该 authority 边界。真正按相关实体封闭的 handoff
需要 FastSim 增加 authority 契约，Mission 不能自行绕过。

所有 capture 与 resource lease 都会在成功、失败、取消和重试路径关闭。Task 持有的
`UniSolverSession` 在 run 终态幂等关闭。完整的 planning/debug、有界整轮重试与控制器
收敛共用一个端到端 `motion_timeout_s`。

每次规划尝试在最终 authority seal 之前把确定性 PNG 原子写入：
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

该 extra 要求 `fastsim-navigation>=0.1.5,<0.2` 和 `ruckig>=0.15.3,<0.16`。
Ruckig 仅使用离线本地点到点计算，不使用 cloud waypoint API。Navigation 0.1.5 提供
解析曲线段与插值碰撞包络；缺少曲线证据时直接失败，不把圆弧降级成折线。
backend 还提供独立的 `CollisionChecker.validate_path`；该 solver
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


## 连续导航交界（Navigation >=0.1.7）

原生规划器优先连续行驶；可选优化无法满足空间、转弯半径或工作预算时，保留已验证路线。
`NavigationSegment.control_points` / `SE2Segment.control_points` 携带八个 Cartesian
Bezier 控制点，旧有运动段为空元组。后端保留控制点，Mission 将其转换到关节坐标系，
并纳入路径证据摘要，不在执行阶段拟合新路线。

Bezier 的 `length` 是带符号的参数跨度，朝向由前进/后退切线决定。C2 连续交界共享
非零速度和零标量加速度，各段 Ruckig 曲线分别遵守速度、加速度、加加速度和采样包络
限制，同一连续行驶区间采用统一时间缩放。剩余曲率突变、换向和旋转切换仍然停车。
Bezier 的位置限位采用控制点与切线凸包作保守检查。

路径诊断保留 `continuity_blends`、`continuity_stops`、碰撞和几何拒绝次数，以及
`continuity_budget_exhausted`。保留停车不证明不存在其他平滑路线。纯位置播放仍然是
连续参考的近似，实际跟踪误差需要额外余量。
