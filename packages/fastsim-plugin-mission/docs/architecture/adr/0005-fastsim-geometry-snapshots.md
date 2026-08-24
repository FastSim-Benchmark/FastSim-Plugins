# ADR 0005 — Exact-revision FastSim Geometry snapshots

- Status: Accepted
- Date: 2026-08-21

## Context

Profiled arm and navigation planning need current collision geometry. Navigation
also needs a conservative footprint for the robot's present articulated shape
and every object carried by it. Keeping a second USD or URDF model inside the
navigation backend would duplicate FastSim's scene authority and could diverge
from runtime geometry, articulation state, or attachment state.

FastSim provides a read-only Geometry Service beside its Observation and
Control services. Static geometry changes rarely, while object roots and
articulated-link poses may change before every solve.

## Decision

- The FastSim adapter in `scenario` owns `GeometryClient`. Neither
  `fastsim_plugin_mission.task` nor `fastsim_plugin_mission.task.unisolver` receives that client or performs an
  implicit world read.
- Immediately before every profiled Motion solve, the runtime issues one batch
  `GeometrySnapshotRequest` tied to the current Observation ID, generation, and
  world revision. A response with a different identity or revision is rejected.
- Requests identify the entities locked in `FrozenPluginPlan`. The service
  returns complete live root/link poses and only the static model deltas not
  covered by advertised `GeometryModelToken` values.
- The runtime keeps a Task-local immutable static-model cache keyed by entity
  ID, geometry revision, and SHA-256. Geometry at an unchanged revision cannot
  change contents. Live poses are never reused across a new solve request.
- The adapter materializes a frozen `GeometryPlanningSnapshot` and normalized
  `CollisionWorld`. It marks the selected robot and Task-observed attachments so
  a planner can separate moving robot/payload geometry from environment
  obstacles.
- Before a profiled Navigation Motion, the adapter projects the robot and all
  successfully attached objects into a conservative robot-local
  `MultiPolygonFootprint`. Cuboids use their projected corners; spheres,
  cylinders, and capsules use conservative polygonal bounds; a triangle mesh
  must provide a conservative `bounding_radius`.
- A successful attachment tail updates Task-owned attachment state. Action
  snapshot restoration restores the pre-Action attachment set before retry.
- Candidate fallback within one Pose Motion reuses the same Geometry snapshot
  because all candidates use the same Observation basis. A later Motion or
  retry performs a new request.
- Direct Motions do not request Geometry. A missing service, incomplete model or
  state, stale sequence, frame mismatch, or projection failure becomes a typed
  planning failure before any `ControlChunk` is submitted and does not create an
  implicit retry path.

## Consequences

Navigation does not own a robot USD/URDF copy and UniSolver remains independent
of FastSim. Static geometry transfer is amortized while live state remains
exactly revisioned. Carried-object geometry is obtained from the same Geometry
Service and enters the footprint only after the corresponding attachment Motion
has succeeded.

The concrete FastSim SDK adapter must translate service DTOs and foreign
failures into the project-owned frozen values and `Err` variants. It must supply
precomputed conservative bounds for mesh-only robot links when those links are
used by navigation. Attachments that exist before Task execution are outside the
current Task-observed attachment contract and must be admitted explicitly by a
future authoritative attachment-state input rather than inferred from proximity.

# ADR 0005 — FastSim 精确 revision Geometry 快照

- 状态：已接受
- 日期：2026-08-21

## 背景

带 profile 的机械臂和导航规划都需要当前碰撞几何。导航还需要覆盖机器人当前关节
形态以及全部携带物体的保守 footprint。如果 navigation backend 自己保存另一份
USD 或 URDF 模型，就会重复 FastSim 的场景权威，并可能与运行时 geometry、关节
状态或 attachment 状态产生偏差。

FastSim 在 Observation 与 Control service 旁提供只读 Geometry Service。静态
geometry 很少变化，但物体 root 与关节 link pose 可能在每次求解前变化。

## 决策

- `scenario` 内的 FastSim adapter 持有 `GeometryClient`；`fastsim_plugin_mission.task` 与
  `fastsim_plugin_mission.task.unisolver` 都不会取得该 client，也不会隐式读取 world。
- 每个带 profile 的 Motion 求解前，runtime 立即发送一次批量
  `GeometrySnapshotRequest`，并绑定当前 Observation ID、generation 与 world
  revision。identity 或 revision 不同的响应必须拒绝。
- 请求使用 `FrozenPluginPlan` 中已锁定的 entity。service 返回完整的实时 root/link
  pose，以及不能被请求中 `GeometryModelToken` 覆盖的静态 model delta。
- runtime 保存 Task 局部、不可变的静态 model cache，以 entity ID、geometry
  revision 与 SHA-256 标识。相同 revision 的 geometry 不允许改变内容；跨越新的
  solve request 绝不复用实时 pose。
- adapter 物化冻结的 `GeometryPlanningSnapshot` 与规范化 `CollisionWorld`，并标记
  当前机器人和 Task 已观察到的 attachment，使 planner 能把随机器人运动的
  robot/payload geometry 与环境障碍分开。
- 带 profile 的 Navigation Motion 求解前，adapter 把机器人与全部已成功 attach
  的物体投影为机器人局部坐标下的保守 `MultiPolygonFootprint`。cuboid 使用投影
  角点；sphere、cylinder 与 capsule 使用保守多边形边界；triangle mesh 必须提供
  保守的 `bounding_radius`。
- attachment tail 成功后更新 Task 持有的 attachment 状态；Action snapshot 恢复
  时，在 retry 前同时恢复 Action 前的 attachment 集合。
- 同一个 Pose Motion 内的 candidate fallback 复用同一 Geometry snapshot，因为
  所有 candidate 使用相同 Observation basis。后续 Motion 或 retry 必须重新请求。
- direct Motion 不请求 Geometry。service 缺失、model 或 state 不完整、sequence
  过期、frame 不一致或投影失败，都会在提交任何 `ControlChunk` 前成为类型化规划
  失败，且不会产生隐式 retry 路径。

## 后果

Navigation 不持有机器人 USD/URDF 副本，UniSolver 继续与 FastSim 解耦。静态
geometry 的传输成本被 cache 摊销，同时实时状态保持精确 revision。携带物体的
geometry 来自同一个 Geometry Service，并且只在对应 attachment Motion 成功后
进入 footprint。

具体 FastSim SDK adapter 必须把 service DTO 与外部失败转换为项目自有的冻结
value 和 `Err` variant。仅由 mesh 表示、但要参与导航的 robot link 必须由 adapter
提供预计算的保守 bound。Task 执行前已经存在的 attachment 不属于当前 Task 观察
到的 attachment 契约；未来必须通过显式、权威的 attachment-state 输入准入，不能
根据距离自行推断。
