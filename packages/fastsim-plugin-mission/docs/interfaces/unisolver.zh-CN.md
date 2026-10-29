# 内嵌 UniSolver 内部接口

本文档是私有 `fastsim_plugin_mission.task.unisolver` 子系统的权威内部契约，不是单独受支持的产品
API。原有根级 package、扁平 scene API 及其兼容别名均不属于本契约。

## 1. 架构边界

UniSolver 从持有它的 Task 接收规范化状态，再路由到一个或多个 solver backend。
各层所有权严格限定如下：

| 层 | 持有内容 |
| --- | --- |
| 仿真器 / 状态 adapter | USD asset 与 prim、frame 发现、不可变物理机器人模型、权威原子 robot/link/joint 状态、铰接正向运动学 |
| Task 聚合根 | Simulator 访问、精确 revision snapshot、reference-link Planning View 的 compile/project/restore、solver-profile 路由、一个 UniSolver session、取消与端到端清理 |
| UniSolver core | backend 无关的碰撞形状和 object/link 层级、稳定 ID、revision、带 frame 的 pose、关节观测、机器人根观测 |
| Solver backend | 机器人运动学模型、关节限制、planning/locked joints、自碰撞模型、末端选择、原生缓存和 solver 特有预处理 |

对于 cuRobo，机器人拓扑以及 planning/locked joint 名称集合来自 YAML/URDF 配置，
UniSolver 不复制该模型。captured `JointState.joint_names` 只标识并排列一次观测，不是
机器人拓扑的第二个数据源。adapter 可以把 captured value 绑定到已经声明的 locked 名称，
因为 value 属于运行时状态，而不是拓扑。

对于 Lula，机器人模型来自 Lula robot-description YAML 与 URDF。USD 机器人仍是
上游仿真 asset，既不是充分的运动学模型输入，也不会被该 backend 消费。

USD 是上游事实来源。Task 持有的 adapter 从中提取碰撞形状和已求解 pose，冻结
planning snapshot，并只把所需 value 推入 UniSolver。UniSolver 不保留
Simulator port、callback、仿真器 object、USD prim handle 或传感器 buffer。

当前碰撞契约覆盖刚体，以及 link transform 已由上游求解的铰接物体。柔性体和
流体不在本契约范围内。

## 2. Package

同一 session 内，`(robot_key, backend_id)` 持有一个 backend 实例。不同运动链、速度
模式的 key 都引用该实例。注册表扩展可以注册 `profile_factory(configs)`，在分配前
检查全部配置；返回的 backend 实现 `activate_profile(config)`，且不能更换原生
求解器。没有该契约时只能共享完全相同的配置。求解期间拒绝切换；切换会清除所有别名
的规划上下文，更新失败则使共享实例失效。prepare、close 对每个实例只执行一次。
详见[运行时配置](../reference/robot-configuration.zh-CN.md)。

固定模型工厂 `from_model()` 与上述结构 profile 工厂不同：公共模型与完整关节布局
持续驻留；`configure_motion()` 可在精确捕获保持值改变时重建私有数值规划器。
重建清除已加载世界、payload 和认证，重新应用上下文后方可规划；同一保持值
仅更新数值限位时复用规划器。返回值保留完整关节布局，公共 FK 模型不变。

- `fastsim_plugin_mission.task.unisolver.core`：frame、transform、机器人观测、碰撞 value、错误、capability、
  `Result` 和 backend registry。
- `fastsim_plugin_mission.task.unisolver.arm`：backend 无关的机械臂 request、result 和 protocol。
- `fastsim_plugin_mission.task.unisolver.navigation`：backend 无关的导航 request、result 和 protocol。
- `fastsim_plugin_mission.task.unisolver.backends.curobo`：cuRobo 配置、转换、生命周期和求解。
- `fastsim_plugin_mission.task.unisolver.backends.lula`：Isaac Sim Lula 运动学与任务空间轨迹 adapter。
- `fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation`：SE(2) Hybrid A* 导航 adapter。
- `fastsim_plugin_mission.task.unisolver`：Task 内部使用的聚合 session 与稳定 solver 门面。

子系统 package 不暴露 tensor、CUDA 状态、cuRobo result object 或导航原生
object。FastSim 部署使用 `scenario`；此处 package 是私有 backend 实现
契约。

## 3. 通用数据规则

- 长度单位是米，时间单位是秒，角度单位是弧度。
- 四元数顺序为 `wxyz`，公共 value 会将其归一化。
- 每个空间观测都带有显式 `FrameId`。
- 跨 frame 输入会被拒绝，UniSolver 从不猜测 transform。
- joint-name 顺序具有语义，backend 按名称对齐数值。
- 稳定公共 value 是 frozen、slotted dataclass，只含 Python scalar、tuple、
  mapping、enum 和 `Result` variant。

`Transform` 不带 frame，表示 parent-to-child 刚体变换；`Pose` 表示在显式 frame
中的变换。组合约定为：

```text
frame_from_child = frame_from_parent * parent_from_child
```

## 4. 碰撞世界

唯一的公共 3D 环境模型为：

```text
CollisionWorld
  CollisionObject
    CollisionLink
      CollisionElement
        CollisionShape
```

各 value type 等价于：

```python
@dataclass(frozen=True, slots=True)
class CollisionElement:
    collision_id: str
    geometry: CollisionShape
    local_pose: Transform = IDENTITY_TRANSFORM

@dataclass(frozen=True, slots=True)
class CollisionLink:
    link_id: str
    collisions: tuple[CollisionElement, ...]
    object_from_link: Transform = IDENTITY_TRANSFORM
    revision: int = 0

@dataclass(frozen=True, slots=True)
class CollisionObject:
    object_id: str
    pose: Pose
    links: tuple[CollisionLink, ...]
    revision: int = 0

@dataclass(frozen=True, slots=True)
class CollisionWorld:
    frame_id: FrameId
    revision: int
    objects: tuple[CollisionObject, ...] = ()
```

`CollisionShape` 严格限定为：

```python
TriangleMesh | Cuboid | Sphere | Capsule | Cylinder
```

triangle mesh 通过 `file_path` 引用不可变拓扑，具有三轴 `scale`，还可以提供
保守的静态 `bounding_radius`。实时更新不会提交变化后的 vertex。

object id 在 world 中唯一，link id 在 object 中唯一，collision id 在整个
world 中唯一。最终 pose 为：

```text
world_from_collision =
    world_from_object
    * object_from_link
    * link_from_collision
```

铰接关节运动后，由上游 adapter 计算 `object_from_link`。UniSolver 只组合
transform，不保存铰接轴、关节限制或 object 运动学。

## 5. 显式碰撞更新

`CuroboBackend` 保留最近一次显式接受的 source `CollisionWorld`。环境只能通过
以下方法改变：

```python
update_collision_world(world)
upsert_collision_objects(objects, *, world_revision)
update_object_poses(updates, *, world_revision)
update_link_poses(updates, *, world_revision)
remove_collision_objects(object_ids, *, world_revision)
```

`CollisionWorldConsumer` 是该接口的 backend-neutral Protocol；solver adapter
以结构化方式实现它，并将保留的数据物化为各自的原生形式。

只含 pose 的 payload 是
`ObjectPoseUpdate(object_id, pose, object_revision)` 和
`LinkPoseUpdate(object_id, link_id, object_from_link, link_revision)`。每个
method 都接受 tuple，因此一次调用中的所有更新会一起成功或一起失败。

- `update_collision_world` 安装完整的权威 snapshot。
- `upsert_collision_objects` 创建 object 或替换 geometry/topology。
- `update_object_poses` 用于高频整体刚体更新。
- `update_link_poses` 用于高频铰接 link 更新。
- `remove_collision_objects` 删除完整 object。

object/link pose 更新只携带 ID、已求解 transform 和 revision，复用已保留的
不可变 geometry。mutation 是原子的，返回 `Result[None, WorldUpdateError]`。
revision 过期、同 revision 内容冲突、ID 缺失、ID 重复和 frame 不一致均返回
类型化 `Err`。

IK、FK、motion planning 和 MPC step 不读取仿真器，也不修改 source world。
调用方必须先完成显式更新，再执行需要观察该状态的 solver 操作。

## 6. 机器人观测

UniSolver 暴露两类互不混淆的机器人状态：

```python
JointState(
    robot_id,
    frame_id,
    joint_names,
    position,
    velocity=None,
    acceleration=None,
    revision=0,
)

RobotRootState(
    robot_id,
    pose,
    revision=0,
    timestamp_s=None,
)
```

每次 solve 或控制 step 都提供 `JointState`，backend 不把它当成机器人模型。
`RobotRootState` 是运动链根在世界中的观测 pose，可通过下列方法显式保留：

```python
update_robot_root(root) -> Result[None, RobotStateUpdateError]
```

`RobotRootConsumer` 是该保留状态的 backend-neutral Protocol。

arm request 可以为本次操作提供 `robot_root` snapshot。没有提供时，backend 使用
最近一次接受的根状态；若从未提供，则在 request frame 中使用单位根。request
snapshot 不会修改保留的根状态。

保留的 root 和 collision world 必须使用同一 frame。root identity、frame 或
revision 冲突会被 `update_robot_root` 拒绝。

### Planning View 归一化始终位于 UniSolver 外部

有些物理机器人把原生 root 留在 spawn pose，并用三个 joint 编码 SE(2) carrier。
这不是 solver backend 约定。Simulator adapter 发布 `PhysicalRobotModel` 和一个
精确 `PhysicalRobotSnapshot`，不会创造 virtual root 或归一化 carrier。编写侧
robot/solver binding 只指定稳定的 `reference_link`；Task 持有的中间层不依赖
robot/joint name 启发式规则，推导并校验唯一 carrier path。

`TaskSolverModelDescriptor` 是配置侧的预期锁，覆盖 solver model ID/digest、兼容的
physical-model digest、root、joint layout 以及可选 reference link 的 neutral
transform。已加载 backend 发布权威的 `ArmSolverModelDescriptor`；prepare 会拒绝
预期锁与实际 solver identity、digest、root、layout、link 或 neutral transform 的
任何不一致，descriptor 缺失或畸形也是强类型失败。

物理 native root 可以不同于 solver root；所选实际 `ArmSolverReferenceLink` 上的
neutral transform 定义二者关系并驱动 projection。solver layout 必须使用相同的稳定
物理 joint ID，因为当前不支持 joint-name remapping。仅当实际 descriptor 声明
`multi_robot_isolation=True` 时，一个有状态 solver key 才能绑定多个 robot
instance。planned-carrier binding 仍会被拒绝。

纯 projection compiler 不持有 collision metadata；attachment state 另由
planning-environment digest 认证。对于非 identity
binding，单独传入的中间层 `TaskProjectionSafetyEvidenceProvider` 必须返回与
profile、robot/arm、物理与 solver digest、reference link、carrier-joint ID 及
compiled projection digest 完全匹配的 attestation；
`carrier_prefix_preserved` 与 `collision_geometry_preserved` 都必须严格为 true。这项
证明不能在 `TaskProjectionBinding` 中编写；仅 topology compile 成功或
configuration boolean 都不构成充分证据。

包括 identity 在内的每个 projected binding 都要求 simulator 实现
`ProjectedMotionAdmissionPort`。cuRobo 只在
`CuroboConfig.publish_model_descriptor=True` 时暴露
`ArmSolverModelDescriptorProvider`，默认不发布；Lula 没有 provider。产品未接入
safety-evidence/admission 实现，因此 projected 产品路径仍保持关闭。

当前带 profile 的 Mission cuRobo 手臂验收不会进入这条通用 projection/restoration
路径。它保持 frozen carrier、不下发物理 base control，只接纳同状态验证，并在非同状态
请求完成规划后 fail closed。因此下文的 periodic lift 与完整转圈单测只证明 utility
层，不构成 production Mission 能力证据。

中间层针对每次请求把 carrier 归一到 neutral，并向 solver 提供本节前述的普通
`JointState` 与 `RobotRootState`。若 `L` 是参考 link，`S` 是 solver root，则计算：

```text
T_WS* = T_WL * inverse(T_SL(qn))
```

goal 与 `CollisionWorld` 保持原 world frame。cuRobo、Lula 与未来 backend 都不会
收到 `reference_link`、projection kind、SE(2) codec、periodic branch 或
restoration token。

逆变换依据只存在于请求级不可变 `ProjectionContext`。求解后，Task 校验 request
identity、digest、revision 与 joint layout，再恢复 `PhysicalJointTrajectory`。对于
平面 carrier，恢复采用群复合，而不是逐分量加 offset：

```text
x = x0 + cos(yaw0) * x' - sin(yaw0) * y'
y = y0 + sin(yaw0) * x' + cos(yaw0) * y'
yaw_lift = yaw0_lift + yaw'_lift
```

恢复后的 `TimedTrajectory` 保留 `PhysicalTrajectoryProvenance`：精确 request 与
publication basis、timestamp、physical/solver model digest、projection/input/context
digest、reference link、carrier-joint ID、捕获的 carrier position、world frame 和
native root。在 command submission 时，
`ProjectedMotionAdmissionPort.submit_projected_motion` 会针对当前 model、world、
attachment、controller 与 authority basis 原子重验 provenance、获取 carrier hold
并提交 motion；成功的 port 会持有该资源，直至返回的 motion 进入 terminal result
或被 cancel。缺少 port 或收到强类型 admission error 都会默认拒绝。Scenario intent
codec 未实现这道 gate，会明确拒绝物理 provenance。

连续 yaw sample 在同一个请求级连续 lift 上依次 unwrap；恢复结果绝不会在 `-pi`
和 `+pi` 附近逐点 wrap。未来 planned-goal bridge 必须让普通 target 使用最短有
符号转角；完整转圈必须显式提供 winding intent。wrapped 输入有歧义或出现意外的
接近 `2*pi` 跳变时返回强类型失败。

第一版支持 identity 与 `frozen` projection。world-frame pose goal 与 collision
world 保持不变；指向 carrier coordinate 的 joint goal 会被拒绝。求解前，每个
carrier velocity 与 acceleration 都必须显式观测为零；缺失 derivative observation
返回 `CARRIER_NOT_SETTLED`。提交时的 carrier hold 由原子 admission port 持有，而
不是 Task configuration。projection core 也支持校验 `planned` 恢复，但 Task 当前
总会在求解前拒绝 planned execution；协调、同步的 base/arm 提交与取消尚未实现。

长期所有权与恢复规则见
[ADR 0008](../architecture/adr/0008-physical-planning-view-projection.md#adr-0008--物理事实与请求级规划视图投影)。

## 7. 机械臂 solver request

机械臂 request 不包含 scene 或 collision world。支持的 request family 为：

- `IkRequest(goals, current_state, retract_position, collision_policy,
  robot_root)`；
- `BatchIkRequest(goals, current_state, retract_position, collision_policy,
  robot_root)`；
- `FkRequest(state, link_names, robot_root, collision_policy)`；
- `PosePlanRequest(start_state, goals, options, collision_policy,
  robot_root)`；
- `JointPlanRequest(start_state, goal_state, options, collision_policy,
  robot_root)`；
- `ArmMpcStartRequest(waypoints, current_state, collision_policy,
  use_motion_gen_seed, robot_root)`；
- `ArmMpcStepRequest(current_state, robot_root)`。

`CollisionPolicy.disabled_collision_ids` 是 request 级 solver 输入。例如主动推动
门板时，可以只排除门板 collision，同时继续检查把手、柜体和周围环境。它绝不
修改保留的 source world。
Mission 还会把 pose planning policy 传入 alignment `FkRequest`，因此 alignment
materialize 并证明的 active collision world 与随后 plan 使用的完全相同；该 policy
不会改变运动学 FK 输出。

`UniSolverSession` 会按 solver key 跟踪唯一的 active 机械臂规划调用。cuRobo v2
`MotionPlanner` 没有公开的取消或中断操作；其公开 `destroy()` 只负责生命周期清理，
不能作为并发取消原语。因此 `cancel_active()` 返回
`UNSUPPORTED_CAPABILITY / arm_cancellation_unavailable`，把最终原生结果标记为丢弃，
并要求调用方等待该调用 drain。active 期间调用 `close()` 会返回
`BACKEND_CLOSE_FAILED / arm_cancellation_unavailable`，且不会关闭 backend；机械臂
调用 drain 后必须重试关闭。该默认拒绝路径绝不会声称原生计算已被中断。

`arm_locked_joint_positions(solver_key)` 是 Task 读取 backend 当前已加载有效 lock state 的
强类型 facade。构造时，cuRobo 在解析 robot file 并应用 `CuroboConfig.locked_joints` 后发布
排序且不可变的 tuple；其中数值是启动/回退值。
`apply_arm_locked_joint_positions(solver_key, positions)` 为完全相同的名称集合接收 canonical
tuple。cuRobo consumer 会重建 fixed transform 与 native model，使 Motion/IK/MPC cache 和
既有 planning context 失效，并返回数值是否变化。名称集合变化、非有限或非 canonical
输入、active arm plan 以及 active MPC session 都会被拒绝。provider/consumer 缺失或
返回结果畸形会成为强类型 session error。

MPC session 保留 waypoint 序列、collision policy、已观察的 world revision、
robot-root revision 和 state revision。session 运行期间若 object 或铰接 link
发生移动，应先更新 backend，再调用 `step`。`advance` 只切换当前 waypoint。

cuRobo V2 的 `ArmMpcStepResult.command_sequence` 是不可变的四指令执行窗口，
`command` 等于首项，`command_dt` 单位为秒。可行性不表示实测目标收敛；其他 provider
的可选字段仍默认为空 tuple/`None`。`UniSolverSession.wholebody_backend` 提供独立的 `wholebody` role 和
`wholebody.velocity_qp` capability；`wholebody_qp` 创建使用实测状态的执行器，可带
第二 EE 目标。旧路径 Motion 与 session helper 已删除，cuRobo 后端原生 MPC 接口保留。
参见[门交互 Motion 契约](../reference/revolute-door-motion.zh-CN.md)。

`WholeBodyCommand.reference_window` 可选地携带有界的未来模型坐标提案序列，
旧命令默认为 `None`。`WholeBodyReferenceWindow(basis_timestamp_s, frames)`
指明一次真实实测捕获，包含 2..16 个不可变 `WholeBodyReferenceFrame`。首帧偏移为零，
之后严格递增，末帧不超过 0.1 秒，各帧使用同一非空关节集合及有限位置值。
`command.positions` 必须等于末帧，`command.done` 必须为 false。
构造只验证数据格式，不授予物理准入。

物理 Host 另外以原控制周期限制窗口，并执行公开物理 tick 与命令速率网格检查。
首次仅在已认证的串行全身退出与进入阶段启用。创建任何提案前，若已准入时钟／速率
无法在窗口预算内用至多 15 个等距 tick 间隔覆盖一个完整原参考周期，Host 明确选择
单点模式；非法时钟／速率元数据仍拒绝。
`mission.revolute_door.reference_window_selected` 报告该选择。已启用窗口的准入失败
不会切换模式。新 C0 和需要时的新 C1 均检查原完整
参考、每一帧和相邻帧关节段，保留固定世界保持、实测跟踪、关节限位、碰撞与未来门弧
检查。2 mm 命令增量用于相邻物理帧，因此整窗累计位移可以超过 2 mm。
关节速度使用实际物理帧间隔。未来提案不能替代实测反馈或实测阶段完成。

Host 通过现有公开控制事务提交完整封存窗口。只有真实完整应用且最终活动轴参考核对
成功后，才一次性提交游标与反馈提案历史。已证明零应用只丢弃提案，保留真实观察及
原期限。部分或未知应用使 Motion 失败、排空控制并使受影响轴的未证明参考失效，
不能按零应用恢复。窗口提交不证明无间隙替换或任务执行时长。

## 8. cuRobo 机器人原点转换

cuRobo 要求机器人运动链根固定在原生原点。因此 adapter 会物化 solver 特有
视图，但不改变公共 world：

```text
robot_from_world = inverse(world_from_robot)
robot_from_collision = robot_from_world * world_from_collision
robot_from_goal = robot_from_world * world_from_goal
world_from_fk_result = world_from_robot * robot_from_fk_result
```

world obstacle 和 goal pose 以 robot-root 坐标进入 cuRobo；FK pose 以调用方的
world frame 返回。joint trajectory 和 command 没有笛卡尔原点，因此在 cuRobo
adapter 内保持不变。如果 Task 使用 Planning View，则在 cuRobo 返回后由 Task 把
solver trajectory 恢复到物理 carrier coordinate；backend 对此仍然无感。

`CuroboConfig.publish_model_descriptor` 默认为 `False`，保留 native model 的 lazy
loading。显式设为 `True` 时，构造阶段加载一次实际 native
`RobotConfig`/`CudaRobotModel`，发布其 base link、有序 active-joint layout、确定性
model digest 与唯一的 root identity `ArmSolverReferenceLink`，并让后续
Motion/IK/MPC 构造复用同一 native configuration。digest 绑定 resolved robot
configuration 以及已加载的 kinematic map/transform、limit、retract state 和
collision-sphere fact。native fact 缺失或无法 canonicalize 时默认拒绝，不发布猜测的
descriptor。该 cuRobo descriptor 不能选择非 root reference。

运行时 locked value 更新成功后，backend 会根据重建的 native model 重新发布 descriptor
与 alignment source。root、active-joint layout、reference-link ID、isolation mode 与
collision-sphere ID layout 必须保持不变；model digest 与由 capture 派生的 fixed transform
可以变化。带 profile 的 Mission 手臂规划从 coherent capture `C1` 提供每个非 carrier
locked value，active axis 也使用同一 capture 作为 start state。carrier x/y/yaw 在重定位求解坐标系中为零，
物理保持值取自捕获；静止速度和位置漂移遵守
[机器人配置](../reference/robot-configuration.zh-CN.md#捕获静止底盘并保持)中的边界。sealed capture `C2` 只校验 `C1` value 与 drift，绝不再次更新。

`CuroboConfig.world_filter_radius` 默认是 `4.0` 米，使用 primitive 的保守包围范围或
mesh 的静态 `bounding_radius`。设为 `None` 可关闭半径过滤。`robot.reference_link` 可选地
指定半径中心所在的物理机器人 link；Mission 解析 coherent simulation capture 中该 link
的 world 位姿，其新捕获位姿会使 loaded collision-world key 失效。这个位姿不会从可能已经
把移动底盘映射为零的 CuRobo `JointState` 反算。未配置时仍以 solver
root 为中心；两种情况下送入 cuRobo 的 obstacle pose 都保持 solver-root-relative。
materializer 还会独立应用固定且不可配置的支撑地板阈值：
只有 collider 相对 captured native robot-entity root 的已验证最高 Z 小于等于
`+0.15 m` 时才整项省略，跨过该平面的 geometry 会完整保留。只有这项 maximum-Z
判断使用 native root；obstacle pose、运动学和 goal 仍以 solver root 为参考。即使 source
world revision 不变，solver root、native 地板过滤 root 或配置的半径过滤 link 发生移动，
都会使原生碰撞视图失效。

机器人 YAML/URDF 拓扑、planning/locked joint 名称集合、末端配置、自碰撞和机器人自身
collision geometry 始终完全属于 cuRobo 配置及其 adapter。运行时 locked-joint value
来自 Task 持有的 captured simulation state，并通过该 adapter 应用；不需要修改第三方
cuRobo。

## 9. Lula 任务空间 backend

`lula` backend 在独立原生 Lula API 上持有轻量的 kinematics 与 task-space trajectory
adapter；它明确不导入 Isaac Sim 已弃用的 Motion Generation wrapper、`isaacsim.core`、
`ArticulationKinematicsSolver`、USD prim 或 Isaac Sim `Articulation`。完整静态配置为：

```python
LulaConfig(
    robot_description_path="robot_description.yaml",
    urdf_path="robot.urdf",
    end_effector_frame="tool0",
    robot_root_frame=None,
    meters_per_stage_unit=1.0,
    position_tolerance=None,
    orientation_tolerance=None,
    interpolation_dt=1.0 / 60.0,
    cspace_velocity_limits=None,
    cspace_acceleration_limits=None,
    cspace_jerk_limits=None,
    min_time_span=0.05,
    max_trajectory_waypoints=4096,
)
```

Lula robot-description YAML 选择 active/fixed joint，并提供 USD 或 URDF 都没有
完整表达的 Lula 专用 c-space 数据。URDF 提供运动学树、joint/link 名称和关节
限制。`end_effector_frame` 必须是 Lula 接受的 URDF frame。对于 Isaac Sim 已支持
的机器人，这两个文件可以来自 Motion Generation extension 自带的机器人配置；
求解器仍然不接收 USD 文件。

UniSolver 的规范长度单位是米。Mission 持有的 binding seam 保留显式的 Isaac Sim
stage-unit 边界，因此 `meters_per_stage_unit` 必须与权威 stage 设置一致；它在调用长度
单位为米的原生 Lula 前转换 root pose、goal、tolerance 与 FK 输出。四元数继续使用
`wxyz`。`JointState` 值和可选 retract seed 按名称对齐到 Lula active-joint 顺序。
每个 request 显式提供 `RobotRootState`，UniSolver 不读取 Simulator 状态。

对于 `PosePlanRequest`，adapter 以精确捕获的 c-space 起点创建 Lula
`CompositePathSpec`，通过 `LINEAR_TASK_SPACE` 添加 pose goal，然后调用
`LulaTaskSpaceTrajectoryGenerator`。Lula 把任务空间直线段转换到 c-space，并在配置的
速度、加速度、jerk 与 `min_time_span` 限制下生成时间最优 spline。Mission 不会改用
“单点 IK + 自行关节插值”。连续原生轨迹按不快于 `interpolation_dt` 的均匀周期采样，
保留精确终点，并校验 joint layout、捕获起点、首末零速度、配置的采样速度上限、
waypoint 上限与末端 FK 误差。joint-plan request 会被明确拒绝。

该 backend 声明 `arm.ik`、`arm.fk` 与 `arm.motion_planning`，因此 Task-owned arm
`solver_profile` 可以为 `PoseMotion` 选择 `backend: lula`。Mission 要求 profile 与
control group 精确同序，取得 coherent static capture，可按 `robot_root_frame` 把模型
根移动到捕获的实时 link，在 worker thread 中规划，再通过公共 capture revalidation 与
joint control 提交采样路径。事件和 postprocess evidence 会明确记录
`LulaTaskSpaceTrajectoryGenerator` 与 `collision_checked: false`。

本 adapter 的 Lula 任务空间生成不做碰撞检查。它拒绝 request collision exclusion，
也不声明 realtime MPC、collision-world 或 attachment 能力。上游已经物理 attach 的
payload 会随仿真 articulation 移动；若后续碰撞感知规划需要它的 geometry，则应在 Lula
移动完成后另行登记到对应的 collision-aware planner。

必须先初始化 Isaac Sim application，再创建 backend。它会优先导入已经暴露的
`lula` 模块；对于 Isaac Sim 6 的 pip 安装，则只在 `ISAAC_PATH` 下发现随包提供的
`isaacsim.robot_motion.lula/pip_prebundle`。它不会把整个 `extsDeprecated` 加回搜索路径，
也不导入已弃用的 Motion Generation/Core Python 栈；原生 bundle 缺失时会给出可操作的
import 错误。

## 10. 导航边界

core 不生成平面地图，也不保留 navigation footprint。在 FastSim Plugin 部署中，
`scenario` 把精确 revision Geometry snapshot 投影为 robot-and-payload
footprint。costmap projection、高度过滤、rasterization、gap closing、inflation
与 footprint policy 仍属于上游 navigation adapter，不属于
`fastsim_plugin_mission.task.unisolver.core`。

当前 `fastsim_navigation` backend 通过 `update_costmap` 接受其 solver 原生公共
输入 `NavigationCostmap`。上游 navigation adapter 负责产生该 costmap。
`plan_path` 消费 `NavigationPlanRequest`，且绝不修改地图。独立契约见
[navigation 接口](navigation.zh-CN.md)。

如果未来某个 navigation backend 直接消费 `CollisionWorld`，其 map projection
仍必须位于 backend 代码中，不能加入 `fastsim_plugin_mission.task.unisolver.core`。

## 11. Backend 生命周期与 registry

Mission 在产品 registry 中惰性注册内置 backend，因此 editable 安装与 wheel 都会
提供相同的稳定 ID：`curobo`、`lula` 和 `fastsim_navigation`。可选的第三方 backend
通过 `fastsim_plugin_mission.task.unisolver.backends` entry-point group 发现。

```python
match registry.create("curobo", config):
    case Ok(solver):
        use(solver)
    case Err(error):
        handle(error)
```

capability 由 `SolverDescriptor` 声明，不能通过缺失 method 猜测不支持的功能。
backend instance 默认非线程安全，其可变原生状态由 instance lock 保护。关闭
backend 或 session 是幂等操作。

Session 通过 `registry.create_scope()` 创建后端。注册时可提供 `scoped_factory`，
它惰性生成当前作用域的 `(config, robot_key)` 工厂。普通单参数工厂与
`registry.create()` 保持原有行为。后端工厂负责具体共享策略；cuRobo 在同一个
Session 内按机器人身份组织 workspace 锁，不同机器人和 Session 相互独立。
生成的资源由后端实例持有并在关闭时释放。工厂若在分配实例后失败，须先清理该实例
再传播错误；Session 清理此前已接纳的实例。Session 不导入具体后端类来组织共享资源。

Task 使用不可变 `SolverSpec` 创建 session。session 状态机为：

```text
created --prepare()--> prepared --close()--> closed
```

`prepare()` 幂等，构建已配置的 navigation backend，并调用可选的 arm 准备接口。
cuRobo 此时创建并预热 MotionPlanner，在应用捕获 context 前使用空世界。Mission
在受管理的工作线程中执行创建和准备；取消时先等待线程结束，再释放 session。
prepare 前、close 后，或 Task 尚未为所选 solver key 应用 context
时，planning 都会明确拒绝。`close()` 按 spec 逆序访问所持有 backend，尝试全部
清理，并报告第一个类型化 cleanup failure。

cuRobo 在修改原生状态前校验候选锁定关节布局。校验拒绝保留原有可用模型；若原生
复制、seed 重置或随后的旧 IK/MPC 清理失败，受影响后端会被标记失效并关闭。
清理会尝试所有保留的求解器并保留原始错误；context、模型、缓存认证和预热状态
同时丢弃。之后的模型状态查询和规划都拒绝使用该实例，恢复需要新建后端或 Session。
其他常驻 profile 保持独立。

每次 Task 集成的 arm 求解前，`apply_arm_context` 都转发一个原子的
`ArmPlanningContext` envelope：

```text
revision + CollisionWorld + solver RobotRootState + RobotAttachmentState
         + optional native-filter RobotRootState
```

envelope 拒绝 revision 回退和同 revision 内容冲突。backend 必须先校验完整候选，
再修改任何保留字段。粒度较细的 world/root mutation 会使已接受 envelope 失效，
避免后续代码把部分更新状态误认为精确 Task snapshot。可选 native-filter root 对通用
projection 路径保持向后兼容，并且只用于 cuRobo 固定地板 maximum-Z 判断。

cuRobo backend 在 MotionPlanner 路径声明 `world.attachment_control`，并在
`RobotAttachmentState` 中接受对应不同预声明碰撞槽的多个 payload。各 payload 保留在中心
`CollisionWorld` 内，通过 cuRobo 公共 API 拟合有界 sphere set，并在规划前校验 native
readback/FK。槽位冲突、无效 geometry、anchor mismatch 或 capacity overflow 都会
fail closed。active attachment 下 IK 与 MPC 仍会拒绝，因为只有 MotionPlanner 持有已同步
的 native attachment manager。

直接使用未经 prepare 的 cuRobo backend 时，原生 solver 仍在第一次对应操作时创建；
Task-owned session 的 prepare 会提前创建并预热 MotionPlanner。MPC 仍按需创建。
`fastsim_navigation` 使用显式 `build`、`rebuild`、`update_costmap` 和 `close`。
Lula 在 Isaac Sim 初始化完成后，于 backend 创建时加载原生机器人模型。

## 12. 已删除接口

`PlanningScene`、`Obstacle`、`Mesh`、`AttachedGeometry`、`WorldObjectState`、
request 级 `scene` 以及 `update_world` 均不存在兼容入口。调用方必须构造
`CollisionWorld`、使用 `TriangleMesh`、显式 mutation world，并提交不带 scene
的 arm request。

这是有意的单轨设计：环境只有一种模型和一种 mutation 路径，因此 solver 调用
不会意外使用与 backend 保留状态不同的 world。

双手独立规划负载的配置与实测校验见[规划负载](../reference/planning-payloads.zh-CN.md)。
