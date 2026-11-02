# 固定机器人模型与数值运动请求

[English](fixed-model.md) | [简体中文](fixed-model.zh-CN.md)

数值接口将机器人构造模型与每次运动的限速、捕获关节锁定和具名末端目标分开。
Mission 配置直接使用这一边界：一个机器人模型、数值求解配置，以及 Action / Motion
上的机器人、求解配置和 EE 选择。

## Mission 配置

`plugins.mission.config.robots.<alias>` 声明 `model`（`fastsim-robot/2`）、
`tool_frames`（原生 URDF frame），以及构造上限 `limits.acceleration` / `jerk`。
URDF 速度上限、独立关节、初始值和权重仍属于机器人事实。
每项求解配置为 `{robot, solver, motion}`：机器人别名、`fastsim-solver/1` 资产和本次运动数值设置。
`motion.lock_joints` 使用关节名列表或 `{except: [未锁定关节, ...]}`；
`motion.limits` 接受标量或局部映射，省略项取模型默认值，不可超过构造上限。
QP 只接受速度限制。导航锁定所有非平面关节，可配置 `stationary_tolerance`。

cuRobo 和 Lula 支持可选的 `motion.position_bounds`，按精确关节名称指定
`[lower, upper]` SI 区间。区间必须有限、有序且不超过共享模型构造范围；未知关节和
不支持的后端明确拒绝。省略映射恢复构造限位。捕获保持值超出有效区间时拒绝，不裁剪。
不同求解器别名可以选择不同位置范围，仍复用同一个机器人和后端实例。例如普通操作用
85%、恢复用 90% 时，共享模型必须容纳 90%，普通别名显式收紧到 85%。百分比属于资产
生成约定，不是运行时字段。物理 yaw 和速度适配不会丢失其他关节的位置限制。

Lula 可以同时开放底盘 X/Y，并保持捕获的 yaw。此模式只把数值 X/Y 原点平移到捕获位置，
不旋转轴。锁定的 yaw 在数值模型中按整圈换算，物理 yaw 限位同步平移，控制下发前恢复
原圈数。例如捕获的 -5.296 rad 会用 [-pi, pi] 内的等价角求解，不命令底盘转圈，也不改变
物理限位。构造和配置的 X/Y 区间相对该平移原点，与平移后的物理限位
取交集。速度上限保持不变，模型根 FK 对齐保留真实 world 旋转，底盘和手臂通过同一条
控制轨迹下发。只开放一个平移轴或开放 yaw 的 Lula 请求拒绝。原有全底盘锁定路径不变。
Lula 仍不进行碰撞规划，开放底盘自由度不等于新增避障能力。

Action 和 Motion 直接指定 `robot` / `solver_profile`；笛卡尔目标指定 `ee`，包括
QP 的主/辅助位置目标和轴向目标。custom Action 可以转发机器人和求解配置默认值。
actor、arm、layout、模型变体都不属于任务参数。
同一机器人、同一后端的不同选择必须使用相同构造设置，运行时只把现场捕获的锁定值和
数值限制应用到一个常驻模型，保留全部关节分支和工具。控制组按已授权关节范围自动推导。
详见[配置示例](../reference/configuration.md)。

## 构造与所有权

`CuroboBackend.from_model(config)`、`LulaBackend.from_model(config)` 与
`WholeBodyQPBackend.from_model(config)` 接收一个完整机器人模型。一次性声明固定的
求解关节集合、顺序和所有操作末端 `tool_frames`。允许底盘协同时，应包含明确的
底盘坐标，模型根必须位于这些坐标之前。选择 EE 或锁定关节不会改变 URDF 分支、
碰撞几何及原生资源容量。

通过 `UniSolverSession.create(specs, fixed_models=True)` 管理生命周期时，每个
`(robot_key, backend_id)` 在该会话内只有一个后端实例。别名必须引用相同模型配置，
不同模型定义或缺少固定模型工厂的后端会被拒绝。不同机器人、不同求解器类型各自拥有
实例；此约束不是进程级全局单例。

固定模型工厂不再合并 profile 的关节集合来生成模型。这些后端拒绝
`activate_profile()`；原有 profile 工厂仅供独立数值调用方使用，Mission 使用固定模型工厂。

Lula 需要生成的 SI `robot_description`、完整 `joint_weights`、固定 `cspace`，以及
包含 `end_effector_frame` 的 `tool_frames`。固定模型 IK 使用 FastSim Kinematics，
时间参数化由一个常驻原生 Lula 生成器负责。QP 需要包含默认 `tool_frame` 的
`tool_frames`；关节锁定通过运动接口捕获，不写入构造配置的 `held_joints`。

Captured Lula 在移动关节触及有效位置限位的内部笛卡尔路点停稳，避免单条三次
样条在关节到达限位并保持时继续越界。各段仍由同一个常驻原生 Lula 生成器求解，
位置、速度、加速度和 jerk 限制保持不变。接缝必须保持位置且速度、加速度为零；
原生计时失败时，在已有路点中点将该段细分，并以停稳接缝对两半重新计时，
也处理到达限位之前的过冲。两点段仍失败或接缝无法停稳时继续拒绝。对于 N 个
连续不重复路点，原生调用最多 2N-3 次；不改变路点或限位。原本成功的未分段
轨迹直接返回，保持不变。通过减慢原生时间，把各段时长向上取整到完整命令周期，
确保采样控制保留每个停稳接缝。`boundary_stop_count` 报告包括细分接缝在内的所有停稳次数；时间最优性
按段成立。此过程不替换插值器、不裁剪关节轨迹、不放宽限位。全程保持不动的
关节不会引入停顿；采样位置还会严格核对有效限位。

固定 Lula 支持 `MotionConfiguration.position_bounds`：区间与构造限位取交集，
同时用于捕获 IK 和原生 Lula 时序；空映射恢复构造限位。Mission 传入公开捕获的
物理 SI 限位，避免 URDF 弧度与 USD float32 角度转换造成范围不一致。
非法区间或不兼容保持值会原子拒绝，求解器不裁剪传入的起点或输出路点。
Mission 的有界捕获保持值数值适配见[物理关节姿态保持](joint-holds.zh-CN.md#捕获保持值的边界舍入修正)，
原始观测保留，派生数值起点单独记录。
重定位平面底盘必须保持在局部零点，并在物理坐标中检查其实际位置。
移动的重定位底盘会被明确拒绝：旋转后的世界 X/Y 边界需要耦合约束，不能当作
局部独立区间传入。

Lula 通过观测到的物理 `reference_link` 和完整捕获关节状态下该链接的 FK 对齐 world。
模型根为 `world_T_reference * inverse(model_T_reference(q))`，底盘坐标不会被重复
叠加，也不会被直接当作 world 坐标。`session.solve_fk(key, request)` 在绑定规划
上下文前复用已准备的后端。缺少或不唯一的物理参考链接会被拒绝。

除上述 Lula 移动 XY 的仅平移路径外，完整机械臂模型把底盘 X/Y/yaw 转换到捕获时的局部坐标，即使本次锁定底盘。
求解器锁定局部起点，物理锁定证据保留观测值；下发前还原轨迹及其导数，再投影到
控制组。QP 在整个 Motion 内固定同一个平面映射，下次 Motion 才刷新。导航后
超出 URDF 局部规划窗口的位置因此不会被误用为求解模型中的锁定坐标。

## 运动配置

```python
from fastsim_plugin_mission.task.unisolver import MotionConfiguration

motion = MotionConfiguration(
    velocity_limits={name: 0.1 for name in backend.joint_names},
    held_positions={"base_x": captured_base_x, "left_joint": captured_left_joint},
)
backend.configure_motion(motion)
```

示例名称和值必须匹配模型及调用方的一致状态捕获。`held_positions` 在运动边界绑定
希望保持的关节位置，不随控制周期刷新。锁定坐标始终保留在状态和轨迹中；锁定或
解锁均不改变公共关节顺序，不重建完整公共模型。私有 cuRobo 数值规划器可以重建，
详见[固定模型的数值保持](../components/unisolver.zh-CN.md#固定模型的数值保持)。

非空 `velocity_limits`、`acceleration_limits`、`jerk_limits` 必须覆盖所有求解坐标，
使用不超过构造上限的正 SI 数值。空限制映射恢复构造上限；空 `held_positions` 释放
运动锁定。公共关节 weight 保留在模型中，改变限速不会重新定义偏好度量。

受管理的调用方在 `prepare()` 后使用 `session.configure_motion(key, motion)`。
会话在共享手臂求解期间拒绝修改，QP 在数值执行期间拒绝修改。成功更新会使旧规划
捕获失效，下一次受管理规划前应绑定新上下文。原生参数修改失败会使对应后端失效；
输入验证拒绝保留原配置。直接调用原生库时，由其所有者串行化调用。

QP 支持硬关节位置锁定和速度限制，明确拒绝硬加速度或 jerk 要求。它的加速度平滑
仍属于优化偏好。

## 具名 EE 目标

```python
from fastsim_plugin_mission.task.unisolver.arm import EndEffectorGoal, IkRequest, PosePlanRequest

# 左右目标必须在同一组关节位置下同时满足。
goal = EndEffectorGoal({"left_ee": left_pose, "right_ee": right_pose})
ik = backend.solve_ik(IkRequest((goal,), current_state))
plan = backend.plan_to_pose(PosePlanRequest(current_state, (goal,)))
```

每个映射是一组同时满足的目标，外层 `goals` 序列是备选目标组。各备选组必须指定
相同的 EE 集合，求解器不能从一组取左手目标、从另一组取右手目标拼成结果。
返回的目标索引指向完整的选中组。`BatchIkRequest` 对每一组独立求解。

所有目标位姿使用状态/请求的参考坐标系。未知 EE、参考系不一致和空目标组会被拒绝。
没有目标的 EE 不受末端目标约束，但仍保留碰撞几何。底盘或躯干运动时，锁定手臂
关节并不能保持手部世界位姿；该要求应使用明确的 EE 位姿目标。
现有未具名的 `Pose` 仍指向默认 EE；包含多个 EE 的 cuRobo 模型需要具名目标。
通过 `FkRequest.link_names` 和 `FkResult.link_poses` 指定并识别多个 FK 输出。

QP 使用 `WholeBodyProblem(q=..., frame_targets={frame: target, ...}, obstacles=...)`，
目标为原生 `SE3`、`PoseTarget` 或 `AxialGraspTarget`。WholeBodyQP 0.2.2 中，
`PoseTarget.twist` 在与位姿相同的模型坐标系内提供线／角参考速度，线速度对应目标
位姿原点。`AxialGraspTarget.point_velocity` 单独给出接触点导数；`axis_rate` 仍为单位
方向的导数，速度默认均为零。`point_tasks` 可为其他已注册末端指定方向自由
的位置目标，不要求存在主目标。所有目标与碰撞约束进入同一个 QP。拉/推角色、任务
完成条件和力控语义不属于此数值接口。

## 能力与限制

| 后端 | 固定模型行为 |
| --- | --- |
| cuRobo | 具名单/多 EE IK 与末端位姿规划；固定工具槽位，原位更新限制，保留碰撞检查和 CUDA Graph |
| Captured Lula | 联合多 EE IK 与同步笛卡尔路点插值，使用原生 Lula 时间参数化；不做碰撞检查 |
| 未使用捕获运动学的原生 Lula | 仅支持单 EE，明确拒绝同时约束多个 EE |
| WholeBodyQP | 同时处理位姿、轴向和位置目标；固定 OSQP 工作区，保持捕获关节位置并约束速度 |
| 导航 | 独立 SE(2) 模型及现有导航参数接口，不使用手部 EE 契约 |

支持的后端声明 `arm.multi_ee_ik`、`arm.multi_ee_motion_planning` 和
`model.motion_configuration` 能力。固定 cuRobo 模型不提供 MPC，当前轴向保持请求
要求只有一个受控 EE。规划负载支持双手各持物体，通过不同的预声明锚点与碰撞槽登记，
单臂规划保留两份负载，详见[规划负载](../reference/planning-payloads.zh-CN.md)。
附着父节点仍属于固定模型拓扑。

验证使用带移动底座的双分支滑动关节 URDF、开启 CUDA Graph 的原生 cuRobo、原生
Lula 时间参数化和原生 QP，覆盖 EE 切换、同时目标、关节锁定、限速、碰撞保留、非法
请求拒绝和对象身份。这些是数值验证，不代表真实物理任务验收。

Mission PoseMotion 只指定一个 EE，全部候选一次传入原生 cuRobo goalset。
`CuroboConfig.max_goalset` 默认预留 256 个候选，合法范围为 1–256。独立数值 API
中的多 EE 备选目标组保留按组尝试，因为原生 cuRobo 对各工具独立选候选；
从不同组混合目标会改变该 API 的契约。
原生 `move` Action 还可接收 `targets` 映射，编译为每个末端恰好一个候选的
`MultiPoseMotion`，通过同一同时目标组 API 生成一条封口轨迹。
支持的目标坐标系、完成检查与保留 Task port 的边界见
[Action 配置](../reference/actions.zh-CN.md#多末端同时目标)。

Captured Lula 区分实际测量起点与后续命令目标。可动坐标超出有效范围不超过
`1e-5` SI 单位时，可以先恢复到同一工具姿态的合法区间解（IK 容差为 10 微米、
0.1 毫弧度）。第一个测量状态逐位保留。独立原生 Lula 恢复段必须在一个命令周期内
完成，两端停稳，并遵守原有速度、加速度和 jerk 限制。只有该恢复段的原生端点
范围包含测量值，正常范围随后立即恢复。恢复段的内部最小节点时间间隔可以降至
命令周期的四分之一；后续路径恢复配置中的时间间隔下限。不截断轨迹。更大的偏差、
被保持坐标的越界或不能在一个周期内完成的恢复仍然失败。

Mission 仅在 `exact` 时钟策略下、求解器与提交周期都等于一个物理 tick 时接收该
恢复段。后续每个物理命令必须满足原物理限位。恢复不会因姿态近似不变而跳过，
后处理记录 `captured_start_recovery_intervals`。恢复段与正常 Lula 路径一样不检查
碰撞，也不代表接触或任务成功。
