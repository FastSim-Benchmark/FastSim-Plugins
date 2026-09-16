# 关节与导航 GoalSet

[English](goalsets.md)

Action 描述有界的可接受目标，编译为现有 JointMotion、PoseMotion 或 NavigationMotion。
每个 Motion 将所有候选一次交给原生规划器，使用首个可行结果，不对已求出的轨迹择优，
不逐个尝试独立 Motion，不预测下一 Action 是否成功，也不在执行后添加任务评测。
现有规划约束、控制完成条件、碰撞检查和错误语义继续生效。

## JointMotion

custom Motion 使用 `kind: joints`；也可以使用下面的标准 Action，直接指定 `robot` 和 `solver_profile`。GoalSet 要求实时规划快照以及现有 cuRobo `MotionPlanner.plan_posture` 接口，
其他不支持的规划器明确拒绝。该原生函数名不意味着 Mission 中存在另一种 Motion。

```yaml
type: move_to_joint_state
robot: g2
solver_profile: motion_solver
joints: {shoulder_joint: -1.0}
free_joints: [wrist_joint]
tolerance: 0.005
goalset:
  samples:
    base_x: {minimum: -0.2, maximum: 0.2, count: 9, reference: current}
    base_y: {minimum: -0.2, maximum: 0.2, count: 9, reference: current}
hold_axis:
  ee: right_gripper_center
  frame: object
  object: mug
  axis: [0, 0, 1]
  tolerance_rad: 0.01
```

`joints` 是所有候选共用的终点目标。`goalset.candidates` 可声明有关联的部分关节候选，
例如 `[{a: 1, b: 2}, {a: 3, b: 4}]`，每行必须使用相同且非空的关节集合。
显式候选关节、采样关节、公共目标和自由关节之间必须互斥，且属于准入的控制组。
GoalSet 提供所有目标时可以省略 `joints`。

采样使用包含端点的均匀网格；`reference: current` 在同一次 Motion 起始快照的实际关节值
上加偏移，`absolute` 使用实际关节绝对值。单点采样要求上下界相等。显式候选、各关节网格
和可选底盘候选形成笛卡尔积，总数最多 256。每个候选内部的坐标关联保持完整，不能拼接
不同候选的坐标。这是有界采样，不承诺连续区域中的完备求解。

`free_joints` 允许求解器调整对应坐标。默认 `unspecified_joints: hold_current`，
未提及关节在整条轨迹上保持起始值，误差受 `tolerance` 约束（默认 `0.00001`，关节原生
SI 单位）。`unspecified_joints: free` 释放未提及坐标，但不能覆盖 profile 的配置锁定。
`hold_axis` 保持实际捕获的方向；要保持杯口朝上，起始杯子必须已经朝上。

### 世界底盘目标与关节坐标

`goalset.base` 复用导航的 world GoalSet 格式：

```yaml
type: move_to_joint_state
robot: g2
solver_profile: motion_solver
joints: {shoulder_joint: -1.0}
free_joints: [wrist_joint]
goalset:
  base:
    region:
      center: {x: 0.65, y: 4.54, yaw: -1.5707963267948966}
      radius_m: 0.15
      position_samples: 5
      yaw_tolerance_rad: 0.1
      yaw_samples: 3
```

机器人必须具有准入的实际 `(x, y, yaw)` 有序关节三元组，控制组和 solver 必须完整覆盖它。
世界底盘目标不能与底盘 joint 目标、采样或自由声明重叠。转换复用 `PlanarMapping`：

1. 完整 world 候选经 spawn 锚点的逆变换得到实际关节值；yaw 选择最接近捕获值的周期分支。
2. 完整实际关节候选经本次底盘快照锚点的逆变换进入 cuRobo 局部坐标；世界及机器人根使用
   同一个锚点。
3. 选中的轨迹映回实际关节；速度、加速度只旋转，不叠加位置平移。

world XY 数值不是底盘 joint 数值。关节采样的 `reference` 只是关节值的计算方式，
不是另一种导航坐标系。两个实际 XY 轴采用相同的目标、自由或保持策略时支持任意 yaw；
XY 策略不同时，斜向旋转后的约束不能由原生对角关节掩码表达，会明确拒绝。
精确四分之一圈旋转则交换 XY 的角色，不会静默沿错误物理方向施加约束。

### 接触脱离约束

关节 GoalSet 接受 `allow_boundary_collision: none` 或 `start`。起始接触复用原生脱离
约束。`max_initial_penetration`（默认 `0.002` 米）限制起始碰撞球代理重叠；
`contact_scope: attached_object` 仅捕获当前负载球，要求已有实时 attachment，默认范围
为 `robot`。最多支持八个静态长方体或网格支撑。脱离前配对间隙不能减小，终点必须离开
支撑，已脱离的接触不能复发。其他碰撞和物理限制仍然有效。这些是规划内约束，
不是 Motion 结束后的任务评测。

## 导航 GoalSet

```yaml
type: navigate
robot: g2
solver_profile: motion_solver
free_joints: [base_x, base_y, base_yaw]
goalset:
  region:
    center: {x: 0.65, y: 4.54, yaw: 3.141592653589793}
    radius_m: 0.15
    position_samples: 5
    yaw_tolerance_rad: 0.1
    yaw_samples: 3
```

可选 `yaw` 默认 0，保留旧单目标 Action 的行为。GoalSet 在
`poses: [{x, y, yaw}, ...]` 和 `region` 中恰选一种；提供 GoalSet 后它是实际目标来源，
`position`/`yaw`（Motion 的 `pose`）可省略，名义诊断位姿直接使用首个候选，
无需重复配置坐标。显式提供名义位姿时只用于诊断。
导航全部使用 world 米/弧度，不引入相对导航模式或下一动作的 IK 检查。

区域是 XY 圆盘与朝向区间。XY 和 yaw 的采样数为 1～15 的奇数，零范围要求一个采样，
非零范围要求多个采样。朝向容差为 [0, pi]。半径 0.15 米、采样数 5 和 3 对应 39 个
候选，名义候选排在最前。所有候选都满足距离和朝向限制，首个可行解即可使用。

FastSim-Navigation 原生 `PlanRequest.goals` 共享同一地图、截止时间、工作预算和多源
搜索队列。碰撞或地图外的候选被排除，所有终点无效时明确失败。成功返回的 `goal_index`
指向原请求顺序。Mission 的一次地图捕获覆盖所有候选，校验选中项，并用实际选中终点
执行和记录诊断。使用前需要从源码重新构建 FastSim-Navigation；旧绑定明确拒绝，
不会降级为串行单目标规划。

## 有界退让 Action

```yaml
type: retreat
robot: g2
solver_profile: motion_solver
ee: tool
directions: [[0, 0, -1]]
distance: {minimum: 0.15, maximum: 0.25, count: 5}
```

`retreat` 要求 `robot`、`solver_profile` 和 `ee`。它将允许的工具坐标系方向归一化，按正数距离
范围生成最多 256 个 PoseMotion 目标。所有目标使用同一次 Motion 开始时的末端快照，
保留捕获的朝向。现有 PoseMotion 规划器一次处理完整集合。可选 `hold_axis` 与
`allow_boundary_collision` 转发到 PoseMotion。

距离表示 TCP 相对起始点的位移，不是任意物体表面之间实测的间隙。机器人、负载碰撞
几何、安全余量及接触脱离约束仍由规划 profile 负责。不会添加执行后的间隙评测、
新的退让 Motion 或成功重试循环，也不承诺直线轨迹。整机底盘退让使用带 world base
目标的关节 Action。

## 显式迁移旧 `kind: posture`

将 kind 改为 `joints`，将 `posture.samples` 移到 `goalset.samples`，将
`free_joints`、`tolerance`、`max_initial_penetration`、`contact_scope` 移到 Motion
顶层（或标准关节 Action），删除 `posture`。旧 Posture 默认 tolerance 为 `0.005`，
JointMotion 默认 `0.00001`，迁移时要显式保留旧值。旧动作没有采样时不需要 `goalset`，
但仍需提供非空 `joints`。旧 kind 会给出迁移错误，不执行隐式兼容转换。
修改文档后重新编译 Plan 和 checkpoint。
