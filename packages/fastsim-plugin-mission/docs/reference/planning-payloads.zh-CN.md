# 双手独立规划负载

[English](planning-payloads.md)

`curobo_attachment` 用于把已经由真实夹爪夹住的物体登记到 Mission 规划碰撞模型。
它只改变规划关系，不创建仿真 attach、固定约束、夹持力或接触过滤。闭合夹爪不会
自动登记规划负载。

每个独立物体需要完整机器人模型中的一个独立碰撞槽。槽名为兼容旧配置的
`attached_object`，或以 `attached_object_` 开头；必须是对应手部连杆或具名 TCP 的
单位变换 `FIXED` 子节点。该机器人的每个 cuRobo 模型／profile 都应声明两侧槽，
包括只控制单臂的 profile。缺少另一侧槽时拒绝整个上下文，不会丢弃对侧负载。
这些 extra link 属于数值模型拓扑，不是仿真物理附着。

公开 Run YAML 的入口为 `plugins.mission.config.solvers.<profile>.solver`，采用
`schema: fastsim-solver/1`。把以下片段合入每个现有 solver 资产，保留其完整的
`kinematics` 几何与自碰撞映射：

```yaml
schema: fastsim-solver/1
backend: curobo
config:
  attached_object_sphere_budget: 16
attachments:
  left_gripper_center: []
  right_gripper_center: []
```

`attachments` 将精确 URDF 锚点名映射到有意豁免的夹持接触连杆列表。空列表保留所有
手部与负载的碰撞检查；需要时只填写真正夹持接触的连杆。它不请求物理附着。
多锚点生成 `attached_object_<锚点名>`，不受当前末端或映射顺序影响；单锚点保留旧的
`attached_object` 名称。裁剪原生运动学树时保留两侧锚点路径和对侧非活动关节的实测
锁定。完整机器人模型补齐分支时，也保留已有碰撞球。

需要显式槽名时，同一公开 **`solver.kinematics`** 映射也接受下面的 `extra_links`。
完整机器人碰撞几何和自碰撞配置与其并列；`robot_cfg` 是编译输出，不是 solver
资产的公开输入字段：

```yaml
extra_links:
  attached_object_left:
    link_name: attached_object_left
    parent_link_name: left_gripper_center
    joint_name: left_payload_joint
    joint_type: FIXED
    fixed_transform: [0, 0, 0, 1, 0, 0, 0]
  attached_object_right:
    link_name: attached_object_right
    parent_link_name: right_gripper_center
    joint_name: right_payload_joint
    joint_type: FIXED
    fixed_transform: [0, 0, 0, 1, 0, 0, 0]
```

显式槽的父节点必须是模型根下的不同 URDF 连杆，关节名唯一，且变换为单位 `FIXED`。
可选 `extra_collision_spheres` 只能引用已声明槽，每槽容量须与
该锚点配置的容量一致（默认 `config.attached_object_sphere_budget`）。`attachments` 同时声明某显式槽的父节点时，
只合并其接触豁免，不重复生成或覆盖其他槽。未知锚点、可动槽、槽位冲突及容量不一致
均在原生求解器创建前拒绝。

Mission 为**每个槽**分配 `attached_object_sphere_budget` 个球，默认 16；自动把槽
加入已配置的碰撞连杆和原生 FK 工具帧，但不作为可选任务末端。每个物体分别执行球
拟合、容量检查、捕获几何摘要、连杆局部回读及世界系 FK 校验。第二份负载上传失败时，
回滚全部负载槽；回滚失败则废弃原生规划器。

可选 `config.attached_object_sphere_capacity_overrides` 按锚点连杆指定较小容量，
例如 `{left_gripper_center: 3072}`；其他锚点仍采用全局预算。每个覆盖值必须是
不超过全局预算的正整数，锚点必须存在。物体的拟合预算仍由
`attached_object_sphere_budget_overrides` 指定，且必须不超过它实际使用的槽容量。
没有此选项时行为不变；容量不足仍拒绝，不截断模型或关闭碰撞。

真实夹住手机、充电头后，在 custom Action 中使用显式 Motion。以下为其 `motions`
映射：

```yaml
register_phone:
  kind: curobo_attachment
  robot: g2
  solver_profile: arms_curobo
  operation: attach
  object: phone
  link: left_gripper_center
register_charger:
  kind: curobo_attachment
  robot: g2
  solver_profile: arms_curobo
  operation: attach
  object: charger
  link: right_gripper_center
```

`object` 是 Task 解析的实体别名，`link` 选择预先声明的手部锚点；手到物体的变换与
完整物体碰撞几何来自同一次实测捕获。省略 `link` 的旧 Motion 继续使用该 profile
原有 `attached_object` 锚点。显式锚点允许同一个 profile 登记两个物体；同一机器人
不同 profile 登记的负载也会共同参与每次规划。登记变更与并发规划之间保留状态栅栏。

左臂 Joint/Pose 规划保留右手负载，反之亦然。关节保持约束决定哪些坐标可动；共享
底盘／躯干移动时，两手与物体都通过原生 FK 随之运动。两份物体均参与环境碰撞和
机器人自碰撞检查，包括物体之间的碰撞。`self_collision_ignore` 中应保持两负载及
对侧机械臂的碰撞对启用；夹持接触豁免只能针对实际夹持几何。只有机器人碰撞球已
代表物体时，才把它排除出环境障碍集。每次提交重新验证两侧实测夹持关系和负载选择
凭证，滑移或登记丢失不能让物体静默消失。

已有可选配置 `config.compound_payloads: true` 启用时，同一求解配置、同一锚点
可登记多个不同物体，按求解配置、锚点和解析后的物体标识分别保存；移除与checkpoint
恢复均精确到指定物体。重复登记同一物体仍报错。默认 `false` 保持每配置每锚点一个
物体的行为。后端保留每个成员的完整几何、拟合／容量检查及捕获的碰撞过滤元数据。
这是随锚点运动的规划快照，不增加物理约束；铰接成员的实际运动仍需仿真验证。

移除一侧时，使用相同 `robot`、`solver_profile`、`object`、`link`，将 `operation`
设为 `detach`。仅移除该登记，另一侧保持有效；移除物体的捕获几何按原有碰撞、地板
和半径过滤规则回到环境障碍集。此操作不张开夹爪、不改变物理约束。withdrawal recipe
的 `payload` 映射也支持 `link`，checkpoint 保存并恢复每个显式锚点。

可选 `config.warmup_on_model_rebuild: false` 在配置已成功预热后，捕获固定变换或
有效容量变化导致规划器重建时，不重复运行合成预热查询。首次预热仍执行；新规划器
资源、世界加载、几何校验及实际轨迹检查仍完整执行。默认 `true` 保留每次重建后预热
的行为，关闭后端时清空预热状态。

充电头应登记为包含**全部碰撞几何**的实体，包括每段线缆连杆或碰撞体，不得只选头部
代理。Mission 对捕获物体的完整连杆几何拟合，并检查两物体、机器人和环境碰撞。
同一求解会话、同一机器人的多个配置共享最多四项已验证的物体局部形状CPU缓存，
要求几何、拟合策略及拟合函数一致。每次仍重新计算抓持坐标转换、float32检查和原生
校验证据，不共享GPU张量；不同机器人和会话互相隔离，关闭求解后端会清空该缓存。
细长线缆可能需要更多球；需要完整体积覆盖时，使用现有 `bounded` 拟合策略及显式外扩
界限，不能通过丢弃线缆来解决预算不足。捕获几何是规划快照，不预测真实运动期间柔性
线缆的变形。

负载碰撞同步由 MotionPlanner 持有；独立 IK、MPC 在存在规划负载时继续按原有行为
拒绝。这是碰撞规划能力，不证明真实夹持稳定性，也不提供力控制。实际手机、充电头
网格和夹爪接触仍须在具备资产核验的物理任务中验证。

## 显式启用资产碰撞过滤

cuRobo 求解配置 `config.preserve_authored_payload_collision_filters` 默认 `false`。
省略时，即使捕获资产声明了碰撞层，仍保留原有规划碰撞策略。显式设为 `true` 后，
通过配套 cuRobo 的 `MotionPlanner.set_collision_pair_filters` 接口应用载荷与环境
之间双向声明的豁免。只过滤选定成员自身的球索引，其他成员、机器人球和障碍仍参与
检查。缺少接口或同一组合拟合内存在不一致过滤策略时明确失败；移除负载及世界更新
清理过期豁免。无论是否启用，几何与环境摘要都保留过滤元数据。
