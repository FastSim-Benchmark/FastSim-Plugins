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

把下面的 extra link 合入 solver 现有 `robot_cfg.kinematics`，保留完整机器人碰撞
几何与自碰撞配置：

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

Mission 为**每个槽**分配 `attached_object_sphere_budget` 个球，默认 16；自动把槽
加入已配置的碰撞连杆和原生 FK 工具帧，但不作为可选任务末端。每个物体分别执行球
拟合、容量检查、捕获几何摘要、连杆局部回读及世界系 FK 校验。第二份负载上传失败时，
回滚全部负载槽；回滚失败则废弃原生规划器。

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

移除一侧时，使用相同 `robot`、`solver_profile`、`object`、`link`，将 `operation`
设为 `detach`。仅移除该登记，另一侧保持有效；移除物体的捕获几何按原有碰撞、地板
和半径过滤规则回到环境障碍集。此操作不张开夹爪、不改变物理约束。withdrawal recipe
的 `payload` 映射也支持 `link`，checkpoint 保存并恢复每个显式锚点。

负载碰撞同步由 MotionPlanner 持有；独立 IK、MPC 在存在规划负载时继续按原有行为
拒绝。这是碰撞规划能力，不证明真实夹持稳定性，也不提供力控制。实际手机、充电头
网格和夹爪接触仍须在具备资产核验的物理任务中验证。
