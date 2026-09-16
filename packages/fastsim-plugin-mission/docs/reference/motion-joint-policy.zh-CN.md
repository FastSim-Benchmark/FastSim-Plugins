# Motion 关节规则

[English](motion-joint-policy.md)

## 配置职责

机器人构建上限由 `robots` 声明；求解器 `motion` profile 通过 `lock_joints` 和
`limits` 声明数值默认值。任务通过 `solver_profile` 选择配置，Action 和 Motion 的
`constraints` 可以覆盖本次调用的默认值，不重建机器人模型。Motion 覆盖优先于
Action 覆盖。限值不能超过机器人构建上限；WholeBodyQP 不支持加速度和 jerk 覆盖。

任务通过 `free_joints` / `unspecified_joints` 等字段表达目标、采样和运动逻辑。
`free` 不会提高解析后的速度上限，也不能解除解析后的锁定；显式释放已锁定关节会报冲突。
未提及关节的默认保持属于单次运动语义。集成层采集实际位置，将解析后的保持值和限值
传入 UniSolver。参见[机器人配置](robot-configuration.zh-CN.md)。

关节目标、Posture、导航和开门 Motion 统一按本次运动开始时的状态解析。
配置锁定关节始终使用实际采集的 SI 位置，动作目标或 `free_joints` 不能覆盖它。
底盘保持坐标也采用实际值，不要求为零。mimic、物理闭环、关节限位、速度限制及碰撞约束
仍属于模型约束，`free` 不会解除它们，也不会使从动关节变成独立自由度。

| 声明 | 行为 |
| --- | --- |
| 配置声明 lock | 全程保持本次采集的位置 |
| 动作声明关节目标 | 向目标运动 |
| 动作声明 free_joints | 不增加位置保持或终点目标 |
| 未提及关节 | 默认保持本次采集的位置 |

`unspecified_joints` 默认是 `hold_current`；显式设为 `free` 时放开未提及关节，
配置锁定仍然有效。目标、Posture 采样目标和自由声明必须互不重叠；冲突和未知关节报错。
规划器可以选择让自由关节不动。当前值来自同一次状态采集，不随控制帧重新取值；
下一条 Motion 重新采集。原有采集失效和执行交接检查仍有效。

**PoseMotion 是明确的例外：**规划组内所有未锁定关节均可用于 IK，
无需额外声明 `free_joints`，只受配置锁定约束。流体和附着操作没有关节规划变量，
不接受这些关节策略字段。

```yaml
- name: shoulder-move
  kind: joints
  robot: g2
  solver_profile: right_arm
  joints: {shoulder: -0.8}
  free_joints: [wrist]
  unspecified_joints: hold_current
- name: base-move
  kind: navigation
  robot: g2
  solver_profile: navigation
  free_joints: [base_x, base_y, base_yaw]
  pose: {x: 1.0, y: 0.0, yaw: 0.0}
```

JointMotion 的单目标和 GoalSet 使用同一解析器。cuRobo 的部分关节目标通过原生
posture 规划接口施加全程保持。自由关节统一在 Motion 顶层声明，重叠声明报错。
旧 Posture 的显式迁移见 [GoalSet](goalsets.zh-CN.md)。
直接插值可选择让自由关节保持原值。Lula 的 Mission 适配仍仅支持 PoseMotion，
本规则没有额外引入其关节轨迹能力。

导航必须显式声明自由度，通常列出底盘三个坐标。SE(2) 路径生成器保持原有算法，
适配层在提交前逐采样点检查保持关节，拒绝移动保持坐标的路径；
不保证能在部分坐标锁定时找到可行路径。
开门 QP 通过 `WholeBodyProblem.held_positions` 接收实际采集的保持值。
几何交接可为明确的张开目标解除动作的隐式保持，但不能覆盖配置锁定。
末端的张开目标不再要求属于配置锁定关节。

标准 `move_to_joint_state`、`navigate`、`revolute` Action 会将 `free_joints` 和
`unspecified_joints` 传入生成的 Motion。抓取/释放的关节目标遵循默认规则。
旧导航和开门配置若依赖隐式自由，需要明确迁移；省略字段不会静默保留旧行为。

Action 能力预检会检查目标、自由关节以及采样/候选中的关节名是否属于已准入的控制组，
不要求为控制组的每个关节填写固定目标。省略的关节按共享的保持/自由策略从执行快照解析；
未知关节名仍在执行前拒绝。
