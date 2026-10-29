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

普通无规划器关节指令保留实测首帧和原始快照。未来指令中省略的 `hold_current`
坐标若仅在已有 captured-hold 数值舍入预算内略超快照物理限位，则使用未修改的
限位边界作为保持指令；超出预算仍拒绝。显式目标不会截断，包括恰好等于实测值的
目标；自由坐标不会被改为保持。每个未来终点都必须满足精确的物理限位。
启用和未启用 world capture 时采用同一规则。提交前的定时诊断保留实际两帧指令、
关节职责、SI 单位、来源标识及纠正项，控制失败时也可追溯。物理释放准入、显式释放
保持及连续已应用参考事务仍使用各自精确的区段和所有权检查，不应用普通省略保持投影。

运行时 `prepare` 还会使用当次公开 `scene.query` catalog，检查所有已展开关节 Motion
的显式绝对数值目标，包括后续阶段和所选求解坐标之外的关节。非法数值目标在任何
控制提交前拒绝。该检查不提前解析未来快照、GoalSet 采样、相对目标或 IK，
也不表示离线编译或发布已验证仿真器的有效限位。执行时的快照、规划与控制重新验证仍然保留。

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

## 有界指令完成

无规划器的关节运动默认使用 `completion: controller_done`。显式配置
`completion: all_frames_applied` 后，按速度约束定时的指令序列执行完即结束，
不要求所指定的关节实际到达目标。该模式要求 `world_capture.enabled: true`；
仍读取并保留新的实测位置，检查未指定关节的保持约束。控制拒绝、取消、
代际失效和其他执行错误仍然失败，时长与超时仍受 Mission 配置约束。

采用不检测接触的模拟抓取时，在 `pick` 动作中设置
`gripper.close_completion: all_frames_applied`。它只改变闭合步骤，
抓取接近、开夹爪、导航和放置保留原检查。后续 attach 动作可在闭合结束后
模拟抓取；事件明确记录 `verification_mode: command_frames_applied` 和
`contact_verified: false`，不将其视为真实夹持成功的证据。

以此显式模式结束的动作也跳过可选的动作后场景静止等待，使下一步 attach 可以立即执行。启动时和其他动作边界的稳定检查保持不变。

### 锁定关节实测位置容差

cuRobo 的数值 `motion` profile 可声明 `held_position_tolerances`，以稀疏映射为
锁定关节指定有限、非负的 SI 位置容差（米或弧度），默认零。它仅允许锁定关节的
实测位置在声明容差内略超构造限位。规划仍固定在实际捕获位置，碰撞几何使用
该实测位置，不截断测量值，也不放宽活动关节的运动范围。显式逐次请求的
`position_bounds` 始终为硬限位，包括锁定关节。每个新动作先恢复构造限位，再应用
新捕获的固定值。

该字段不是运动目标容差，不修改物理限位，也不绕过控制准入。未知关节、非锁定关节、
非有限或负容差以及不支持的后端都会被拒绝。动作覆盖若解锁仍配置容差的关节也会
被拒绝；需要运动时应使用没有该容差的独立 profile。例如
`held_position_tolerances: {finger_slide: 0.00005}` 仅允许该已锁定滑块最多
50 微米的实测限位超出量。


### 导航与移动操作的 yaw 硬限位

导航请求将采集到的底盘 yaw 物理限位平移到世界朝向分支，平移量为
`world_start_yaw - current_raw_yaw`，经 `NavigationPlanRequest.yaw_bounds`
传给原生 `PlanRequest.yaw_bounds`。目标朝向仍允许整圈等价；单侧限位用无穷端点，
无限位时省略区间。连续轨迹必须从实测原始关节值开始并始终位于物理区间内，
不能通过逐点取模制造不连续指令。提交前仍保留独立的物理限位检查。

该能力需要重新构建支持 `yaw_bounds` 的 FastSim-Navigation 绑定；旧绑定明确拒绝
有界请求，不做静默降级。无需新增动作配置，不修改机器人构造限位或碰撞检查。
有界路线保留解析直线、圆弧和旋转段，暂不使用尚未证明内部 yaw 极值安全的
可选 Bezier 平滑。

移动操作将物理 yaw 上下限减去实测底盘朝向锚点，通过
`MotionConfiguration.position_bounds` 传入局部求解坐标系。这些可选 SI 区间
只能收窄构造限位，空映射恢复默认范围；显式区间也约束实测保持值。
cuRobo 更新已有规划器，不支持此能力的适配器拒绝非空区间。Mission 在提交前
检查映射回物理坐标的每个轨迹点，不逐点环绕角度。
