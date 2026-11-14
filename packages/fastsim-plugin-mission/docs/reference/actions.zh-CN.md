# 最简 Action 配置

[English](actions.md) | [简体中文](actions.zh-CN.md)

标准 Action 直接指定 `robot`、`solver_profile` 和动作目标，编译器转发到
`ActionConfig.motion_list`。Motion 负责捕获、规划、控制、取消和结束；Action 编译器
不访问仿真器，也不实现求解器或动作结束后的任务评测。

## 标准动作

| type | 必填参数 | 展开的 Motion |
| --- | --- | --- |
| `move` | `ee` + `pose`，或 `targets` | `PoseMotion(move)` 或 `MultiPoseMotion(move)` |
| `navigate` | `position: [x, y]` / `goalset` | `NavigationMotion(navigate)` |
| `move_to_joint_state` | `joints` / `goalset` | `JointMotion(move)` |
| `retreat` | `directions`, `distance` | `PoseMotion(retreat)` |
| `pick` | `pose` | `PoseMotion(grasp)` → `JointMotion(close)` |
| `place` | `pose` | `PoseMotion(place, end)` → `JointMotion(open)` |
| `pick_and_place` | `pick_pose, place_pose` | pick → `PoseMotion(place, both)` → `JointMotion(open)` |
| `revolute` | `joint, angle` | `RevoluteDoorMotion(revolute)` |
| `insert` | `pose` | `PoseMotion(insert)` |
| `click` | `pose` | `JointMotion(prepare)` → `PoseMotion(approach)` → `PoseMotion(press)` → `PoseMotion(retreat)` |
| `grasp` | 无 | `JointMotion(close)` |
| `release` | 无 | `JointMotion(open)` |
| `custom` | `motions` | 按列表顺序执行用户提供的 Motion |

`pick` 在夹爪闭合后结束，不生成 lift。`place` 不生成 pre_place 或释放后的撤离。
后续运动负责自己的接触脱离和路径规划。物理 attachment 和规划 payload 的变化仍须通过
相应 Motion 显式表达，闭合夹爪不会自动建立固定 attachment。

`safe_release` 本轮暂缓；`pull`、`push`、`pour`、`twist` 尚未加入。
`acquire`、`restore_joint_state`、`fill`、`pull_revolute`、`push_revolute`、
`pull_and_push_revolute` 不再是 Blueprint 标准 Action。
独立 attachment 操作通过 custom 中的 attachment Motion 表达。
入口明确拒绝这些类型和标准动作中的 `motions`、`special`、`lift_distance` 等额外字段。

## 多末端同时目标

`move` 可使用 `targets: {tool_frame: PoseTarget, ...}` 同时指定同一机器人至少两个
末端的目标。参见[双末端 Blueprint 示例](../../examples/blueprint/dual-ee-move.yaml)。
将其放入现有 Run 的 `scenario.behavior.task`，再通过 `fastsim run` 执行该 Run。
示例只提供目标，不包含机器人资产，也不证明实际场景可行。机器人须声明两个 tool frame，
所选 cuRobo motion 配置须允许相应双臂关节参与规划。

每个值沿用单末端 `pose` 的 `name`、`pose` 和 `trans` 结构；无额外变换时填写
`trans: []`。每个末端必须恰好解析出一个冻结候选。生产 Mission 路径支持 inline 与准入时冻结的外部来源、world、
robot、EE、object、object-link 坐标系、常量变换和捕获到的 attachment 关系查找。
候选备选集和采样变换会明确拒绝，不隐式配对或做笛卡尔积。EE 相对目标分别使用各自
末端的捕获坐标系。四元数顺序仍为 `[w, x, y, z]`。

全部目标使用同一次一致规划捕获，并组成一个同时满足的 `EndEffectorGoal`。一次
有碰撞检查的 cuRobo 求解生成一条完整关节轨迹，复用现有过期捕获重验证、封口提交和
取消生命周期。控制器收敛后，Motion 还须在同一次已提交的后处理捕获中验证全部末端
到达各自冻结的世界目标。位置距离使用 `postprocess.position_tolerance_m`，四元数
角距离使用 `postprocess.position_tolerance_rad`；同状态捷径也验证全部末端。
只读 Action graph 评估器在同一快照判断全部末端，并逐项报告误差。

`targets` 与 `ee`、`pose`、`hold_axis`、边界接触选项和 withdrawal 互斥。它仅用于
标准 `move`，或声明 `kind: multi_pose`、`robot`、`solver_profile`、`targets` 的
custom Motion。未知末端、缺少多末端联合规划能力的求解器会在控制前被拒绝；生产路径
目前要求 cuRobo，不会退化成两次单臂规划。原有单末端 Action 写法不变。

该接口约束终点位姿，不保证整条路径中的双手相对变换固定，也不增加力控制或双手独立
持物登记。双手独立持物使用显式[规划负载登记](planning-payloads.zh-CN.md)，单臂规划
同样保留另一侧负载。关节锁定约束的是关节坐标，共用底盘或躯干移动仍
可能改变末端的世界位姿。

保留的同步 Task ports 仅支持已准入、每末端一个候选、world 坐标且没有 `trans` 的
目标，通过 `MultiEEPoseSolverPort.solve_multi_ee_pose` 联合求解。动态目标须使用
已安装的 Mission capture 路径。旧异步 Task runtime 与自动原子指标拆解明确拒绝
此 Motion；请使用原生 Mission 执行和 Action graph 评估器，或显式编写原子指标。

## 边界接触默认值

`place` 在对应 PoseMotion 上设置 `allow_boundary_collision: end`。
`pick_and_place` 复用 pick、place 的 Motion 组合，只把放置 Motion 改为 `both`。
执行顺序固定为 grasp、close、place、open，不添加 lift、pre-place 或 retreat。
两个 PoseTarget 可以使用独立候选名称。蓝图连线不隐式传递碰撞策略。

custom 中的 PoseMotion、JointMotion 可设置 `allow_boundary_collision`：`none`
（默认）、`start`、`end`、`both`。该值在接纳时冻结，不能通过运行时参数绑定改变。
非默认值要求 cuRobo solver profile 及原生按次调用的边界接触接口；其他后端明确拒绝。
`move_to_joint_state` 和 `retreat` 也可转发各自 Motion 支持的规划约束。
关节 GoalSet 的接触范围和 `none/start` 限制见 [GoalSet](goalsets.zh-CN.md)。

求解器根据端点状态捕获明确的碰撞球／静态长方体接触。当前原生契约支持单个规划问题、
每端一个长方体，模型重叠最多 2 mm，脱离／接近间隙为 5 mm。`both` 要求先脱离、
最后再接近，同一支撑面取放也适用。其他世界碰撞配对、网格障碍物、自碰撞和关节限制
继续检查；此接口不会放宽网格支撑面的接触。未发现长方体接触时沿用普通检查，过深或
多支撑面歧义接触明确拒绝。CUDA graph 保持启用，接触请求改变碰撞计算时重新捕获；
接触请求不使用 PRM。

被搬运物体必须已正确纳入碰撞模型。这些选项不负责建立 attachment、整体禁用世界
障碍物或保证物理抓持稳定。参见[组合示例](../../examples/blueprint/minimal-pick-and-place.yaml)。

## 机器人和求解配置

不再支持 `task.actors`、节点 `actor` 或 Motion `arm`。标准 Action 直接指定 `robot`；
custom Action 可以提供 `robot` 和 `solver_profile` 默认值，也可以由每个 Motion 自己指定。
一个 Action 只操作一个机器人，节点 ID 就是执行名称。
PoseMotion 要求显式 `ee`，QP 的主、辅助位置及轴向目标同样指定 EE。
夹爪直接使用关节目标；pick/place/click 通过 `gripper.open`、`gripper.close` 提供所需目标。

```yaml
schema: mission-blueprint/3
name: minimal-example
entry: close
close:
  kind: action
  action:
    type: grasp
    robot: robot_a
    joints: {finger_joint: 0.0}
  next:
    success: [open]
open:
  kind: action
  action:
    type: release
    robot: robot_a
    joints: {finger_joint: 0.04}
```

`plugins.mission.config.robots` 每个机器人只声明一个完整模型。solver 文件负责后端构造；
其 `motion` 只提供锁定关节和数值限制，不能选择手臂、EE 或切换模型分支。
适配层根据未锁定关节和已授权的控制范围选择控制目标。
详见[配置](configuration.md)和[固定模型](../interfaces/fixed-model.zh-CN.md)。

导航目标使用 world 米/弧度；`goalset` 提供候选站位或有限区域。
`move_to_joint_state` 接受 `joints` 和/或 `goalset`；`retreat` 将方向与距离范围展开成
EE 候选。候选交给一次原生规划调用选取可行结果，Motion 结束后不再添加任务评测。
详见 [GoalSet](goalsets.zh-CN.md)。

## 导航入口恢复

带求解器配置的 `navigate` Action 和 navigation Motion 支持可选的 `entry_recovery`。
仅在导航求解器明确返回 `no_path`、且尚未提交导航控制时尝试恢复。`free_joints` 必须
恰好声明机器人的三个 embedded base 轴，`unspecified_joints` 保持 `hold_current`。

```yaml
entry_recovery:
  solver_profile: curobo
  offsets: [[-0.3, 0.0], [0.0, 0.4]]
  timeout_s: 180.0
```

恢复求解配置必须支持同一机器人的带碰撞检查的关节撤离；即使最终没有触发恢复，也会在
准备阶段检查该能力。偏移按顺序解释为捕获的底座坐标系中的 XY 平移，以世界 yaw 旋转，
不归一化关节的累计转角。需要 1–16 个不同偏移，每个长度大于 0 且不超过 1 m。
整个恢复过程的超时默认为 60 s，必须大于 0 且不超过 300 s。

对每个候选，Mission 先保持捕获的场景及持物 footprint，规划从候选入口到目标的导航路径，
并独立检查碰撞；再由 cuRobo 规划并执行底座撤离，保持其余关节。只有 `no_path` 或
尚未执行控制、且已完整清理的撤离规划不可行，才允许换下一个候选。控制失败、缺失完成
证据、超时、取消及清理失败均终止恢复。撤离完成后读取实测位置并提交目标状态，重新捕获
场景，再执行一次禁用恢复的普通导航规划；预检路径从不直接执行。整个过程保持逻辑持物
所有权的 fence。候选耗尽时明确失败，不改变碰撞容差，也不启用倒车。

## 关节衔接路径

`move_to_joint_state` 和 custom 中的关节 Motion 可选配置 `transition`，用于后撤、
姿态转换或到达明确声明的导航入口姿态。它基于一次捕获规划两段路径，需要 Mission
的实时 cuRobo 执行入口；不配置时保持原行为。

```yaml
type: move_to_joint_state
robot: g2
solver_profile: curobo
joints:
  joint_mobile_forward: -0.22
  joint_mobile_side: 0.0
  joint_mobile_yaw: 0.0
transition:
  via:
    - {joint_mobile_forward: -0.10}
    - {joint_mobile_forward: -0.15}
  try_direct: false
  timeout_s: 30.0
```

数值使用物理关节坐标，不是 world 位姿或相对位移。上例假定底盘从零开始，具体目标应按
任务设置。`via` 是 1–16 个**备选**中间姿态，不是依次执行的路点。每个非空关节映射叠加
到实测物理起点；未列出的坐标在中间目标中保留实测值，yaw 不归一化到主值区间。
中间姿态只能使用当前 Motion 已明确指定目标或释放的轴，不能越过配置锁和
`hold_current`。第一段对原本 free 且未列出的轴也以实测值为目标；第二段恢复最终 Motion
原有的 goalset/free/hold 策略。

`try_direct` 默认 `true`，先尝试原请求，再按声明顺序尝试备选。每个候选的
“捕获起点→中间姿态”和“中间姿态→最终目标”都成功后才允许提交控制；后半段不可达的
候选整体丢弃。最终目标仍支持 `goalset`。`timeout_s` 默认 30，范围 `(0, 300]`，覆盖
一次捕获内全部候选求解；每次原生调用取剩余总预算和求解器单次时限中的较小值。超时返回
的成功结果仍会丢弃，但不承诺能抢占无响应的 GPU 调用。超时与不可行分别记录，后端错误
或取消立即终止搜索。重新捕获时不会复用旧候选。

两段预检使用同一捕获中的碰撞世界、负载、根位姿、限制和模型。`allow_boundary_collision`
只支持 `none/start`，起始接触许可仅作用于第一段。暂不支持 `hold_axis`，因为分段重新
锚定可能改变原本应保持的世界方向约束。不会对同一个可变 cuRobo 实例并行调用；当前原生
批量运动规划入口尚未承载这条路径要求的姿态与接触语义。

两段预检成功后只执行第一段；其指令网格可以在不改变位置的前提下减慢，使有限差分速度、
加速度、加加速度满足 profile 限制及指令频率限制。收到控制器完成回执后重新捕获实测状态，
重新规划第二段，且不再携带起始接触许可。不将预测轨迹拼入控制，也不修改首点来修补连接。
每段都保留原有对齐、物理关节检查、负载见证、实测状态复核和独立的一次性授权提交。
负载保护覆盖两个阶段，控制提交 ID 在两阶段之间不重用。

捕获过期仅重规划当前尚未执行的阶段。如果第一段执行后第二段失败，Mission 停在中间姿态
并报告失败，不回滚、不重新执行第一段，也不重复之前的抓取或释放。只有第二段完成才算
整个 Motion 完成。原有端到端 `motion_timeout_s` 覆盖两个阶段，Blueprint 超时继续限制整个任务。
更小的衔接预检预算在重新捕获时重置，不替代端到端时限；取消后等待原生工作退出再清理。

`mission.transition.planned` 记录捕获尝试、状态、选中的 `via` 下标（直达时为 null）、
每段结果和耗时。它是规划证据，**不是执行成功**；执行结果使用原有 Motion 完成事件。
`mission.transition.approach.completed` 标记中间阶段完成，最终 postprocess 中包含
`transition_handoff: controller_done_then_recapture` 和第一段的捕获、提交证据。

可将撤离 Motion 放在成功抓取、建立负载之后和导航之前；空手撤离放在释放之后。本功能
不自动插入这些效果、不自动生成合适的中间姿态、不认证下一条导航路径，也未实现执行期间
滚动规划。导航仍基于衔接完成后的实测状态，重新构建并校验完整机器人及负载 footprint。
导航初始碰撞必须有经过验证的三维退出路径；缩小 footprint 或点机器人寻路成功都不能
授权退出。

## 共用 pose 表达

`move`、`pick`、`place`、`insert`、`click` 的 `pose` 均使用现有 `PoseTarget`：
`name`、根 `pose` 和 `trans` 链，以及可选的 `world_offset_m`。坐标系、候选、
外部候选源和变换顺序保持原契约。
四元数为 WXYZ，长度为米。Action 不另外接受 object 或 grasp_pose 字段。

```yaml
kind: action
action:
  type: pick
  robot: robot_a
  solver_profile: arm_solver
  ee: tool
  gripper: {close: {finger_joint: 0.0}}
  pose:
    name: world_to_ee
    pose:
      source: inline
      frame: object
      object: cup
      data:
        - name: grasp
          position: [0, 0, 0.08]
          quaternion: [1, 0, 0, 0]
    trans: []
```

`world_offset_m` 是以米为单位的世界坐标平移，必须包含三个有限数值，不接受布尔值、
其他长度或未知目标字段。默认值为 `[0, 0, 0]`；编码器省略该默认值，保持现有目标文档
不变。执行器先把根 pose 解析到世界坐标，再应用该平移，最后按原顺序计算 `trans` 链：

```text
world_T_result = TranslateWorld(world_offset_m) * world_T_root * root_T_next * ...
```

因此，即使实时物体带有偏航或倾斜，`[0, 0, 0.02]` 也会让目标沿世界 +Z 恰好平移
2 厘米，平移方向不会旋转到物体或工具坐标系。常量关系和实时物体到工具关系的顺序、
旋转以及候选展开保持原行为。例如，自定义提起 Motion 可以使用捕获的物体根位姿及
当前抓持关系：

```yaml
name: world_to_cup
world_offset_m: [0, 0, 0.02]
pose:
  source: inline
  frame: object
  object: cup
  data:
    - name: current_object
      position: [0, 0, 0]
      quaternion: [1, 0, 0, 0]
trans:
  - name: cup_to_ee
    from_object: cup
    to_link: ee
```

目标使用该 Motion 通过校验的规划捕获进行解析。该字段只定义位姿计算；求解器选择、
碰撞策略和夹爪开合顺序仍须在 Motion 中明确配置。`world_offset_m` 非零时，如果根
坐标系是动态坐标系（`object`、`object_link`、`robot` 或 `ee`），或 `trans` 链包含
动态 `from_object` 关系，Action graph 评估必须取得该规划捕获解析出的权威最终世界
目标。缺少该权威目标时，评估保持未知。只读观测快照无法重建规划捕获（`C0`），也不能
把首次观测到的位姿冻结为目标。世界坐标系的根 pose 加纯常量变换链仍支持评估。
偏移为零时沿用现有评估行为。

物体坐标系的 pick 会把明确的目标物体编入 PoseMotion 的 `grasp_object`，由现有抓取碰撞
策略处理。该字段必须与根 pose 的物体身份一致；custom 的 PoseMotion 也可以显式声明它。
执行器根据 Motion 字段选择策略，不根据外层 Action 类型或 Motion 名称猜测抓取意图。
绑定目标只校验碰撞几何存在且身份明确，不会关闭目标物体的碰撞检查。抓取规划期间，
物体主体和把手仍是障碍物；目标存在碰撞时应拒绝规划，不能静默排除整个物体来获得轨迹。

放置使用期望物体位姿，再链接当前抓持关系：

```yaml
kind: action
action:
  type: place
  robot: robot_a
  solver_profile: arm_solver
  ee: tool
  gripper: {open: {finger_joint: 0.04}}
  pose:
    name: world_to_cup
    pose:
      source: inline
      frame: world
      data:
        - name: destination
          position: [0.6, 0.2, 0.1]
          quaternion: [1, 0, 0, 0]
    trans:
      - name: cup_to_ee
        from_object: cup
        to_link: ee
```

`click` 使用固定工具约定：+Z 为按压方向，接近/回撤目标位于 press 目标局部 -Z 方向
2 cm。三个 PoseMotion 绑定同一个候选名称，最终保持夹爪闭合。不同工具方向、距离或
开合过程使用 custom。所有轨迹仍由对应 Motion 执行，不将这些参数暴露为标准 Action 开关。

## 独立 revolute

Action 将显式 EE 和精确接触许可转发给 QP：

```yaml
turn:
  kind: action
  action:
    type: revolute
    robot: g2
    solver_profile: door_qp
    ee: right_gripper_center
    joint: fridge/door_hinge
    angle: 1.2
    contact:
      geometry: handle_collision
      robot_frames: [right_finger_a, right_finger_b]
```

`joint` 是 `<object>/<authored_joint_name>`，`angle` 为弧度。轴来自物理关节，初始 EE
参考由 RevoluteDoorMotion 在执行时捕获。前提是交互已建立；Action 不抓取、不释放，
也不自动创建 attachment。双手辅助目标等复杂操作直接使用 custom 的 RevoluteDoorMotion。

## 自定义与参数绑定

```yaml
kind: action
action:
  type: custom
  robot: robot_a
  motions:
    - name: first
      kind: joints
      joints: {elbow_joint: 0.2}
    - name: second
      kind: joints
      joints: {finger_joint: 0.04}
```

列表允许 1–1024 个现有 Motion，名称非空且唯一，禁止嵌套 Action。每项仍通过原 Motion
codec、能力接纳和执行检查。仅 custom 可声明既有 `special.pose_bindings`，用于跨 Motion
选择同一个位姿候选。声明顺序就是执行顺序；不同控制组不会被误当成同步执行。

Blueprint 的数值绑定路径直接指向核心参数，例如 `[pose, pose, data, 0, position, 0]`、
`[joints, elbow_joint]` 或 `[angle]`。custom 使用 `[motions, 0, ...]`。身份、坐标系、
robot、solver_profile、EE、关节选择和碰撞许可不能在运行时绑定中改变。重绑定会重新编译 Action 并保留已接纳
的外部候选源；机器人和求解配置引用进入 Blueprint 摘要和 checkpoint 身份。

旧的具名 Motion 槽位语法不会在运行时自动转换。可使用离线工具生成待审阅文件：

```bash
conda run -n isaac6 python tools/migrate_actions.py old.yaml new.yaml
```

简单 move/joint 转成核心参数；其他已有配方保留为 custom Motion 列表。工具不覆盖已有
目标文件。审阅后重新构建 Plan 和 checkpoint。旧 Task V1 codec 与配方表仅用于内部 IR
和离线迁移，不是 Blueprint 的标准 Action 配置入口。

离线迁移工具可展开旧 actor；迁移后需把历史 EE 别名明确映射到模型原生 frame。
运行时不会把控制组名称当作 EE，也不会自动兼容旧格式。

## 每个 Motion 的约束

在 `solvers` 中对每个机器人/后端声明一次，`motion` 保存数值默认值。Action 以及
使用求解器的 Motion 可以通过 `constraints` 覆盖：

```yaml
robot: g2
solver_profile: curobo
constraints:
  lock_joints: {except: [right_arm_joint, wrist_joint]}
  limits:
    velocity: {wrist_joint: 0.3}
```

`lock_joints` 整体替换；`limits` 按物理量、关节
合并，标量替换该物理量所有关节的限值。Motion 设置优先于 Action 默认值。未覆盖的
字段保留求解器默认值，包括局部限值表未提到的关节，且不得超过机器人构造上限。
QP 支持速度限值，导航还支持 `stationary_tolerance`。

Motion 覆盖锁定关节或速度、加速度、加加速度时，求解器中声明的
`motion.position_bounds` 仍保持为硬边界；空的 `constraints` 对象也不会移除边界。
位置边界由求解器 profile 选择，`constraints.position_bounds` 不是受支持的逐 Motion 字段。

约束在蓝图准入后不可修改，并参与资源预留。自动生成的夹爪指令以及 attachment、
fluid 操作不继承求解器约束。每次规划捕获重新应用锁定与限值，模型、EE 列表和
后端身份保持一致。Motion 结束后不执行任务评测。

## 动作完成前的避障撤离

Action 可配置 `withdrawal`，把避障撤离纳入完成条件。执行顺序为：原动作配方执行一次，
按显式配置更新规划负载关系，再执行撤离。只有撤离控制器结束且新观测验证关节终点后，
Mission 才报告整个动作完成。撤离失败或取消会终止动作，不会重新执行已完成的闭爪、张爪等效果。

```yaml
type: pick
robot: g2
solver_profile: curobo
ee: right_gripper_center
pose:
  name: world_to_ee
  pose:
    source: inline
    frame: object
    object: cup
    data:
      - name: grasp
        position: [0, 0, 0.1]
        quaternion: [1, 0, 0, 0]
  trans: []
gripper:
  open: {finger_joint: 0.0}
  close: {finger_joint: -0.02}
withdrawal:
  type: retreat
  solver_profile: curobo
  ee: right_gripper_center
  payload: {operation: attach, object: cup}
  directions: [[0, 0, -1], [0, 1, -1]]
  distance: {minimum: 0.15, maximum: 0.25, count: 3}
```

示例中的关节、抓取变换、方向用于说明格式，并非 G2 标定值。`retreat` 根据**执行撤离时
实测的工具坐标系**生成最多 256 个候选终点。方向仅定义终点射线；实际执行路径由避障
轨迹规划求解，不是笛卡尔直线插值。规划包含完整求解器机器人、自碰撞和已注册负载。
求解器选择可行终点，不代表对所有“撤离终点—下一动作入口”组合求全局最优。

也可使用 `withdrawal.type: move_to_joint_state`，配置现有关节策略、目标集合、数值约束
和可选的双段 `transition`，完成具有显式保持轴、自由轴的全身撤离或收拢。其关节目标和
`transition.via` 仍为物理关节绝对坐标。两种方式都必须显式指定解析到 cuRobo 的
`solver_profile` 和 `payload`；继承父动作机器人，禁止嵌套撤离。

- `pick` 必须用 `payload: {operation: attach, object: <抓取物体>}`，物体必须与物体坐标系抓取目标一致。
- `place`、`pick_and_place` 必须用 `payload: {operation: detach, object: <所持物体>}`。
- 其他配方可显式用 `payload: unchanged`，或同样的 attach/detach 配置；unchanged 要求已有关系正确。

这里更新的是规划关系，不创建物理焊接，也不证明抓取或支撑稳定。物理连接变化仍须在
custom Action 中显式配置 Motion。缺失或不一致的负载通过现有捕获连接校验拒绝；释放物体
重新成为环境障碍。动作级 constraints 同样作用于撤离，撤离内的 constraints 覆盖同名默认值。

撤离默认 `allow_boundary_collision: none`。关节撤离仅在显式指定
`contact_scope: attached_object` 时可使用 `start`，由 `max_initial_penetration` 限制
现有原生接触分离约束。这仅允许已捕获负载从支撑面分离，不允许机器人任意碰撞。
end/both、机器人范围的 start，以及位姿撤离的所有边界豁免都会被拒绝。因此，位姿撤离
起点不合法时会失败；适用时应明确配置负载范围的关节分离。无求解器直控、Lula 和仅命令
下发完成均不能用于撤离。序列化的 pose/joints Motion 保留 `withdrawal: true`，确保准入
和执行阶段不会丢失这些要求。

规划使用新鲜几何、模型对齐、负载见证和有界求解，保留正常的一次性提交前复验和捕获过期
重试上限。无解、超时、证据过期、能力缺失或取消均不能降级为直控。
`mission.withdrawal.started`、`mission.withdrawal.completed` 标识撤离边界；完成事件在
实测终点验证之后、`mission.action.completed` 之前发布。

实测撤离终态就是下一 Motion 的实测起态。下一 Motion 仍独立执行新鲜规划和碰撞检查，
导航仍使用完整 footprint。本功能**尚不自动识别危险区、不自动跳过不必要的撤离、不根据
预测手臂姿态预认证下一段导航，也不并发调用共享可变求解器**。作者指定撤离候选和作用
范围；撤离成功不等于后续导航或操作一定可行。避障保证受捕获模型、配置的几何/过滤范围
及原生路径验证约束，不是对执行中任意新出现障碍的保证。

## 显式保持静止接触

位姿动作的 `stationary_contact_links` 可与 `allow_boundary_collision: start`
组合，要求安装的 cuRobo 支持混合保持与离开接触。保持球不会被重复捕获为离开球：
前者须固定，后者须在不加深接触的条件下分离。组合仍限制最多八个支撑、初始重叠
2 mm、离开间隙 5 mm，并检查其他全部碰撞对。拒绝 end、both 和 withdrawal 组合。
该选项默认空，仅描述规划接触，不连接手部，也不证明物理抓持。
