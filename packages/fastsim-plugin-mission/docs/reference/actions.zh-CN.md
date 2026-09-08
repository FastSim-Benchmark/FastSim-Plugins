# 最简 Action 配置

[English](actions.md) | [简体中文](actions.zh-CN.md)

标准 Action 只接收本次动作的核心目标。编译器将目标和任务级 actor 绑定展开为
`ActionConfig.motion_list`，仍由现有 Motion 执行链负责捕获、规划、控制、取消与完成。
Action 编译器不访问仿真器，不直接执行控制，也不实现第二套求解器。

## 标准动作

| type | 必填参数 | 展开的 Motion |
| --- | --- | --- |
| `move` | `pose` | `PoseMotion(move)` |
| `navigate` | `position: [x, y]` | `NavigationMotion(navigate)` |
| `move_to_joint_state` | `joints` | `JointMotion(move)` |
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

`retreat`、`safe_release` 本轮暂缓；`pull`、`push`、`pour`、`twist` 尚未加入。
`acquire`、`restore_joint_state`、`fill`、`pull_revolute`、`push_revolute`、
`pull_and_push_revolute` 不再是 Blueprint 标准 Action。
独立 attachment 操作通过 custom 中的 attachment Motion 表达。
入口明确拒绝这些类型和标准动作中的 `motions`、`special`、`lift_distance` 等额外字段。

## 边界接触默认值

`place` 在对应 PoseMotion 上设置 `allow_boundary_collision: end`。
`pick_and_place` 复用 pick、place 的 Motion 组合，只把放置 Motion 改为 `both`。
执行顺序固定为 grasp、close、place、open，不添加 lift、pre-place 或 retreat。
两个 PoseTarget 可以使用独立候选名称。蓝图连线不隐式传递碰撞策略。

custom 中的 PoseMotion、JointMotion 可设置 `allow_boundary_collision`：`none`
（默认）、`start`、`end`、`both`。该值在接纳时冻结，不能通过运行时参数绑定改变。
非默认值要求 cuRobo solver profile 及原生按次调用的边界接触接口；其他后端明确拒绝。
标准 Action 的配置体仍只接受核心目标字段。

求解器根据端点状态捕获明确的碰撞球／静态长方体接触。当前原生契约支持单个规划问题、
每端一个长方体，模型重叠最多 2 mm，脱离／接近间隙为 5 mm。`both` 要求先脱离、
最后再接近，同一支撑面取放也适用。其他世界碰撞配对、网格障碍物、自碰撞和关节限制
继续检查；此接口不会放宽网格支撑面的接触。未发现长方体接触时沿用普通检查，过深或
多支撑面歧义接触明确拒绝。CUDA graph 保持启用，接触请求改变碰撞计算时重新捕获；
接触请求不使用 PRM。

被搬运物体必须已正确纳入碰撞模型。这些选项不负责建立 attachment、整体禁用世界
障碍物或保证物理抓持稳定。参见[组合示例](../../examples/blueprint/minimal-pick-and-place.yaml)。

## 任务级绑定

机器人、控制组、求解器和夹爪关节预设在 `task.actors` 中声明一次。有且仅有一个 actor 时
节点自动选择它；多个 actor 时在 Action 节点同级填写 `actor`。Action 的执行名称直接使用
节点 ID，不再在 `action` 内重复填写 `name` 或 `robot`。

```yaml
schema: mission-blueprint/3
name: minimal-example
entry: close
actors:
  left:
    robot: robot_a
    arm: left_arm
    solver_profile: left_solver
    gripper:
      arm: left_gripper
      open: {finger_joint: 0.04}
      close: {finger_joint: 0.0}
    navigation:
      solver_profile: navigation_solver
close:
  kind: action
  action:
    type: grasp
  next:
    success: [open]
open:
  kind: action
  action:
    type: release
```

只需声明实际使用的绑定。夹爪 open/close 必须来自机器人配置并覆盖同一组关节；缺失时
拒绝编译，不根据关节极限猜测开合方向。`arm` 与 gripper 的控制组可以不同。
`solver_profile` 省略时仍沿用 Motion 原有的直接执行语义，并受现有能力检查约束。

`navigate.position` 使用 world 坐标、单位米。标准动作使用固定 world yaw `0`；需要指定
朝向时使用 custom 的 NavigationMotion。`insert` 仅向 PoseMotion 提供目标，不额外承诺
接触力控制或沿直线插入；这类过程约束属于 Motion/solver 能力。

## 共用 pose 表达

`move`、`pick`、`place`、`insert`、`click` 的 `pose` 均使用现有 `PoseTarget`：
`name`、根 `pose` 和 `trans` 链。坐标系、候选、外部候选源和变换顺序保持原契约。
四元数为 WXYZ，长度为米。Action 不另外接受 object 或 grasp_pose 字段。

```yaml
kind: action
action:
  type: pick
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

物体坐标系的 pick 会把明确的目标物体编入 PoseMotion 的 `grasp_object`，由现有抓取碰撞
策略处理。该字段必须与根 pose 的物体身份一致；custom 的 PoseMotion 也可以显式声明它。
执行器根据 Motion 字段选择策略，不根据外层 Action 类型或 Motion 名称猜测抓取意图。

放置使用期望物体位姿，再链接当前抓持关系：

```yaml
kind: action
action:
  type: place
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

actor 中复用 whole-body 控制组、求解器和精确碰撞许可；每次只传关节和绝对目标角度：

```yaml
actors:
  right:
    robot: g2
    revolute:
      arm: whole_body
      solver_profile: door_qp
      contacts:
        fridge/door_hinge:
          geometry: handle_collision
          robot_frames: [right_finger_a, right_finger_b]
turn:
  kind: action
  action:
    type: revolute
    joint: fridge/door_hinge
    angle: 1.2
```

`joint` 是 `<object>/<authored_joint_name>`，`angle` 为弧度。轴来自物理关节，初始 EE
参考由 RevoluteDoorMotion 在执行时捕获。前提是交互已建立；Action 不抓取、不释放，
也不自动创建 attachment。双手辅助目标等复杂操作直接使用 custom 的 RevoluteDoorMotion。

## 自定义与参数绑定

```yaml
kind: action
actor: left
action:
  type: custom
  motions:
    - name: first
      kind: joints
      arm: left_arm
      joints: {elbow_joint: 0.2}
    - name: second
      kind: joints
      arm: left_gripper
      joints: {finger_joint: 0.04}
```

列表允许 1–1024 个现有 Motion，名称非空且唯一，禁止嵌套 Action。每项仍通过原 Motion
codec、能力接纳和执行检查。仅 custom 可声明既有 `special.pose_bindings`，用于跨 Motion
选择同一个位姿候选。声明顺序就是执行顺序；不同控制组不会被误当成同步执行。

Blueprint 的数值绑定路径直接指向核心参数，例如 `[pose, pose, data, 0, position, 0]`、
`[joints, elbow_joint]` 或 `[angle]`。custom 使用 `[motions, 0, ...]`。身份、坐标系、
actor、关节选择和碰撞许可不能在运行时绑定中改变。重绑定会重新编译 Action 并保留已接纳
的外部候选源；actor 声明进入 Blueprint 摘要和 checkpoint 身份。

旧的具名 Motion 槽位语法不会在运行时自动转换。可使用离线工具生成待审阅文件：

```bash
conda run -n isaac6 python tools/migrate_actions.py old.yaml new.yaml
```

简单 move/joint 转成核心参数；其他已有配方保留为 custom Motion 列表。工具不覆盖已有
目标文件。审阅后重新构建 Plan 和 checkpoint。旧 Task V1 codec 与配方表仅用于内部 IR
和离线迁移，不是 Blueprint 的标准 Action 配置入口。
