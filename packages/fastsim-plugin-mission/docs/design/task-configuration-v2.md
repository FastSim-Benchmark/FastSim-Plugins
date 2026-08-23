# Task Configuration V2 Design Draft / Task 配置 V2 设计草案

## 1. Status and scope

This document proposes a future `format_version: 2` configuration. It captures
the intended model for Task-owned joint bindings, Task-owned solver objects,
fixed and user-composed Actions, dynamic frames, and bounded control flow. It
is a design contract, not an implemented format. The current loader accepts
only the canonical V1 schema described in
[`../reference/configuration.md`](../reference/configuration.md).

The proposal deliberately keeps deployment, IPC, credentials, and simulator
handles outside Action bodies. A V2 document may declare how Task-owned solver
objects are constructed, but Actions refer to those objects only by local ID.
The decoder, admitted values, and ownership runtime belong to the `ruletask`
namespace; `ruletask.unisolver` remains its private nested solver namespace.

## 1. 状态与范围

本文提出未来的 `format_version: 2` 配置，描述 Task 持有的 joint binding、Task
持有的 solver 对象、固定及用户组装的 Action、动态 frame，以及有界控制流。这是
设计契约，不是已经实现的格式。当前加载器只接受
[`../reference/configuration.md`](../reference/configuration.md) 中定义的 V1
规范模式。

本提案仍然禁止在 Action body 中放入部署、IPC、凭证或模拟器 handle。V2 文档可以
声明如何创建 Task 持有的 solver 对象，但 Action 只能通过局部 ID 引用这些对象。
decoder、admitted value 与持有关系 runtime 属于 `ruletask` 命名空间；
`ruletask.unisolver` 继续作为其私有内嵌 solver 命名空间。

## 2. Design goals

- Keep user-defined IDs user-defined. Names such as `gripper_l`, `nav_joints`,
  and `arm1` carry identity, not framework-defined meaning.
- Distinguish a single-joint binding from a multi-joint binding structurally.
  A single binding ID directly represents its one joint.
- Resolve joint references and named joint states once before execution, then
  freeze the resulting absolute targets.
- Resolve dynamic simulator frames from live state for every execution attempt.
- Keep fixed Action types recipe-checked, while providing a dedicated `custom`
  Action type for an explicit user-authored Motion sequence.
- Model retries and recovery as bounded, deterministic control flow rather than
  as an Action-local retry shortcut.
- Create each configured solver object once, let the Task own it, and close it
  deterministically when the Task terminates.
- Reject unknown fields, ambiguous unions, dangling references, and unbounded
  cycles before execution.

## 2. 设计目标

- 用户定义的 ID 保持由用户决定。`gripper_l`、`nav_joints`、`arm1` 等名称只表示
  身份，不携带框架强加的语义。
- 从结构上区分单关节 binding 和多关节 binding；单关节 binding 的 ID 直接代表
  该关节本身。
- 在执行前只解析一次 joint 引用和 named joint state，并冻结得到的绝对目标值。
- 每次执行 attempt 都根据模拟器实时状态重新解析动态 frame。
- 固定 Action type 继续校验封闭配方，同时提供专用的 `custom` Action type，让用户
  显式编写 Motion 序列。
- 将重试和恢复建模为有界、确定的控制流，而不是 Action 局部的重试快捷字段。
- 每个 solver 配置只创建一个对象，由 Task 持有，并在 Task 结束时确定性关闭。
- 执行前拒绝未知字段、有歧义的联合类型、悬空引用和无界循环。

## 3. Complete example

The example below demonstrates all central concepts. Numeric poses are
illustrative. External joint paths such as `robot1.left_gripper_joint` are
resolved by the simulator adapter during preparation.

```yaml
format_version: 2
id: pick_then_navigate

robot_joint_binding:
  # A single-joint binding. The ID gripper_l directly represents this joint.
  gripper_l:
    joint: robot1.left_gripper_joint
    named_states:
      opened: 0.0
      closed: 2.0

  # A regular multi-joint binding. Member names are local to this binding.
  arm_pose_joints:
    joints:
      shoulder: robot1.left_shoulder_joint
      elbow: robot1.left_elbow_joint
    named_states:
      folded:
        shoulder: 0.0
        elbow: 1.2

  # A navigation binding has exactly these three entries in this order.
  nav_joints:
    - forward_joint: robot1.mobile_joint_x
    - side_joint: robot1.mobile_joint_y
    - yaw_joint: robot1.mobile_joint_yaw

solver:
  - arm1:
      type: curobo
      config:
        robot_config: curobo.yml
  - navigation:
      type: navigation
      config:
        robot_frame: mobile_base_link
        planning_frame: world

actions:
  - pick_cup:
      type: pick
      robot: robot1
      motions:
        pre_grasp:
          kind: pose
          arm: left_arm
          solver: arm1
          pose:
            source: inline
            frame: cup_a
            data:
              - id: primary
                position: [0.0, 0.0, 0.12]
                quaternion: [1.0, 0.0, 0.0, 0.0]
        grasp:
          kind: pose
          arm: left_arm
          solver: arm1
          pose:
            source: inline
            frame: cup_a
            data:
              - id: primary
                position: [0.0, 0.0, 0.02]
                quaternion: [1.0, 0.0, 0.0, 0.0]
        close:
          kind: joint
          arm: left_arm
          joint: gripper_l
          target:
            named_state: closed
          attachment:
            operation: attach
            object: cup_a
            link: body
        lift:
          kind: pose
          arm: left_arm
          solver: arm1
          pose:
            source: inline
            frame: ee
            data:
              - id: lift_120mm
                position: [0.0, 0.0, 0.12]
                quaternion: [1.0, 0.0, 0.0, 0.0]
        orient: null
      pose_bindings:
        - motions: [pre_grasp, grasp]

  - clear_pick_area:
      type: custom
      robot: robot1
      motions:
        - open_gripper:
            kind: joint
            arm: left_arm
            joint: gripper_l
            target:
              named_state: opened
        - retreat:
            kind: pose
            arm: left_arm
            solver: arm1
            pose:
              source: inline
              frame: ee
              data:
                - id: retreat_50mm
                  position: [0.0, 0.0, -0.05]
                  quaternion: [1.0, 0.0, 0.0, 0.0]

  - nav:
      type: navigate
      robot: robot1
      motions:
        navigate:
          kind: navigation
          solver: navigation
          nav_joints: nav_joints
          target:
            x: 1.0
            y: 2.0
            yaw: 3.14

control_flow:
  entry: pick_cup
  transitions:
    - from: pick_cup
      when:
        status: succeeded
      goto: nav

    - from: pick_cup
      when:
        status: failed
        error:
          origin: simulator
          code: motion_blocked
          retry_hint: retry
      goto: clear_pick_area
      restore:
        action_entry: pick_cup
      max_uses: 2

    - from: clear_pick_area
      when:
        status: succeeded
      goto: pick_cup
      max_uses: 2
```

If `pick_cup` succeeds, execution goes to `nav`. A typed, retryable
`motion_blocked` failure restores the latest snapshot taken before `pick_cup`,
runs the explicit recovery Action, and then returns to `pick_cup`. Each cyclic
edge is bounded. If no transition matches, the Action result becomes the Task
result.

## 3. 完整示例

上面的示例覆盖了所有核心概念，其中位姿数值仅用于说明。类似
`robot1.left_gripper_joint` 的外部 joint 路径由模拟器适配器在准备阶段解析。

如果 `pick_cup` 成功，执行进入 `nav`。如果收到来自模拟器、错误码为
`motion_blocked` 且明确允许重试的失败，运行时恢复最近一次进入 `pick_cup` 前的
snapshot，执行显式恢复 Action，然后返回 `pick_cup`。每条循环边都有次数上限。
没有 transition 匹配时，当前 Action 的结果直接成为 Task 结果。

## 4. Root document

The root object contains exactly these fields:

| Field | Type | Required | Meaning |
| --- | --- | --- | --- |
| `format_version` | integer | yes | Must be `2` for this proposal and must be the first field. |
| `id` | local ID | yes | Stable Task identity within the caller's scope. |
| `robot_joint_binding` | mapping | no | User-defined binding IDs resolved once before execution; defaults to empty. |
| `solver` | ordered array | no | Solver object declarations in creation order. |
| `actions` | non-empty ordered array | yes | Singleton mappings whose key is the Action ID. |
| `control_flow` | object | no | Explicit entry and conditional transitions. |

Unknown root fields are rejected. `solver` may be omitted when no Motion names
a solver. `control_flow` may be omitted for strictly sequential execution in
`actions` array order.

A local ID is a non-empty string matching `[A-Za-z_][A-Za-z0-9_-]*`. Local IDs
must not contain dots. Dots remain allowed in external simulator paths because
those paths are opaque adapter inputs.

## 4. 根文档

根对象只包含以下字段：

| 字段 | 类型 | 必填 | 含义 |
| --- | --- | --- | --- |
| `format_version` | integer | 是 | 本提案必须为 `2`，且必须是第一个字段。 |
| `id` | local ID | 是 | 调用方作用域内稳定的 Task 身份。 |
| `robot_joint_binding` | mapping | 否 | 用户定义的 binding ID，在执行前解析一次；默认为空。 |
| `solver` | 有序数组 | 否 | 按创建顺序排列的 solver 对象声明。 |
| `actions` | 非空有序数组 | 是 | 单键 mapping，key 即 Action ID。 |
| `control_flow` | object | 否 | 显式入口和条件 transition。 |

未知根字段一律拒绝。如果所有 Motion 都没有引用 solver，可以省略 `solver`。如果
严格按照 `actions` 数组顺序执行，可以省略 `control_flow`。

local ID 必须是匹配 `[A-Za-z_][A-Za-z0-9_-]*` 的非空字符串，不允许包含点号。
外部模拟器路径是适配器处理的不透明输入，因此其中仍然允许点号。

## 5. Joint bindings

`robot_joint_binding` is a tagged structural union with three non-overlapping
forms. A binding must match exactly one form.

### 5.1 Single-joint binding

```yaml
gripper_l:
  joint: robot1.left_gripper_joint
  named_states:
    opened: 0.0
    closed: 2.0
```

The binding ID `gripper_l` directly represents the resolved joint. No member
alias such as `joint1` is introduced. `named_states` maps state IDs to finite
absolute targets. Units follow the resolved joint definition.

### 5.2 Multi-joint binding

```yaml
arm_pose_joints:
  joints:
    shoulder: robot1.left_shoulder_joint
    elbow: robot1.left_elbow_joint
  named_states:
    folded:
      shoulder: 0.0
      elbow: 1.2
```

`joints` maps local member IDs to external joint paths. Every group-level named
state must provide the complete member set. Partial targets remain possible in
an individual Motion, but a named state is complete so its meaning is stable.

### 5.3 Navigation-joint binding

```yaml
nav_joints:
  - forward_joint: robot1.mobile_joint_x
  - side_joint: robot1.mobile_joint_y
  - yaw_joint: robot1.mobile_joint_yaw
```

This form must contain exactly three singleton mappings with these names and in
this order. The binding ID `nav_joints` remains user-defined. The fixed member
names and order are a downstream navigation adapter contract.

### 5.4 Resolution and freezing

Before execution, the simulator adapter resolves every external path to one
canonical joint identity. Resolution must reject missing joints, duplicate
resolved identities, and a binding whose shape does not match its use.

The preparation step expands every `named_state` reference into finite absolute
targets and freezes the result in the admitted Task. Joint paths and named
states are not resolved again during control-flow loops or retries. Resolution
errors are typed configuration/admission failures and do not start execution.

## 5. Joint binding

`robot_joint_binding` 是包含三种互不重叠结构的联合类型，一个 binding 必须且只能
匹配其中一种。

### 5.1 单关节 binding

在单关节形式中，binding ID `gripper_l` 直接代表解析后的关节，不再引入
`joint1` 之类的成员别名。`named_states` 将状态 ID 映射为有限的绝对目标值，单位
由解析后的 joint 定义决定。

### 5.2 多关节 binding

`joints` 将局部成员 ID 映射为外部 joint 路径。每个组级 named state 必须提供
完整的成员集合，以保持其含义稳定。单个 Motion 仍可写部分目标，但 named state
本身必须完整。

### 5.3 导航 joint binding

导航形式必须恰好包含三个单键 mapping，名称和顺序依次为 `forward_joint`、
`side_joint`、`yaw_joint`。`nav_joints` 这一 binding ID 仍由用户定义；固定的是
成员名和顺序，因为它们属于下游导航适配器契约。

### 5.4 解析与冻结

执行前，模拟器适配器将每个外部路径解析成规范 joint 身份。解析必须拒绝不存在的
joint、重复解析到同一身份的 joint，以及与使用方式不匹配的 binding 结构。

准备阶段把所有 `named_state` 引用展开成有限的绝对目标值，并冻结到 admitted
Task 中。之后的控制流循环或重试不会再次解析 joint 路径和 named state。解析错误
属于强类型配置或 admission 失败，不会启动执行。

## 6. Solver declarations and ownership

`solver` is an ordered array of singleton mappings. The key is a user-defined
solver object ID. `type` selects a registered typed factory; `config` is decoded
by that solver type's strict configuration decoder.

```yaml
solver:
  - arm1:
      type: curobo
      config:
        robot_config: curobo.yml
```

The runtime validates all declarations, creates one object per ID before Motion
execution, and stores the objects in the RuleTask execution aggregate. Creation
follows document order; cleanup follows reverse order. If creation fails, every
already-created object is closed before returning a typed error.

A Motion field such as `solver: arm1` resolves directly to the created object.
It is not a solver profile. Solver IDs must be unique, and every Motion
reference must resolve. Solver objects, callbacks, handles, and credentials are
never serialized into an Action.

## 6. Solver 声明与所有权

`solver` 是由单键 mapping 组成的有序数组，key 是用户定义的 solver 对象 ID。
`type` 选择已注册的强类型工厂，`config` 由该 solver type 自己的严格配置解码器
处理。

运行时先校验全部声明，再在 Motion 执行前为每个 ID 创建一个对象，并由 RuleTask
execution 聚合根持有。创建顺序与文档顺序一致，关闭顺序相反。如果中途创建失败，
已经创建的对象全部关闭后再返回强类型错误。

Motion 中的 `solver: arm1` 直接解析到已创建对象，不代表 solver profile。solver
ID 必须唯一，每个 Motion 引用都必须存在。solver 对象、callback、handle 和凭证
绝不会被序列化进 Action。

## 7. Actions

Each `actions` element is a singleton mapping. Its key is the Action ID; the
body contains `type`, `robot`, and `motions`, plus fields permitted by that
Action type. Action IDs are unique within the Task.

### 7.1 Fixed Actions

A fixed Action type has a closed named recipe. Its `motions` value is a mapping
of recipe slot names to Motion bodies. Mapping order does not determine
execution order; the recipe does. Optional fixed slots must be present with
`null` when unused.

The following recipe symbols are used: `P` is pose, `J` is either single- or
multi-joint, and `N` is navigation. `+attach` and `+detach` are tail operations
of their owning Motion.

| Action type | V2 fixed recipe |
| --- | --- |
| `move` | `P(move)` |
| `navigate` | `N(navigate)` |
| `move_to_joint_state` | `J(move)` |
| `restore_joint_state` | `J(restore)` |
| `retreat` | `P(retreat)` |
| `grasp` | `J(close)` |
| `release` | `J(open+detach)` |
| `safe_release` | `J(partial_open+detach) -> P(retreat) -> J(open)` |
| `acquire` | `P(pre_grasp)? -> P(grasp) -> J(close+attach)` |
| `pick` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(lift) -> P(orient)?` |
| `place` | `P(pre_place)? -> P(place) -> J(open+detach) -> P(retreat)?` |
| `insert` | `P(pre_insert)? -> P(insert) -> J(open+detach)? -> P(retreat)?` |
| `pull` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(pull)` |
| `push` | `J(prepare) -> P(approach) -> P(push) -> P(retreat)?` |
| `click` | `J(prepare) -> P(approach) -> P(press) -> P(retreat) -> J(open)?` |
| `twist` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(twist_001..N) -> J(open+detach) -> P(retreat)?` |
| `pour` | `P(pre_pour)? -> P(pour_001..N)` |
| `pull_revolute` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(pull_arc_001..N) -> J(partial_open+detach) -> P(retreat) -> J(open)` |
| `push_revolute` | `J(prepare) -> P(approach) -> P(push_arc_001..N) -> P(clearance) -> J(open)?` |
| `pull_and_push_revolute` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(pull_arc_001..N) -> P(push_arc_001..N) -> J(partial_open+detach) -> P(retreat) -> J(open)` |
| `pick_and_place` | `P(pre_grasp)? -> P(grasp) -> J(close+attach) -> P(lift) -> P(pre_place)? -> P(place) -> J(open+detach) -> P(retreat)?` |

Numbered series start at `001`, use three digits, remain contiguous, and contain
at least one Motion.

### 7.2 Custom Action

`type: custom` is the only user-composed Action. Its `motions` value is a
non-empty ordered array of singleton mappings. The key is the Motion ID, and
array order is execution order.

```yaml
- user_sequence:
    type: custom
    robot: robot1
    motions:
      - open:
          kind: joint
          arm: left_arm
          joint: gripper_l
          target: {named_state: opened}
      - move_back:
          kind: pose
          arm: left_arm
          solver: arm1
          pose:
            source: inline
            frame: ee
            data:
              - id: retreat
                position: [0.0, 0.0, -0.05]
                quaternion: [1.0, 0.0, 0.0, 0.0]
```

A custom Action does not inherit the meaning or success contract of `pick`,
`place`, or another fixed Action. It succeeds only when every listed Motion and
every attached tail operation succeeds. It cannot call child Actions, generate
hidden Motions, or contain another control-flow graph.

## 7. Action

`actions` 的每个元素都是单键 mapping，key 是 Action ID；body 包含 `type`、
`robot`、`motions`，以及该 Action type 允许的其他字段。Task 内 Action ID 唯一。

### 7.1 固定 Action

固定 Action type 具有封闭的命名配方。`motions` 是从配方槽位名到 Motion body 的
mapping。mapping 书写顺序不决定执行顺序，配方才决定顺序。固定可选槽位不用时也
必须写成 `null`。

表中的 `P` 表示 pose，`J` 表示单关节或多关节，`N` 表示 navigation；
`+attach` 和 `+detach` 是所属 Motion 的尾部操作。编号序列从 `001` 开始，固定
三位、连续且至少包含一个 Motion。

### 7.2 Custom Action

`type: custom` 是唯一允许用户自由组装的 Action。它的 `motions` 是非空有序数组，
每项都是单键 mapping；key 是 Motion ID，数组顺序就是执行顺序。

custom Action 不继承 `pick`、`place` 或其他固定 Action 的含义与成功契约。只有
所有显式 Motion 及其尾部操作全部成功，它才成功。custom Action 不能调用子
Action、生成隐藏 Motion，也不能嵌套另一张控制流图。

## 8. Motion types

Motion `kind` is a closed discriminator. A Motion matches exactly one body
shape.

### 8.1 Pose Motion

Required fields are `kind: pose`, `arm`, and `pose`. `solver` is optional; when
present it must reference a configured solver object. `attachment` is optional
only where the Action recipe permits it. With no solver, the resolved target is
submitted directly to a simulator adapter that supports direct pose execution.

| Field | Type | Required | Meaning |
| --- | --- | --- | --- |
| `kind` | literal `pose` | yes | Selects the Pose Motion body. |
| `arm` | local ID | yes | Robot arm and EE context. |
| `solver` | solver ID | no | Created solver object used for planning. |
| `pose` | Pose object | yes | Candidate source and frame. |
| `attachment` | Attachment object | recipe-dependent | Tail operation. |

### 8.2 Single-joint Motion

```yaml
kind: joint
arm: left_arm
joint: gripper_l
target:
  named_state: closed
```

`arm` identifies the owning kinematic chain and attachment endpoint context.
`joint` must reference a single-joint binding. `target` is either a finite
number or exactly `{named_state: <id>}`. Preparation expands the latter to one
absolute target. `solver` is optional; omitting it submits the absolute joint
target directly.

| Field | Type | Required | Meaning |
| --- | --- | --- | --- |
| `kind` | literal `joint` | yes | Selects the single-joint body. |
| `arm` | local ID | yes | Owning kinematic chain. |
| `joint` | single binding ID | yes | Binding whose ID directly represents one joint. |
| `target` | number or named-state reference | yes | Absolute target after preparation. |
| `solver` | solver ID | no | Created solver object used for planning. |
| `attachment` | Attachment object | recipe-dependent | Tail operation. |

### 8.3 Multi-joint Motion

```yaml
kind: joints
arm: left_arm
joints: arm_pose_joints
target:
  shoulder: 0.2
  elbow: 0.8
```

`arm` identifies the owning kinematic chain. `joints` must reference a regular
multi-joint binding. `target` is either
exactly `{named_state: <id>}` or a non-empty mapping from binding member IDs to
finite absolute targets. Explicit maps may be partial unless the fixed Action
recipe requires a complete group state. `solver` and `attachment` follow the
same rules as the single-joint form.

| Field | Type | Required | Meaning |
| --- | --- | --- | --- |
| `kind` | literal `joints` | yes | Selects the multi-joint body. |
| `arm` | local ID | yes | Owning kinematic chain. |
| `joints` | multi-joint binding ID | yes | Binding containing named members. |
| `target` | member map or named-state reference | yes | Absolute targets after preparation. |
| `solver` | solver ID | no | Created solver object used for planning. |
| `attachment` | Attachment object | recipe-dependent | Tail operation. |

### 8.4 Navigation Motion

```yaml
kind: navigation
solver: navigation
nav_joints: nav_joints
target:
  x: 1.0
  y: 2.0
  yaw: 3.14
```

`nav_joints` must reference a navigation-joint binding. `x` and `y` are metres;
`yaw` is radians. All three are required finite numbers. The target is absolute
in the navigation planning frame defined by the navigation solver object. A
future relative-navigation Motion requires a different `kind`; it must not
overload this target.

| Field | Type | Required | Meaning |
| --- | --- | --- | --- |
| `kind` | literal `navigation` | yes | Selects the planar navigation body. |
| `solver` | navigation solver ID | yes | Created navigation solver object. |
| `nav_joints` | navigation binding ID | yes | Fixed forward/side/yaw joint binding. |
| `target` | `{x, y, yaw}` | yes | Absolute target in the solver planning frame. |

## 8. Motion 类型

Motion 的 `kind` 是封闭判别字段，一个 Motion 必须且只能匹配一种 body 结构。

### 8.1 Pose Motion

必填字段是 `kind: pose`、`arm` 和 `pose`。`solver` 可选；存在时必须引用已配置的
solver 对象。`attachment` 只在 Action 配方允许时可选。省略 solver 时，解析后的
目标直接提交给明确支持直接 pose 执行的模拟器适配器。

### 8.2 单关节 Motion

`arm` 标识所属运动链及 attachment 端点上下文。`joint` 必须引用单关节 binding。
`target` 可以是有限数值，也可以严格写成 `{named_state: <id>}`。准备阶段把后者
展开为一个绝对目标值。`solver` 可选；省略时直接提交绝对 joint 目标。

### 8.3 多关节 Motion

`arm` 标识所属运动链。`joints` 必须引用普通多关节 binding。`target` 可以严格写成
`{named_state: <id>}`，也可以是从 binding 成员 ID 到有限绝对目标值的非空
mapping。除非固定 Action 配方要求完整 group state，显式 mapping 可以只包含部分
成员。`solver` 和 `attachment` 与单关节形式采用相同规则。

### 8.4 Navigation Motion

`nav_joints` 必须引用导航 joint binding。`x`、`y` 的单位为米，`yaw` 的单位为
弧度，三个字段都必填且必须为有限数值。目标是 navigation solver 对象所定义规划
frame 中的绝对位姿。未来如需相对导航，应增加新的 `kind`，不能复用并重载该目标。

## 9. Poses and dynamic frames

An inline Pose source is a non-empty candidate array:

```yaml
pose:
  source: inline
  frame: cup_a
  data:
    - id: primary
      position: [0.0, 0.0, 0.02]
      quaternion: [1.0, 0.0, 0.0, 0.0]
```

`position` is `[x, y, z]` in metres. `quaternion` is unit WXYZ. Candidate IDs
are unique within the source. `local` and `remote` sources use a path or URL in
`data` and are loaded exactly once during preparation.

Reserved frames are `world`, `robot`, and `ee`. Every other non-empty frame ID,
including `cup_a`, is a dynamic simulator frame. Static candidate data is
frozen before execution, but the dynamic frame transform is resolved from live
simulator state on every attempt. A control-flow loop therefore re-resolves
`cup_a` rather than reusing the prior transform.

`pose_bindings` requires named Motions to select a common candidate ID. It is
used when, for example, `pre_grasp` and `grasp` must both use `primary`. Each
binding contains at least two unique Pose Motion IDs. A Motion occurs in at
most one binding. Preparation rejects a binding whose Pose sources have no
common candidate ID.

## 9. Pose 与动态 frame

inline Pose source 是非空 candidate 数组。`position` 是以米为单位的
`[x, y, z]`，`quaternion` 是单位 WXYZ 四元数；同一 source 内 candidate ID
唯一。`local` 和 `remote` source 在 `data` 中填写路径或 URL，并在准备阶段只加载
一次。

保留 frame 为 `world`、`robot`、`ee`。其他所有非空 frame ID，包括 `cup_a`，都
是模拟器动态 frame。静态 candidate 数据在执行前冻结，但动态 frame transform
在每个 attempt 中根据模拟器实时状态重新解析。因此控制流循环会重新解析
`cup_a`，而不会复用上一次 transform。

`pose_bindings` 要求列出的 Motion 选择共同的 candidate ID。例如它可保证
`pre_grasp` 和 `grasp` 都选择 `primary`。每个 binding 至少包含两个唯一的 Pose
Motion ID；同一 Motion 最多属于一个 binding。如果各 Pose source 没有共同
candidate ID，准备阶段拒绝该配置。

## 10. Attachments

An attachment is a tail operation on its owning Motion:

```yaml
attachment:
  operation: attach
  object: cup_a
  link: body
```

`operation` is `attach` or `detach`. The Motion succeeds only when both its
primary command and attachment operation succeed. Fixed Action recipes require
or forbid attachments by slot. Custom Actions may attach or detach explicitly,
but they must not rely on an Action type to infer an unstated operation.

Attachment state remains in the simulator and planning snapshots across later
Actions, including navigation, until an explicit detach or snapshot restore
changes it.

## 10. Attachment

attachment 是所属 Motion 的尾部操作，`operation` 只能是 `attach` 或 `detach`。
Motion 本体和 attachment 操作都成功后，该 Motion 才成功。固定 Action 配方按槽位
要求或禁止 attachment。custom Action 可以显式 attach 或 detach，但不能依赖
Action type 推断未写出的操作。

attachment 状态会保留在模拟器及后续规划 snapshot 中，包括后续 navigation，直到
显式 detach 或 snapshot restore 改变该状态。

## 11. Control flow

Without `control_flow`, Actions execute once in array order and the first
failure terminates the Task. With `control_flow`, Actions are nodes in a
deterministic directed graph.

`control_flow.entry` references one Action. `transitions` is an ordered array;
after an Action terminates, the first matching transition whose `from` equals
that Action is selected. A condition contains `status: succeeded` or
`status: failed`. Failed conditions may additionally match typed `error.origin`,
`error.code`, and `error.retry_hint`; all supplied fields must match.

`goto` references any Action, including the source Action. If no transition
matches, a succeeded Action ends the Task successfully and a failed Action ends
the Task unsuccessfully. Cancellation is always terminal and cannot be caught
by control flow.

Every transition participating in a directed cycle must declare
`max_uses >= 1`. Its counter is Task-local and counts successful selections of
that edge. Exhausting the counter makes that transition ineligible; matching
continues with later transitions. Static validation rejects a cycle containing
an unbounded edge.

An optional restore operation has this form:

```yaml
restore:
  action_entry: pick_cup
```

The runtime captures an immutable snapshot before entry only for Actions named
by at least one `restore.action_entry`, and keeps the latest snapshot for each
such entered Action ID. `restore.action_entry` must refer to an Action already
entered on the current execution path. Restoration completes before the target
Action begins. A transition without `restore` preserves the current simulator
state.

Transition matching is intentionally closed. V2 has no arbitrary expressions,
scripts, callbacks, wall-clock conditions, or mutation inside `when`.

## 11. 控制流

没有 `control_flow` 时，Action 按数组顺序各执行一次，第一个失败终止 Task。存在
`control_flow` 时，Action 构成一张确定性的有向图。

`control_flow.entry` 引用一个 Action。`transitions` 是有序数组；Action 结束后，
选择 `from` 等于该 Action 的第一个匹配 transition。条件包含
`status: succeeded` 或 `status: failed`。失败条件还可以匹配强类型的
`error.origin`、`error.code` 和 `error.retry_hint`，所有已填写字段必须同时匹配。

`goto` 可以引用任意 Action，也可以引用来源 Action 自身。没有 transition 匹配
时，成功 Action 使 Task 成功结束，失败 Action 使 Task 失败结束。取消始终是终态，
不能被控制流捕获。

所有属于有向环的 transition 都必须声明 `max_uses >= 1`。计数器属于当前 Task，
每当该边被成功选择时加一。次数耗尽后，该 transition 不再可选，匹配继续检查后续
transition。静态校验拒绝包含无界边的环。

运行时只为至少被一个 `restore.action_entry` 引用的 Action 在进入前捕获不可变
snapshot，并为每个此类已进入 Action ID 保留最新 snapshot。
`restore.action_entry` 必须引用当前执行路径中已经进入过的 Action；恢复完成后才
开始目标 Action。未填写 `restore` 的 transition 保留当前模拟器状态。

transition 条件刻意保持封闭。V2 不允许在 `when` 中放任意表达式、脚本、callback、
墙钟条件或状态修改。

## 12. Preparation and execution lifecycle

The required lifecycle is:

1. Parse YAML or JSON safely.
2. Strictly decode the V2 structural unions and reject unknown fields.
3. Validate IDs, fixed recipes, custom Motion order, references, graph bounds,
   and solver configuration shapes.
4. Load local or remote pose candidate data once.
5. Ask the simulator adapter to resolve every joint binding once.
6. Expand named states into absolute targets and freeze the admitted Task.
7. Create configured solver objects in order and let the Task own them.
8. Execute the control-flow graph. Resolve dynamic frames from live simulator
   state on every Motion attempt.
9. Close all solver objects in reverse creation order on success, failure,
   cancellation, or cleanup after partial creation.

Every fallible boundary returns `Result[T, E]`. Expected failures never depend
on exceptions, `unwrap`, or implicit defaulting. Attempt-local trajectories,
resolved dynamic transforms, transition counters, and snapshots never mutate
the admitted Task.

## 12. 准备与执行生命周期

规定生命周期如下：

1. 安全解析 YAML 或 JSON。
2. 严格解码 V2 结构联合类型并拒绝未知字段。
3. 校验 ID、固定配方、custom Motion 顺序、引用、控制图边界和 solver 配置结构。
4. 只加载一次本地或远程 pose candidate 数据。
5. 请求模拟器适配器只解析一次全部 joint binding。
6. 将 named state 展开成绝对目标并冻结 admitted Task。
7. 按顺序创建配置的 solver 对象并交由 Task 持有。
8. 执行控制流图；每次 Motion attempt 都从模拟器实时状态解析动态 frame。
9. 无论成功、失败、取消还是部分创建后的清理，都按创建逆序关闭 solver 对象。

每个可失败边界都返回 `Result[T, E]`。预期失败不依赖异常、`unwrap` 或隐式默认值。
attempt 局部轨迹、解析后的动态 transform、transition 计数器和 snapshot 都不会修改
admitted Task。

## 13. Validation rules

- All mappings reject unknown fields; all required fields are explicit.
- Boolean values are not numbers. Numeric values must be finite.
- Local IDs are unique within their namespace and contain no dots.
- External joint paths and dynamic frame IDs are non-empty opaque strings.
- A single-joint Motion cannot reference a multi-joint or navigation binding;
  the corresponding rules apply to the other Motion kinds.
- Every named state reference, solver reference, Action reference, and pose
  binding reference must resolve before execution.
- A fixed Action exactly matches its recipe. A custom Action contains at least
  one Motion and uses array order.
- Motion IDs are unique within an Action.
- Every graph cycle is bounded, and every restore source is available before
  it can be selected.
- Errors retain a document path, origin, stable code, message, retry hint when
  applicable, state revision when applicable, and control-flow context.

## 13. 校验规则

- 所有 mapping 拒绝未知字段，所有必填字段必须显式出现。
- 布尔值不作为数值接受，所有数值必须有限。
- local ID 在各自命名空间内唯一且不包含点号。
- 外部 joint 路径和动态 frame ID 是非空不透明字符串。
- 单关节 Motion 不能引用多关节或导航 binding，其他 Motion kind 同理。
- 执行前必须解析全部 named state、solver、Action 和 pose binding 引用。
- 固定 Action 必须精确匹配配方；custom Action 至少包含一个 Motion并使用数组顺序。
- 同一 Action 内 Motion ID 唯一。
- 每个控制图环都有界，每个 restore source 在可能被选择前都必须可用。
- 错误保留文档路径、来源、稳定错误码、消息，以及适用时的 retry hint、state
  revision 和控制流上下文。

## 14. Task, model, and teleoperation inputs

This format describes executable Tasks. A model may produce the same V2
document, but its output receives exactly the same strict decoding, admission,
and capability validation as a human-authored document.

Teleoperation is a live command stream with a different lifecycle. It is not a
branch inside this Task document. A product may record teleoperation commands
and materialize them offline as a `custom` Action, but the live controller does
not bypass Task validation by pretending to be a fixed Action.

## 14. Task、模型与遥操输入

本格式描述可执行 Task。模型可以生成相同的 V2 文档，但模型输出与人工编写文档
必须经过完全相同的严格解码、admission 和 capability 校验。

遥操是生命周期不同的实时命令流，不是该 Task 文档内部的一个分支。产品可以记录
遥操命令，并离线物化成 `custom` Action；实时控制器不能通过伪装成固定 Action 来
绕过 Task 校验。

## 15. Relationship to current V1

This proposal is intentionally not backward-compatible with the current V1
decoder. In particular, V1 does not support joint-binding declarations,
Task-embedded solver construction, `custom` Actions, or graph control flow.
V1 also uses Task-scoped retry of the current Action rather than arbitrary
bounded transitions.

Implementing V2 requires a new accepted ADR that explicitly supersedes the V1
closed-recipe-only and linear retry decisions where they conflict. The safest
migration is a separate V2 decoder and immutable V2 DTOs, followed by an
explicit materialization step into executable fixed/custom Motion sequences.
The V1 decoder must remain unchanged for existing documents.

## 15. 与当前 V1 的关系

本提案有意不与当前 V1 解码器向后兼容。V1 不支持 joint-binding 声明、Task 内
solver 构造、`custom` Action 或图控制流；V1 的 retry 也只重启当前 Action，而不是
任意有界 transition。

实现 V2 前必须新增一份已接受 ADR，在发生冲突的地方明确取代 V1 的“仅封闭配方”
和线性 retry 决策。最安全的迁移方式是增加独立 V2 解码器和不可变 V2 DTO，再通过
显式物化步骤生成可执行的固定或 custom Motion 序列。现有文档使用的 V1 解码器必须
保持不变。
