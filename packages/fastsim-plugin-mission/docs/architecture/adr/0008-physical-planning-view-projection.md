# ADR 0008 — Physical facts and request-local planning-view projection

- Status: Accepted
- Date: 2026-08-23
- Extends: ADR 0005 and ADR 0007
- Supersedes: the D033 requirement that the Simulator adapter construct a
  solver-ready `ArmPlanningContext`; D033's Task ownership and no-pull boundary
  remain in force

## Context

Some simulated robots encode planar base displacement in three physical joints
while their native kinematic root remains at its spawn pose. A solver model may
instead need those carrier joints at their neutral values and a root pose at a
stable downstream link. If this convention is implemented in cuRobo, Lula, or
another backend, every solver must understand simulator-specific articulation
details and each backend can produce a different physical trajectory.

The simulator can authoritatively publish only physical facts: model topology,
joint semantics, native-root and link poses, joint observations, revisions,
epochs, collision geometry, and attachment state. It cannot authoritatively
publish a "virtual root" or a normalized solver state. Conversely, a solver
must receive an ordinary root, joint state, world, goal, and constraints; it
must not read the simulator or understand how a physical robot encodes motion.

Yaw is periodic. Independently wrapping every returned waypoint near `-pi` and
`+pi` can turn a short motion into an unintended full revolution. Concurrent
requests, resets, model reloads, and multiple robot instances also make a
shared mutable "last base pose" unsafe.

## Decision

### 1. The simulator boundary publishes physical facts only

A simulator adapter publishes an immutable physical model and an atomic
physical snapshot. The model contains stable model identity and digest, the
native root link, the link tree, scalar joint identity and topology, origin,
axis, kind, limits, neutral value, and periodic reporting semantics. The
snapshot contains the observation and generation basis, world and simulation
revisions, timestamp, robot instance and model identity, controller epoch,
native-root world pose, complete movable-joint state, and requested physical
link poses.

The simulator does not choose a planning reference link, infer a virtual root,
normalize joints, choose a yaw branch, or emit a solver-specific value.

### 2. The authored planning definition names a reference link

Each robot/solver binding may select one stable `reference_link` and one
carrier mode. `frozen` means the carrier remains fixed during arm planning;
`planned` means it may be part of a coordinated whole-body trajectory. A fixed
robot normally selects its native root and compiles to the identity projection.

Joint names, joint indices, coordinate order, axes, units, current values, and
solver tensor layouts are not authored in this definition. The middle layer
derives the unique native-root-to-reference-link path from the physical model
and validates it against the solver-model binding. Unknown or ambiguous links,
unsupported topology, non-planar or non-invertible carrier chains, model-digest
mismatches, and carrier-prefix or collision geometry that is not attested as
preserved are rejected. Attachment state is authenticated separately in the
request and execution environment digest. There is no identity fallback.

The first binding implementation treats the loaded backend's model descriptor
as authoritative and requires the configured expected lock to match its model
identity, solver root, stable joint layout, reference links, and neutral
transforms. The solver root may differ from the physical native root because
the selected neutral reference transform supplies that relationship. Every
solver joint-layout name must nevertheless be the same stable physical joint
ID; joint-name remapping is deferred. Planned-carrier bindings remain rejected
by the Task integration until coordinated control is installed.

For non-identity projection, a separate middle-owned safety-evidence provider
must attest carrier-prefix and collision-geometry preservation. The request and
attestation are bound to the profile, robot/arm, physical and solver model
digests, reference link, carrier-joint IDs, and compiled projection digest.
Solver descriptors publish kinematic model facts only; neither authors nor
solver backends assert this composition proof.

### 3. Projection is a Task-owned middle-layer operation

For each request, the Task-owned solver bridge compiles or selects an immutable
projection specification and projects one exact physical snapshot. Let `L` be
the selected reference link, `S` the solver root, `T_WL` the observed world pose
of `L`, and `T_SL(qn)` the solver-model root-to-`L` transform at the carrier's
neutral coordinates `qn`. The ordinary root supplied to the solver is:

```text
T_WS* = T_WL * inverse(T_SL(qn))
```

Carrier coordinates in the solver start state are set to `qn`; all other
coordinates keep their physical values. Goals and collision objects remain in
their existing world frame. Existing solver adapters continue to transform
that ordinary world data relative to `T_WS*`; they receive no projection kind,
reference link, SE(2) encoding, or restoration token.

The legacy provider that already publishes a solver-ready planning context may
remain during migration. A binding that opts into projection must use the new
physical snapshot path and must never fall back to the legacy context.

### 4. Every request owns an immutable restoration context

Projection returns the solver request together with a request-local immutable
context. The context records the request and robot instance, model and
projection digests, exact observation/generation/world/controller basis,
physical and solver joint layouts, original and neutral carrier coordinates,
the root transform, yaw branch information, and a digest of the projected
input. It is paired with the corresponding solver result and is never stored
as shared "current anchor" state.

Restoration validates this identity and layout before producing a physical
trajectory. For a planar carrier transform `B(q)`, every restored point
satisfies:

```text
B(q_physical(t)) = B(q0) * inverse(B(qn)) * B(q_solver(t))
```

For the canonical zero-neutral `(x, y, yaw)` representation this is group
composition, not element-wise addition:

```text
x = x0 + cos(yaw0) * x' - sin(yaw0) * y'
y = y0 + sin(yaw0) * x' + cos(yaw0) * y'
yaw_lift = yaw0_lift + yaw'_lift
```

Velocities, accelerations, and jerk are transformed consistently when present.
Every non-carrier joint, waypoint time, and semantic joint identity is
preserved. A partial carrier layout, stale context, changed model, malformed
trajectory, or failed forward-kinematic equivalence check is a typed error.

### 5. Yaw uses a continuous lift through planning and execution

A continuous yaw observation may be reported wrapped by the simulator, but the
middle layer represents the selected request branch on the real line. Ordinary
pose targets use the shortest signed angular difference. An exact half-turn
uses a deterministic tie-break. Explicit full revolutions require an explicit
winding intent.

Solver waypoints are unwrapped in sequence by selecting the equivalent angle
nearest the preceding lifted point, then composed with the captured anchor.
Restored waypoints are not independently wrapped to `[-pi, pi)`. If wrapped
samples and their timing/velocity bound cannot determine the winding, the
planned-carrier path fails closed. Bounded revolute joints select only branches
inside their physical limits. The execution boundary rejects non-finite
values, unexpected near-`2*pi` jumps, and position or derivative limit
violations instead of clamping them.

### 6. Frozen carrier is the first executable capability

In `frozen` mode the carrier coordinates are neutral and locked or excluded in
the solver. Restoration keeps the captured physical carrier position constant
for the entire trajectory and requires its derivatives to be zero. A solver
result may omit the complete carrier group or include the complete group at
neutral; a partial group or relative carrier motion is invalid. The execution
layer requires explicit zero carrier velocity and acceleration before solving.
Every projected binding, including identity, requires an atomic
projected-motion admission port. At submission it must revalidate the captured
observation/generation/world/simulation/model/controller and
planning-environment basis, acquire and retain any frozen carrier hold through terminal
result or cancellation, and submit the trajectory. An author-provided
capability boolean is not evidence.

`planned` mode requires one coordinated physical trajectory, common timestamps
and clock epoch, atomic acquisition and submission of every base and arm
resource, and all-or-nothing cancellation. The current single-arm command
surface does not provide that authority. Therefore a planned-carrier binding is
capability-gated and rejected before solving until the coordinated control
contract is installed. The projection and restoration math may be implemented
and tested before that gate is opened.

cuRobo can publish a verified descriptor when
`CuroboConfig.publish_model_descriptor=True`. This opt-in freezes the actual
base root and active-joint layout and publishes only that root as an identity
reference; the default remains lazy and publishes no descriptor. Lula has no
descriptor provider. No product safety-evidence or projected-admission
implementation is wired, so the projected product path still fails closed.

### 7. Multiple robots use explicit bindings and isolated contexts

A compiled specification is selected by robot instance, physical-model digest,
solver-model digest, and solver binding. Model-level specifications may be
cached by immutable digest. Dynamic restoration contexts are never shared
between requests or instances. A stateful solver session remains bound to one
robot instance/model combination unless the backend explicitly supports a
stronger isolation contract.

The atomic admission operation checks that the model, simulation/controller
epoch, world and attachment dependencies, and control authority still match
the captured context. Reset, respawn, relocalization, or model reload invalidates old
contexts. The middle layer never repairs a stale result with the newest base
observation.

## Consequences

cuRobo, Lula, and future solvers remain unaware of simulator articulation
encoding. Fixed-root and joint-encoded planar robots share one solver request
surface, while the physical trajectory remains reconstructable and auditable.
The reference-link definition is small, but model validation and restoration
are strict. Frozen-base arm planning can be delivered safely before coordinated
whole-body control, while unsupported planned-base execution is explicit
instead of silently emitted as an arm command.

# ADR 0008 — 物理事实与请求级规划视图投影

- 状态：已接受
- 日期：2026-08-23
- 扩展：ADR 0005 与 ADR 0007
- 取代：D033 中由 Simulator adapter 构造 solver-ready
  `ArmPlanningContext` 的要求；D033 的 Task ownership 与 no-pull boundary
  继续有效

## 背景

有些仿真机器人使用三个物理关节编码平面底盘位移，而原生运动学根仍停留在出生
位置。求解器模型可能要求这些承载关节处于中性值，并把一个稳定的下游 link 当作
根。若在 cuRobo、Lula 或其他 backend 内实现这一约定，每个求解器都必须理解仿真
专有的 articulation 细节，而且不同 backend 可能生成不同的物理轨迹。

仿真器能够权威发布的只有物理事实：模型拓扑、关节语义、原生根和 link pose、
关节观测、revision、epoch、碰撞 geometry 与 attachment 状态。它不能权威发布
“虚拟根”或归一化后的求解器状态。反过来，求解器只应接收普通 root、joint state、
world、goal 与 constraint；它不能读取仿真器，也不应理解物理机器人如何编码运动。

Yaw 是周期量。在 `-pi` 与 `+pi` 附近逐点独立 wrap 返回轨迹，可能把一个短运动
变成意外的整圈旋转。并发请求、Reset、模型重载和多机器人实例也使共享可变的
“上一次底盘 pose”变得不安全。

## 决策

### 1. 仿真边界只发布物理事实

仿真 adapter 发布不可变的物理模型与原子物理 snapshot。模型包含稳定的模型身份
与 digest、原生根 link、link tree，以及标量关节的身份、拓扑、origin、axis、
kind、limit、neutral value 和周期发布语义。snapshot 包含 observation/generation
basis、world/simulation revision、timestamp、robot instance 与 model identity、
controller epoch、原生根 world pose、完整可动关节状态和按需提供的物理 link pose。

仿真器不选择规划参考 link，不推导虚拟根，不归一化关节，不选择 yaw 分支，也不
产生 solver-specific value。

### 2. 编写侧的规划定义只指定参考 link

每个 robot/solver binding 可以选择一个稳定的 `reference_link` 与一个 carrier
mode。`frozen` 表示承载链在 arm planning 期间保持固定；`planned` 表示它可以参与
协调的 whole-body trajectory。固定机器人通常选择原生根，并编译为 identity
projection。

定义中不填写关节名、joint index、坐标顺序、axis、unit、当前值或 solver tensor
layout。中间层从物理模型推导唯一的 native-root-to-reference-link path，并与
solver-model binding 校验。未知或歧义 link、不支持的 topology、非平面或不可逆的
carrier chain、model digest 不一致，以及无法保持等价的 carrier-prefix collision
geometry 都会被拒绝。attachment state 另由 request/execution environment digest
认证；不得回退为 identity。

第一版 binding 实现以已加载 backend 发布的 model descriptor 为权威，并要求配置的
预期锁与其 model identity、solver root、稳定 joint layout、reference link 及 neutral
transform 匹配。solver root 可以不同于物理 native root，因为所选 neutral reference
transform 定义了二者关系；但 solver joint layout 的每个名称仍必须是相同的稳定物理
joint ID，joint-name remapping 暂缓。在协调控制安装前，Task 集成仍会拒绝
planned-carrier binding。

对于非 identity projection，单独由中间层持有的 safety-evidence provider 必须证明
carrier-prefix 与 collision-geometry preservation。request 与 attestation 同时绑定
profile、robot/arm、物理与 solver model digest、reference link、carrier-joint ID 和
compiled projection digest。solver descriptor 只发布运动学模型事实；author 和
solver backend 都不能声明这项 composition proof。

### 3. 投影属于 Task 持有的中间层

每次请求由 Task 持有的 solver bridge 编译或选择不可变 projection spec，并投影
一个 exact physical snapshot。设 `L` 是参考 link、`S` 是 solver root、`T_WL` 是
观测到的 `L` 的 world pose，`T_SL(qn)` 是承载坐标位于 neutral `qn` 时 solver
model 中 root 到 `L` 的 transform。送给求解器的普通 root 为：

```text
T_WS* = T_WL * inverse(T_SL(qn))
```

solver start state 中的 carrier coordinate 被设为 `qn`，其余坐标保留物理值。
goal 和 collision object 保持原 world frame。现有 solver adapter 继续相对
`T_WS*` 转换这些普通 world data；它们不会收到 projection kind、reference link、
SE(2) encoding 或 restoration token。

迁移期间可以保留已经发布 solver-ready planning context 的旧 provider。选择新
projection 的 binding 必须使用 physical snapshot path，绝不能回退旧 context。

### 4. 每个请求持有不可变的恢复 context

投影同时返回 solver request 与请求级不可变 context。context 记录 request 与 robot
instance、model/projection digest、精确的 observation/generation/world/controller
basis、physical/solver joint layout、原始与 neutral carrier coordinate、root
transform、yaw branch 信息和 projected input digest。它与对应 solver result 一一
配对，绝不能存成共享的“当前 anchor”状态。

恢复过程先校验身份与 layout，再生成 physical trajectory。对于平面 carrier
transform `B(q)`，每个恢复点满足：

```text
B(q_physical(t)) = B(q0) * inverse(B(qn)) * B(q_solver(t))
```

对于标准零中性的 `(x, y, yaw)` 表达，这是群复合，而不是逐元素相加：

```text
x = x0 + cos(yaw0) * x' - sin(yaw0) * y'
y = y0 + sin(yaw0) * x' + cos(yaw0) * y'
yaw_lift = yaw0_lift + yaw'_lift
```

若存在 velocity、acceleration 与 jerk，也要一致地转换。每个非 carrier joint、
waypoint time 和语义 joint identity 都保持不变。carrier layout 不完整、context
过期、模型改变、轨迹格式错误或 FK 等价检查失败，都返回 typed error。

### 5. Yaw 从规划到执行使用连续 lift

continuous yaw observation 可以由仿真器以 wrapped 形式发布，但中间层把本次请求
选择的分支表示在实数线上。普通 pose target 使用最短有符号角差；恰好半圈时使用
确定的 tie-break。显式整圈旋转必须有明确 winding intent。

solver waypoint 按顺序 unwrap：选择与前一个 lifted point 最近的等价角，再与捕获
的 anchor 复合。恢复后的 waypoint 不会逐点重新 wrap 到 `[-pi, pi)`。若 wrapped
sample 及其 timing/velocity bound 无法判定 winding，planned-carrier path 会 fail
closed。bounded revolute joint 只能选择位于物理 limit 内的分支。执行边界会拒绝
非有限值、意外的接近 `2*pi` 跳变以及 position/derivative limit violation，而不是
进行 clamp。

### 6. 首个可执行能力是冻结 carrier

在 `frozen` mode 中，carrier coordinate 在 solver 内处于 neutral，并被 locked 或
排除。恢复后整条轨迹保持捕获的物理 carrier position，且 derivative 必须为零。
solver result 可以完全不包含 carrier group，也可以包含完整且处于 neutral 的
carrier group；只包含部分 carrier 或出现相对 carrier motion 都是非法。求解前必须
显式观测到 carrier velocity 与 acceleration 均为零。包括 identity 在内的每个
projected binding 都要求原子的 projected-motion admission port。提交时它必须重验
捕获的 observation/generation/world/simulation/model/controller 与
planning-environment basis，获取并持有 frozen carrier hold 直至 terminal result 或 cancel，
并提交 trajectory；author 提供的 capability boolean 不能作为证据。

`planned` mode 要求一个协调的物理 trajectory、统一 timestamp 与 clock epoch、
原子获取并提交全部 base/arm resource，以及全有或全无的取消。当前 single-arm
command surface 不具备该 authority。因此 planned-carrier binding 在协调控制合同
安装前会被 capability gate 在求解前拒绝。projection/restore 数学可以先实现并
测试，但不能提前打开执行门。

cuRobo 可在 `CuroboConfig.publish_model_descriptor=True` 时发布经过校验的
descriptor。该 opt-in 冻结实际 base root 与 active-joint layout，并只把该 root 作为
identity reference 发布；默认配置保持 lazy 且不发布 descriptor。Lula 没有
descriptor provider。产品尚未接入 safety-evidence 或 projected-admission 实现，
因此 projected 产品路径仍会默认拒绝。

### 7. 多机器人使用显式 binding 与隔离 context

compiled spec 按 robot instance、physical-model digest、solver-model digest 和 solver
binding 选择。model-level spec 可以按不可变 digest 缓存；动态 restoration context
绝不能在请求或实例之间共享。除非 backend 明确提供更强的隔离合同，一个有状态
solver session 始终绑定一个 robot instance/model combination。

原子 admission operation 检查 model、simulation/controller epoch、
world/attachment dependency 和 control authority 是否仍与捕获 context 一致。
Reset、respawn、relocalization 或
模型重载都会使旧 context 失效。中间层绝不会用最新的底盘观测修补 stale result。

## 结果

cuRobo、Lula 和未来 solver 都不需要感知仿真 articulation encoding。fixed-root 与
joint-encoded planar robot 共用同一 solver request surface，同时物理轨迹仍可恢复
和审计。reference-link 定义很小，但模型校验与恢复保持严格。系统可以先安全交付
frozen-base arm planning，再接入协调 whole-body control；不支持的 planned-base
execution 会被明确拒绝，而不会悄悄作为 arm command 下发。
