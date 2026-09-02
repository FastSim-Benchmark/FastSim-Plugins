# ADR 0001: task-execution-core implementation decisions

- Status: Accepted and incrementally maintained
- Date: 2026-08-18
- Original scope: the former `task-execution-core/` project, now consolidated at the repository root

This log records every non-destructive implementation choice made where the
frozen design did not prescribe an exact representation. Entries are append-only
during the implementation.

## D001 — Use a `src/` package layout

Superseded by D029.

- Decision: Package the public `task_execution` namespace under
  `src/task_execution` and keep tests outside the production package.
- Basis: This prevents accidental imports from the checkout root and validates
  that packaging metadata is complete.
- Impact: Editable installs and wheels expose the same import paths. The public
  namespace remains exactly `task_execution` as required.

## D002 — Keep the core independent from FastSim

- Decision: Treat the former standalone FastSim checkout only as a read-only
  compatibility reference. Do not import FastSim from the new package.
- Basis: The frozen architecture places simulator and solver integration behind
  ports and explicitly makes the simulator an independent process.
- Impact: The package can be imported and tested without a simulator backend;
  deployment adapters live outside Action configuration.

## D003 — Use standard dataclasses and explicit codecs

- Decision: Use frozen standard-library dataclasses for canonical DTOs and an
  explicit strict decoder rather than a reflection-heavy validation framework.
- Basis: The schema is closed and relatively small, and explicit decoding makes
  unknown/removed field rejection and error paths deterministic.
- Impact: PyYAML is the only runtime dependency. DTO instances are immutable;
  runtime attempt state is kept separately.

## D004 — Use PyYAML only for YAML syntax

- Decision: Decode YAML with `yaml.safe_load`, then send both YAML and JSON
  through the same typed decoder and validator.
- Basis: One admission path avoids format-specific semantics while supporting
  both required serializations.
- Impact: YAML cannot construct arbitrary Python objects, and JSON/YAML have
  identical strict validation behavior.

## D006 — Isolate tests from unrelated globally installed pytest plugins

- Decision: Run repository test commands with
  `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1`.
- Basis: The host Python 3.11 environment auto-discovers a ROS Humble pytest
  plugin installed for Python 3.10; that plugin fails during pytest startup
  because its unrelated `lark` dependency is absent. The failure occurs before
  this repository is collected.
- Impact: Tests use pytest's built-in plugins plus any explicitly requested
  plugin only. Production code and package dependencies are unaffected.

## D007 — Preserve authored quaternions and validate unit length

- Decision: Accept only finite, non-zero WXYZ quaternions whose norm is within
  `1e-3` of one; do not normalize them silently.
- Basis: Pose authorship errors should fail admission rather than changing a
  commanded pose, while the tolerance permits ordinary serialized rounding.
- Impact: Producers must normalize materially non-unit quaternions before
  serialization. Runtime planning receives the exact admitted values.

## D008 — Make canonical DTOs deeply immutable where practical

- Decision: Use tuples for ordered collections and read-only mapping proxies for
  absolute joint maps.
- Basis: Retry requires clearing attempt-local resolution and trajectory data
  without mutating the admitted Task.
- Impact: Callers create replacements instead of changing DTOs in place; every
  retry starts from identical canonical input.

## D009 — Represent V1 pose bindings as typed groups

- Decision: Serialize `special.pose_bindings` as a list of objects, each with
  exactly one `motions` list containing at least two unique Motion names. A
  Motion may occur in at most one group.
- Basis: The frozen design requires multiple Motion names to share a candidate
  name and forbids an untyped `dict[str, Any]` special payload.
- Impact: Binding groups are explicit and extensible through future format
  versions without making V1 open-ended.

## D010 — Keep retry budget minimal and unambiguous

- Decision: V1 Task policy uses `retry.max_attempts`, counting the initial
  attempt, plus `snapshot.enabled` (default true). More than one attempt is
  invalid when snapshots are disabled.
- Basis: Simulator-mutating retries must restore the pre-Action snapshot; no
  additional retry selector is required because the Simulator result supplies
  a typed retry hint.
- Impact: `max_attempts: 1` disables Action restart while still allowing
  no-mutation solver candidate fallback. Retry policy cannot appear on Actions.

## D011 — Require one arm within a V1 Action

- Decision: All arm-bearing Motions in one Action must name the same arm.
- Basis: Every frozen recipe describes one manipulation chain, attachment state
  is scoped to that chain, and V1 defines no dual-arm synchronization semantic.
- Impact: Multi-arm work is expressed as separate Actions in a Task. This does
  not constrain multiple Actions from using different arms.

## D012 — Keep attachment transitions explicit in recipes

- Decision: A recipe step without `+attach` or `+detach` forbids an attachment
  operation; marked steps require the exact operation. All attachment operations
  in one Action must reference one object and consistent non-empty link values.
- Basis: This prevents a structurally optional Motion field from silently
  changing the semantics of a closed Action type.
- Impact: `push` and `pour` preserve existing attachment state, `pull` ends
  attached, and release-bearing recipes perform their required detach exactly
  at the named Motion tail.

## D013 — Hold the object through combined revolute pull and push

- Decision: Define `pull_and_push_revolute` as one flat acquire, contiguous pull
  arc, contiguous push arc, then safe release sequence. It does not release and
  reacquire between arcs.
- Basis: The frozen design requires all Motions to be flat and forbids child
  Action calls. One attachment cycle also avoids duplicate `open` Motion names
  and preserves continuous handle control.
- Impact: Compatibility importers must expand legacy two-subaction geometry into
  `pull_arc_001..N` followed by `push_arc_001..N` in one Action.

## D014 — Separate structural decoding from capability-aware validation

- Decision: JSON/YAML decoding creates immutable DTOs and rejects structural
  errors; `validate_task` applies Action recipes and optional robot capability
  facts. Runtime admission always calls semantic validation.
- Basis: Arm joint completeness cannot be established from canonical Action
  configuration because deployment and robot capabilities are intentionally not
  embedded there.
- Impact: `move_to_joint_state` is checked for the exact arm joint set when a
  capability context is available; `restore_joint_state` may use any non-empty
  known subset. Callers inspecting syntax alone can decode before connecting a
  simulator.

## D015 — Treat simulator state revisions as opaque integer-or-string tokens

- Decision: Ports accept a non-negative integer or non-empty string revision and
  compare it for equality; the core never performs revision arithmetic.
- Basis: In-process fakes naturally use counters, while IPC simulators may use
  UUIDs, epochs, or compound sequence identifiers.
- Impact: Adapters retain their native revision scheme. Every submitted command
  remains tied to exactly the state used for planning.

## D016 — Make simulator wait and restore blocking at the port boundary

- Decision: `wait_motion` completes one submitted handle (with optional finite
  timeout), and `restore_snapshot` returns only after the restored state can be
  read, returning that state.
- Basis: The engine is a synchronous state machine and the frozen retry sequence
  explicitly requires waiting for restoration before replanning.
- Impact: IPC adapters own polling/protocol details. The engine can use bounded
  waits for cancellation while preserving deterministic state transitions.

## D017 — Lazily export the high-level Task codec

- Decision: Keep low-level configuration modules independently importable and
  resolve the convenience Task codec exports from `task_execution.config` on
  first access.
- Basis: Motion codecs depend on strict scalar validators, while the complete
  Task codec necessarily depends back on Motion codecs. Eager package-level
  re-export created an import cycle for consumers importing Motions first.
- Impact: Public import names are unchanged; import order no longer matters and
  no runtime work is added after the first high-level codec access.

## D018 — Make Engine and Host single-use

- Decision: A `TaskExecutionEngine` performs one deterministic state-machine
  run, and a `TaskExecutionHost` owns exactly one worker thread for that run.
- Basis: Retry belongs inside the Task state machine; reusing an engine would
  make trace, cancellation, and attempt-local caches ambiguous.
- Impact: A repeated Task creates a new engine and host. Concurrent Tasks use
  separate hosts and never share an engine instance.

## D019 — Use cooperative cancellation with bounded simulator waits

- Decision: Check a thread-safe cancellation token before planning/submission
  and poll `wait_motion` with a finite timeout. Once submitted, cancellation is
  forwarded through `cancel_motion` and the engine waits for a terminal report.
- Basis: The solver port is intentionally synchronous and has only two methods,
  while the simulator owns the executing command and can acknowledge cancel.
- Impact: Cancellation cannot interrupt arbitrary solver code mid-call, but it
  is checked immediately after the call and prevents submission. A compliant
  simulator adapter must eventually report a terminal result after cancel.

## D020 — Retry only explicit Simulator retry hints

- Decision: Restart an Action only when its terminal failed Motion came from a
  Simulator report with `retry_hint: retry` and `max_attempts` is not exhausted.
  Configuration, solver, port, and cancellation failures never consume an
  Action restart automatically.
- Basis: Solver `NO_SOLUTION` has not changed simulation state and already uses
  candidate fallback; retrying arbitrary adapter/configuration errors would hide
  deterministic faults.
- Impact: Every mutating retry restores the one snapshot captured before the
  Action's first attempt. Attempt-local pose resolutions, candidate selections,
  and trajectories are lexical values and are discarded before the next run.

## D021 — Keep frozen pose data in a Task-scoped admission artifact

- Decision: Preserve the authored `PoseConfig` unchanged and store loaded
  `PoseEntry` tuples, origin, and content digest in an immutable `AdmittedTask`
  keyed by `(Action name, Motion name)`.
- Basis: Local/remote data must be loaded once, while canonical serialization
  must retain its source reference and no global pose catalog is allowed.
- Impact: Deleting or changing a source after admission cannot affect a run or
  retry. Two admitted Tasks with identical names remain isolated objects.

## D022 — Require an explicit base for relative local pose paths

- Decision: `load_and_admit_task(path)` resolves local paths relative to the
  Task file; direct `admit_task` requires `base_path` for relative references.
- Basis: Falling back to process current-directory state makes admission
  non-reproducible and can silently select the wrong file.
- Impact: Absolute paths need no base. Callers decoding from in-memory text must
  supply the intended base directory when they use relative local data.

## D023 — Bound the default remote pose loader

- Decision: The built-in loader accepts only HTTP(S), uses a ten-second request
  timeout, limits payloads to 10 MiB, decodes UTF-8, and parses with safe YAML
  (which includes JSON syntax). A typed injected loader is supported for other
  transports and deterministic tests.
- Basis: Admission must freeze remote content without making arbitrary schemes,
  object construction, or unbounded reads part of the core.
- Impact: Production-specific authentication/storage adapters can inject a
  loader; Action configuration remains deployment-independent.

## D024 — Keep compact compatibility expansion offline and explicit

- Decision: Provide pure compatibility functions for relative joint deltas,
  approach offsets, click vectors, and twist/revolute arc geometry. They return
  canonical immutable `ActionConfig`/`PoseConfig` objects before admission.
- Basis: The frozen runtime must never hide Motion creation or call one Action
  from another, while migrations still need a deterministic way to materialize
  legacy compact parameters.
- Impact: Expansion requires all missing state explicitly (for example a joint
  baseline or inline/admitted pose candidates). The Engine has no dependency on
  the compatibility package and executes only the generated canonical Motions.

## D025 — Ship and enforce strict static typing for the production package

- Decision: Add `mypy` to the test extra and check every production module with
  strict mode on Python 3.11.
- Basis: Port/request unions, fixed-size pose tuples, and immutable DTO variants
  are public contracts that benefit from a second check beyond runtime tests.
- Impact: Packaging runtime dependencies are unchanged; contributors installing
  the test extra receive the type checker and new code must remain strict-clean.

## D026 — Include verification assets in the source distribution

- Decision: Add an explicit source-distribution manifest containing the Markdown
  documentation, canonical YAML/JSON examples, and Python tests. Keep the wheel
  limited to the runtime package and its `py.typed` marker.
- Basis: The complete Pick configuration and its automated verification are
  required deliverables and should survive transfer as an sdist, while installed
  runtime environments do not need repository-only verification assets.
- Impact: The sdist is a self-contained review and test artifact. The wheel
  remains small and exposes no examples or test helpers as runtime modules.

## D027 — Author Actions as named recipe-shaped Motion mappings

- Decision: Serialize each Action with a `motions` mapping whose keys are Motion
  names and whose values omit a duplicate `name` field. Emit every unused fixed
  optional slot as `null`; require contiguous numbered series. Decode by the
  closed ActionDefinition recipe into the existing immutable ordered execution
  tuple.
- Basis: The corrected configuration intent is an Action-specific set of named
  semantic slots, not a user-authored generic Motion list. Recipe ownership also
  makes YAML mapping order irrelevant and makes optional structure visible.
- Impact: This deliberately replaces the earlier external `motion_list` form,
  which is now rejected. Runtime execution, Action success semantics, ports,
  retry/snapshot behavior, and the prohibition on child Action calls remain
  unchanged.

## D028 — Maintain one executable integration contract

- Decision: Make `docs/interfaces/integration-guide.md` the self-contained contract for
  configuration producers, Task callers, Solver adapters, and Simulator/IPC
  adapters. Automatically parse/admit its complete Task example and check its
  Action, port, enum, trace, and API inventories against the package.
- Basis: Integration consumers should not need to reconstruct behavior from
  implementation files or combine several partial documents.
- Impact: README and the compact public API index route consumers to one guide;
  contract drift becomes a test failure rather than an integration surprise.

## D029 — Flatten domain modules at the project root

- Decision: Place `actions`, `config`, `motions`, `pose`, `ports`, `recovery`,
  `runtime`, and `compat` directly at the project root. Keep `task_execution`
  only as a thin compatibility facade.
- Basis: The repository layout should expose module boundaries directly instead
  of nesting every implementation module below `src/task_execution`.
- Impact: Internal imports and implementation module identities use the
  root-level packages. Existing `task_execution` imports continue to work.

## D030 — Make fallible public operations return the project Result algebra

- Decision: Public configuration codecs, Task admission, admitted-pose lookup,
  Engine lifecycle, and Host lifecycle return `Result[T, E] = Ok[T] | Err[E]`.
  `Ok` and `Err` are frozen, slotted project dataclasses and deliberately expose
  no `unwrap`, `expect`, or defaulting helper.
- Basis: Every expected failure branch must remain visible and typed at its call
  site. Lifecycle misuse, invalid configuration, admission failure, and missing
  admitted data must not depend on exception control flow.
- Impact: This is an authorized breaking change. Callers must pattern-match or
  use explicit `isinstance` branches. English and Chinese API documents are
  maintained as separate, equivalent versions.

## D030 — 可能失败的公共操作返回项目自有 Result 代数

- 决策：公共配置 codec、Task admission、已准入 pose 查询、Engine 生命周期和
  Host 生命周期统一返回 `Result[T, E] = Ok[T] | Err[E]`。`Ok` 与 `Err` 是项目
  自有、冻结且启用 slots 的数据类，并且不提供 `unwrap`、`expect` 或默认值辅助
  接口。
- 依据：所有可预期失败分支必须在调用处保持可见且有明确类型。生命周期误用、
  非法配置、admission 失败和缺失的已准入数据不得依赖异常控制流。
- 影响：这是已授权的破坏性变更。调用方必须使用模式匹配或明确的 `isinstance`
  分支。英文和中文 API 文档以内容等价的独立版本维护。

## D031 — Name Motion discriminators by commanded target

Superseded by D032.

- Decision: Motion bodies use the `kind` discriminator with the closed values
  `arm_pose`, `arm_joints`, `navigation`, and `ee_joint`. The corresponding
  Python API uses `MotionKind`, `ArmPoseMotion`, `ArmJointMotion`,
  `NavigationMotion`, and `EEJointMotion` with a `.kind` attribute. The former
  Motion `type`, `cartesian`, `joint`, `navigate`, and `end_effector` names are
  rejected rather than accepted as aliases.
- Basis: `type` was ambiguous beside the enclosing Action `type`; `cartesian`
  could incorrectly imply Cartesian-path interpolation; and `end_effector`
  named a component without stating that the command supplies EE joint targets.
- Impact: This is an authorized breaking V1 schema and Python API rename.
  Configuration producers and adapters must migrate atomically; strict decoding
  prevents a document from silently selecting the wrong interpretation.

## D031 — 按命令目标命名 Motion 判别字段

已由 D032 取代。

- 决策：Motion body 使用 `kind` 判别字段，封闭取值为 `arm_pose`、
  `arm_joints`、`navigation` 和 `ee_joint`。对应 Python API 使用
  `MotionKind`、`ArmPoseMotion`、`ArmJointMotion`、`NavigationMotion` 和
  `EEJointMotion`，判别属性为 `.kind`。旧 Motion 名称 `type`、`cartesian`、
  `joint`、`navigate` 和 `end_effector` 不作为别名兼容，而是直接拒绝。
- 依据：`type` 与外层 Action `type` 并列时语义含混；`cartesian` 容易让人误以为
  保证笛卡尔路径插值；`end_effector` 只说明组件，没有说明命令提供的是 EE joint
  target。
- 影响：这是已授权的 V1 schema 与 Python API 破坏性改名。配置生产方与 adapter
  必须同步迁移；严格解码可防止文档被静默解释成错误语义。

## D032 — Separate Motion target shape from solver routing

- Decision: Motion `kind` has exactly three values: `pose`, `joints`, and
  `navigation`, represented by `PoseMotion`, `JointMotion`, and
  `NavigationMotion`. Arm and end-effector joint targets share `JointMotion`.
  Every Motion has one optional scalar `solver_profile`. When present, the
  Engine passes that profile through `EEPoseSolveRequest` or
  `JointSolveRequest`; when absent, it submits directly without a trajectory.
  A direct Pose command carries its live-resolved `resolved_target`.
- Basis: Target representation and solver selection are orthogonal. A pose,
  joint map, or navigation target may use any adapter-selected solver or no
  solver, so Motion kind must not encode solver routing.
- Impact: This supersedes D031 and is an authorized breaking V1 schema and
  Python API change. Profiles are abstract adapter-routing keys. Concrete
  solver processes, IPC, credentials, and backend configuration remain outside
  Task configuration and the core.

## D032 — 将 Motion 目标形态与 Solver 路由分离

- 决策：Motion `kind` 仅有 `pose`、`joints` 和 `navigation` 三种，分别对应
  `PoseMotion`、`JointMotion` 和 `NavigationMotion`。arm 与 end-effector joint
  target 统一使用 `JointMotion`。每个 Motion 只有一个可选的标量
  `solver_profile`。存在 profile 时，Engine 通过 `EEPoseSolveRequest` 或
  `JointSolveRequest` 传给 adapter；省略时不生成 trajectory，直接提交。直接提交
  Pose 时，command 携带基于实时状态解析后的 `resolved_target`。
- 依据：目标表达与 solver 选择相互独立。pose、joint map 或 navigation target
  都可以使用 adapter 选择的任意 solver，也可以不用 solver，因此 Motion kind
  不应编码 Solver 路由。
- 影响：本决策取代 D031，是已授权的 V1 schema 与 Python API 破坏性变更。
  profile 仅是抽象的 adapter 路由 key；具体 solver 进程、IPC、凭证和后端配置
  仍不得进入 Task 配置或核心。

## D033 — Make Task the owner and sole Simulator gateway for UniSolver

- Decision: `TaskExecution` is the supported aggregate root. Each instance
  creates and exclusively owns one `UniSolverSession`, which owns exactly the
  configured backend instances. The aggregate prepares the session before the
  Engine starts and closes it after every terminal path. Direct `SolverPort`
  injection remains a migration-only low-level API.
- Decision: UniSolver never receives a `SimulatorPort`, callback, scene handle,
  or other pull-based access. Before every profiled arm solve, a private
  Task-owned planner requests `TaskPlanningSnapshot` for the exact Engine state
  revision, applies its immutable `ArmPlanningContext`, calls UniSolver, and
  returns the converted timed trajectory to the Engine.
- Decision: A planning snapshot has both `source_revision`, which must equal
  the Simulator state revision, and a monotonic integer `sequence`, which must
  equal every contained arm-context revision. Context updates are atomic and
  reject stale or conflicting revisions.
- Decision: Profiled navigation is rejected until the command path can preserve
  `NavigationPath` semantics. Non-empty cuRobo attachment contexts are rejected
  until native attached-object materialization exists. Neither feature is
  represented by fake joints or silently ignored.
- Basis: The caller must see one Task product rather than independently
  composed Action and solver modules. Task is the only layer with enough
  authority to coordinate Simulator consistency, planning, retry, cancellation,
  and resource lifetime.
- Impact: New integrations construct `TaskExecution` with Task-layer solver
  composition values and implement Task planning snapshots on their Simulator
  adapter. Session/backend creation, cancellation, error translation, and
  reverse-order idempotent cleanup are internal.

## D033 — Task 持有 UniSolver，并作为其唯一 Simulator 网关

- 决策：`TaskExecution` 是受支持的聚合根。每个实例创建并独占一个
  `UniSolverSession`，session 再持有本次执行配置的全部 backend instance。聚合根
  在 Engine 启动前 prepare session，并在所有终态路径关闭它。直接注入
  `SolverPort` 只保留为低层迁移接口。
- 决策：UniSolver 绝不接收 `SimulatorPort`、callback、scene handle 或其他主动
  拉取入口。每次带 profile 的 arm 求解前，Task 私有 planner 都针对 Engine 使用
  的精确 state revision 请求 `TaskPlanningSnapshot`，应用其中不可变的
  `ArmPlanningContext`，调用 UniSolver，再把 timed trajectory 转回 Engine。
- 决策：规划 snapshot 同时包含必须等于 Simulator state revision 的
  `source_revision`，以及必须等于其中全部 arm context revision 的单调整数
  `sequence`。context 更新是原子的，并拒绝 stale revision 与同 revision 冲突。
- 决策：在命令链路能保留 `NavigationPath` 语义前，带 profile 的 navigation
  明确拒绝；在 cuRobo 原生 attached-object materialization 完成前，非空 attachment
  context 明确拒绝。两者都不能伪装成虚拟关节，也不能静默忽略。
- 依据：外部调用方应看到一个 Task 产品，而不是分别组装 Action 与 solver 模块。
  只有 Task 同时具备协调 Simulator 一致性、规划、重试、取消与资源生命周期的
  权限。
- 影响：新接入使用 Task 层 solver composition value 创建 `TaskExecution`，并由
  Simulator adapter 实现 Task planning snapshot。session/backend 创建、取消、
  错误转译和逆序幂等清理全部是内部职责。

## D034 — Extend Motion with an ordered fluid execution step

- Decision: Mission's Motion algebra represents ordered executable Task steps,
  not only commanded kinematic target shapes. Add the closed `fluid`
  discriminator and `FluidMotion` DTO. This supersedes only D032's closed
  three-value Motion-kind set; D032's separation of kinematic target shape from
  solver routing remains in force for `pose`, `joints`, and `navigation`.
- Decision: The `fill` Action recipe is exactly
  `pose:pre_fill? -> pose:fill -> fluid:dispense -> pose:retreat?`. The required
  `fill` Pose remains the positioning command, while `dispense` is an explicit
  ordered operation rather than an Action-level tail. Other Action definitions
  reject `FluidMotion` unless their closed recipe explicitly includes it.
- Decision: `FluidMotion` has no `arm`, `solver_profile`, or `attachment`; the
  strict external codec rejects all three fields because dispensing submits no
  kinematic target and cannot change attachment state. Within the closed `fill`
  recipe, the required preceding `fill` Pose supplies the arm-bearing execution
  context from which the FastSim adapter derives its internal target for a fresh
  static source identity/frame capture.
- Decision: The serialized `fluid` Motion is flat: its typed effect fields are
  siblings of `kind`. The Python DTO instead contains one closed
  `effect` value so renderer-specific validation and execution remain reusable.
  A configured `particle_emitter` effect carries only `fluid` and `emitter`
  references after the common `verification` and `renderer` fields. Its outlet
  source, flow, seed, and finite completion limit come
  from the matching Core-owned locked
  `scenario.scene.fluids.<fluid>.emitters.<emitter>` declaration. Mission pins
  that declaration during admission and controls the Core-created emitter only
  behind a fresh static source capture; the emitter `bind` names the outlet
  source, not a receiver. Mission does not duplicate the declaration or create
  a second emitter. The `visualization_overlay` variant remains a closed inline
  visual emission with an optional source. Neither renderer associates a
  receiver or guarantees where the emitted fluid lands. The former `receiver`
  field is outside both closed schemas and is rejected.
- Decision: A configured effect's `emitter` value is the ID of its locked Core
  declaration, not a trigger time. That declaration stays disabled with
  `trigger.mode: manual`; reaching the ordered `dispense` Motion is the trigger
  for Mission to call `set_enabled(true)`. A time-bounded emission declares
  `limit.duration_s` in Core, while volume and particle limits are the other
  admitted mutually exclusive completion bounds.
- Basis: Positioning, dispensing, and retreating have distinct completion and
  evidence boundaries. Making dispensing a named Motion removes the hidden
  `special.liquid`/`motion.name == "fill"` coupling while preserving the required
  positioning Pose and Core's ownership of physical fluid configuration. The
  upper-level `fill` composition does not turn FluidMotion into container or
  received-volume evidence.
- Impact: This is an authorized breaking V1 schema and Python API change.
  `special.liquid` is removed rather than retained as an alias; producers,
  adapters, examples, and evidence tests migrate atomically. FastSim's Mission
  adapter executes `FluidMotion`, while runtimes without a fluid Motion adapter
  reject it before executing any Task step.

## D034 — 用有序流体执行步骤扩展 Motion

- 决策：Mission 的 Motion 代数表示 Task 中有序、可执行的步骤，而不只表示运动学
  命令的目标形态。新增封闭判别值 `fluid` 和 `FluidMotion` DTO。本决策仅取代
  D032 关于 Motion kind 只有三个取值的封闭集合；对于 `pose`、`joints` 和
  `navigation`，D032 中“运动学目标形态与 solver 路由分离”的约束仍然有效。
- 决策：`fill` Action 的 recipe 固定为
  `pose:pre_fill? -> pose:fill -> fluid:dispense -> pose:retreat?`。必需的 `fill`
  Pose 继续负责定位，`dispense` 则是显式的有序操作，而不是 Action 层 tail。除非
  其他 Action 的封闭 recipe 明确包含 `FluidMotion`，否则一律拒绝它。
- 决策：`FluidMotion` 没有 `arm`、`solver_profile` 或 `attachment`；dispense 不提交
  运动学 target，也不能改变 attachment 状态，因此严格外部 codec 必须拒绝这三个字段。
  在封闭的 `fill` recipe 内，必需且先执行的 `fill` Pose 提供带 arm 的执行上下文，
  FastSim adapter 从中派生 fresh static source identity/frame capture 使用的内部 target。
- 决策：序列化的 `fluid` Motion 使用扁平结构，其 typed effect 字段与 `kind`
  同级；Python DTO 内部则持有一个封闭的 `effect` value，以复用各 renderer
  的校验与执行逻辑。configured `particle_emitter` effect 除通用的
  `verification` 和 `renderer` 外，只携带 `fluid` 和 `emitter` 引用；outlet source、
  flow、seed 和有限 completion limit 均来自
  对应、由 Core 持有的 locked
  `scenario.scene.fluids.<fluid>.emitters.<emitter>` 声明。Mission 在 admission
  阶段固定该声明，并且只在 fresh static source capture 后控制由 Core 创建的
  emitter；emitter `bind` 描述的是出口 source，不是 receiver。Mission 不复制该声明，
  也不创建第二个 emitter。`visualization_overlay` variant 仍是带可选 source 的封闭
  inline visual emission。两种 renderer 都不关联 receiver，也不保证流体落点；旧
  `receiver` 字段位于两种封闭 schema 之外，必须拒绝。
- 决策：configured effect 的 `emitter` 值是 Core locked declaration 的 ID，不是触发
  时间。该声明保持 disabled 且 `trigger.mode: manual`；执行到有序的 `dispense` Motion
  才触发 Mission 调用 `set_enabled(true)`。按时间结束的出液在 Core 中声明
  `limit.duration_s`，volume 与 particle limit 是另外两种互斥的 completion bound。
- 依据：定位、dispense 和 retreat 具有不同的完成与证据边界。把 dispense 建模为
  具名 Motion，既消除了 `special.liquid` 与 `motion.name == "fill"` 的隐藏耦合，
  又保留必需的定位 Pose 以及 Core 对物理流体配置的所有权。上层 `fill` 组合不会让
  FluidMotion 成为容器关联或接收体积证据。
- 影响：这是已授权的 V1 schema 与 Python API 破坏性变更。
  `special.liquid` 直接删除，不保留为别名；配置生产方、adapter、示例和证据测试
  必须原子迁移。FastSim 的 Mission adapter 执行 `FluidMotion`；没有 fluid Motion
  adapter 的 runtime 必须在执行任何 Task 步骤前拒绝它。

## D035 — Represent every pose target as one named transform chain

- Decision: Replace the direct serialized `PoseMotion.pose` field with one
  required `PoseMotion.target`. A target contains a named root `pose` plus a
  finite `trans` tuple. An empty tuple is the direct-pose case; no separate
  alignment or place-target variant exists.
- Decision: Root and trans names encode forward relation direction. Adjacent
  names must close (`world_to_place`, `place_to_cup`, `cup_to_ee`) and evaluation
  is `world_T_next = world_T_current * current_T_next`. A trans is either a
  constant position/WXYZ quaternion, a bounded Z-axis rotation sample, or one
  live `from_object`-to-`to_link` relation resolved from the planning capture.
- Basis: Grasp, carry, placement, and longer frame calculations differ only in
  chain length. The calculation should consume declared pose relations without
  reading an object's current world pose or encoding solver/controlled-link
  ownership.
- Impact: This is an authorized breaking V1 schema and Python API change. The
  strict codec rejects `PoseMotion.pose`. Names are unique, relation endpoints
  close, and live lookup is unique and fail-closed. The installed MissionPlugin
  evaluates constant, sampled, and live relations; the
  retained test/migration runtimes reject non-empty chains because their legacy
  ports do not carry a coherent attachment relation.

## D035 — 将所有 pose target 表示为一条具名变换链

- 决策：用必需的 `PoseMotion.target` 取代直接序列化的 `PoseMotion.pose` 字段。target
  包含一个具名根 `pose` 和有限 `trans` tuple。空 tuple 就是直接 pose，不再定义单独的
  alignment 或 place-target 变体。
- 决策：根与 trans 的名称编码正向变换方向，相邻名称必须闭合，例如
  `world_to_place`、`place_to_cup`、`cup_to_ee`；计算恒为
  `world_T_next = world_T_current * current_T_next`。trans 可以是 position/WXYZ
  quaternion 常量、有限的 Z 轴旋转采样，或从 planning capture 现场解析的一条
  `from_object` 到 `to_link` 关系。
- 依据：抓取、搬运、放置以及更长的 frame 计算本质上只有链长不同。计算模块只应消费
  已声明的 pose 关系，不读取物体当前 world pose，也不编码 solver 或被控 link 的归属。
- 影响：这是已授权的 V1 schema 与 Python API 破坏性变更。严格 codec 拒绝
  `PoseMotion.pose`。名称必须唯一、关系端点必须闭合，live 查询必须唯一并 fail closed。
  已安装 MissionPlugin 支持常量、采样与现场关系；保留的
  test/migration runtime 因 legacy port 不携带 coherent attachment relation，会明确拒绝
  非空链条。
