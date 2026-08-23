# AGENTS.md — AI Collaboration Rules / AI 协作规范

This is the working agreement for AI coding agents across the repository.
It is the only agent-instruction file in the project. Every rule is provided in English and Chinese;
both versions express the same requirement.

本文是整个仓库中所有 AI 编码代理必须遵守的协作规范，也是项目唯一的代理规范文件。
每条规则均提供中英文版本，两个版本表达相同要求。

## Project purpose / 项目目标

The project is a simulator-independent Python 3.11+ Task execution library with
an integrated UniSolver subsystem. It validates and executes robot Tasks as
explicit, ordered Motions. Keep the system deterministic, strongly typed,
immutable at its boundaries, and independent of any concrete simulator,
transport, or deployment.

本项目是一个独立于仿真器的 Python 3.11+ Task 执行库，内含 UniSolver 子系统。
它将机器人任务（Task）验证并执行为显式、有序的动作单元（Motion）。系统必须
保持确定性、强类型和边界不可变，并独立于任何具体仿真器、传输方式或部署环境。

Read these sources before changing behavior / 修改行为前阅读以下资料：

- `README.md`: current architecture and verification commands / 当前架构和验证命令。
- `docs/architecture/adr/`: accepted design decisions; non-superseded
  decisions are constraints / 已接受的设计决策；未被取代的决策属于强制约束。
- `docs/interfaces/system-boundary.md`: top-level upstream/downstream contract / 顶层上下游契约。
- `docs/interfaces/integration-guide.md`: detailed external contract / 详细外部接入契约。
- `docs/reference/action-support-matrix.md`: closed Action recipes / 封闭的 Action 配方。
- `docs/reference/configuration.md`: serialized schema / 序列化配置模式。

If documentation and implementation disagree, identify the inconsistency. Do
not silently choose one, and do not break the public contract unless the task
explicitly authorizes a breaking change.

如果文档与实现不一致，应明确指出不一致之处，不得擅自选择其中一方；除非任务
明确允许破坏性变更，否则不得破坏公共契约。

## Error handling: explicit Result only / 错误处理：仅使用显式 Result

Python has no built-in `Result` type. This project must provide and use a typed
project-owned result algebra, conceptually `Result[T, E] = Ok[T] | Err[E]`,
implemented with frozen, slotted dataclasses and exhaustive pattern matching.
Do not add a third-party dependency only to obtain `Result`.

Python 标准库没有内建 `Result` 类型。本项目必须提供并使用项目自有的强类型结果
代数，其概念为 `Result[T, E] = Ok[T] | Err[E]`，使用冻结且带 slots 的数据类
实现，并通过穷尽模式匹配处理。不得仅为获得 `Result` 而增加第三方依赖。

- Do not use `raise`, `try`, `except`, bare exception propagation, or exceptions
  as normal control flow in production code. (`catch` in other languages maps
  to Python's `except` and is prohibited as well.)
  / 生产代码不得使用 `raise`、`try`、`except`、裸异常传播，也不得将异常作为
  正常控制流。（其他语言中的 `catch` 对应 Python 的 `except`，同样禁止。）
- Return `Ok(value)` for success and `Err(typed_error)` for every expected
  failure. Error variants must retain useful context such as path, origin,
  error code, message, retry hint, and state revision where applicable.
  / 成功返回 `Ok(value)`，所有可预期失败返回 `Err(typed_error)`。错误类型必须按
  需保留路径、来源、错误码、消息、重试提示和状态版本等有效上下文。
- Never implement or call `unwrap`, `expect`, `unwrap_or`, or an equivalent API
  that hides or bypasses an error branch. Handle each `Result` at the call site
  with `match` or explicit `isinstance` branches and return/transform the error
  immediately.
  / 禁止实现或调用 `unwrap`、`expect`、`unwrap_or` 以及任何隐藏或绕过错误分支
  的等价 API。必须在调用处使用 `match` 或显式 `isinstance` 分支就地解开，并
  立即返回或转换错误。
- Composing operations must use small typed combinators or explicit pattern
  matching. Every branch must remain visible and statically checkable.
  / 组合操作应使用小型强类型组合函数或显式模式匹配；每个分支都必须可见且可被
  静态检查。
- External Python APIs may still throw despite this rule. Keep such calls in a
  narrow adapter boundary designed to translate foreign failures into `Err`.
  Adding an exception-based boundary requires explicit user approval and must
  not leak exceptions into domain code.
  / 外部 Python API 即使在此规则下仍可能抛出异常。此类调用必须被限制在狭窄的
  适配器边界内，并转换为 `Err`。新增基于异常的边界须获得用户明确许可，且异常
  不得泄漏到领域代码中。
- Existing exception-based code is legacy, not precedent. When touching it,
  migrate the affected path to `Result` as far as the requested scope permits;
  do not expand exception-based behavior. A repository-wide migration must be
  handled as an explicit, separately verified change.
  / 现有基于异常的代码属于遗留实现，不构成先例。修改相关代码时，应在任务范围
  允许的程度内迁移到 `Result`，不得扩大异常式行为。全仓迁移必须作为明确且单独
  验证的变更进行。

Preferred handling pattern / 推荐的处理方式：

```python
result = decode_task(document)
match result:
    case Ok(task):
        return admit_task(task)
    case Err(error):
        return Err(error.with_context(operation="decode_task"))
```

## Functional programming style / 函数式编程风格

- Prefer pure functions, immutable values, explicit inputs and outputs, and
  expression-oriented transformations. Keep side effects at port/adapter/host
  boundaries.
  / 优先使用纯函数、不可变值、显式输入输出和面向表达式的数据转换。副作用应仅
  位于端口、适配器或宿主边界。
- Prefer transformation pipelines over in-place mutation. Return a new value
  instead of changing an input object or shared collection.
  / 优先使用数据转换管道而非原地修改；返回新值，不修改输入对象或共享集合。
- Use tuples, frozen dataclasses, read-only mappings, comprehensions, generators,
  and small higher-order helpers where they improve clarity.
  / 在能提升清晰度时，使用元组、冻结数据类、只读映射、推导式、生成器和小型
  高阶辅助函数。
- Avoid hidden state, global mutation, boolean flag cascades, and functions that
  both compute a value and perform unrelated I/O.
  / 避免隐藏状态、全局修改、布尔标志级联，以及同时计算结果并执行无关 I/O 的
  函数。
- Do not force a functional abstraction when it makes domain state transitions
  less explicit. The runtime state machine may remain object-oriented at its
  shell, but its decisions and transformations should be pure functions.
  / 如果函数式抽象会降低领域状态转换的明确性，则不要强行使用。运行时状态机的
  外壳可以保留面向对象形式，但其中的决策和转换应采用纯函数。

## Non-negotiable architecture / 不可破坏的架构约束

- Never import `/home/ubuntu/code/fastsim`; it is read-only reference material.
  / 禁止导入 `/home/ubuntu/code/fastsim`；它仅用于只读参考。
- Keep simulator and solver integration behind `SimulatorPort` and `SolverPort`.
  Deployment, IPC, credentials, and backend details do not belong in Action
  configuration or the engine.
  / 仿真器和求解器集成必须位于 `SimulatorPort` 与 `SolverPort` 之后。部署、IPC、
  凭证和后端细节不得进入 Action 配置或执行引擎。
- Treat the FastSim Mission Plugin as the deployment boundary and `ruletask`
  as its complete internal Task implementation. UniSolver is a private
  RuleTask submodule, not a sibling product or a separately supported API.
  / FastSim Mission Plugin 是部署边界，`ruletask` 是其完整的内部 Task
  实现。UniSolver 是 RuleTask 的私有子模块，不再是同级产品或独立受支持 API。
- Keep every solver implementation module under `ruletask.unisolver`:
  `ruletask.unisolver.arm`, `ruletask.unisolver.core`,
  `ruletask.unisolver.navigation`, and `ruletask.unisolver.backends`. Do not
  recreate a root-level `unisolver` package or compatibility facade.
  / 所有 solver 实现模块必须位于 `ruletask.unisolver` 下，包括
  `ruletask.unisolver.arm`、`ruletask.unisolver.core`、
  `ruletask.unisolver.navigation` 和 `ruletask.unisolver.backends`。不得重新创建
  根级 `unisolver` package 或兼容 facade。
- UniSolver receives only frozen, revisioned values pushed by Task. It must not
  receive `SimulatorPort`, callbacks, scene handles, or implicit world reads.
  / UniSolver 只接收 Task 推入的冻结且带 revision 的值，不得取得
  `SimulatorPort`、callback、scene handle 或隐式读取 world。
- Keep Task configuration, Actions, Motions, ports, pose admission, recovery,
  runtime, and the Task-owned solver bridge under the `ruletask` namespace.
  The package root is the FastSim Mission project; do not add another wrapper Python
  package around `ruletask`.
  / Task 配置、Action、Motion、port、pose admission、recovery、runtime 以及
  Task 持有 solver 的桥接层都必须位于 `ruletask` 命名空间；package 根目录就是
  FastSim Mission 项目，不得在 `ruletask` 外再套一层 wrapper Python package。
- Canonical DTOs must be frozen, slot-based dataclasses. Attempt-local state
  must never mutate an admitted Task.
  / 规范 DTO 必须使用冻结且带 slots 的数据类；单次尝试的局部状态不得修改已准入
  的 Task。
- Decoding must be strict, explicit, deterministic, and path-aware. YAML and
  JSON share one typed decoder and validation path.
  / 解码必须严格、显式、确定且包含路径信息；YAML 和 JSON 共用同一强类型解码与
  验证路径。
- Preserve closed Action recipes and deterministic Motion order. Do not add
  inheritance, child Actions, hidden Motion generation, Goal/Evaluator/Behavior
  objects, or open-ended special payloads inside RuleTask. The outer Scenario
  Plugin may compose independently frozen `behaviour` and `evaluation` branches
  as specified by ADR 0006; evaluation state must never enter `TaskConfig` or an
  Action.
  / 保留封闭 Action 配方和确定的 Motion 顺序。不得增加继承、子 Action、隐藏
  Motion 生成、RuleTask 内的 Goal/Evaluator/Behavior 对象或开放式特殊载荷。
  外层 Scenario Plugin 可以按 ADR 0006 组合独立冻结的 `behaviour` 与
  `evaluation` 分支；evaluation 状态不得进入 `TaskConfig` 或 Action。
- Attachment is part of Motion success. Retry is Task-scoped, accepts only an
  explicit retryable Simulator result, restores the pre-Action snapshot, and
  restarts from the first Motion.
  / 附着操作属于 Motion 成功条件。重试策略属于 Task，仅接受仿真器明确给出的可
  重试结果，恢复 Action 前快照，并从第一个 Motion 重新开始。
- Resolve dynamic frames from live Simulator state on every attempt; freeze
  local and remote pose data once during admission.
  / 每次尝试均从实时仿真器状态解析动态坐标系；本地和远程位姿数据在准入时只
  冻结一次。
- Keep `TaskExecutionEngine` and `TaskExecutionHost` single-use and preserve
  deterministic trace ordering.
  / `TaskExecutionEngine` 和 `TaskExecutionHost` 必须保持单次使用，并维持确定的
  追踪顺序。

## Code and comments / 代码与注释

- Target Python 3.11+ and strict mypy. Use precise domain types; avoid `Any`,
  unchecked casts, untyped dictionaries, and stringly typed states.
  / 面向 Python 3.11+ 并通过严格 mypy。使用精确的领域类型，避免 `Any`、未经
  检查的类型转换、无类型字典和字符串化状态。
- Add `from __future__ import annotations` to Python modules and keep imports
  cycle-safe with `TYPE_CHECKING`, local imports, or the existing lazy exports.
  / Python 模块应添加 `from __future__ import annotations`，并使用
  `TYPE_CHECKING`、局部导入或既有延迟导出方式避免循环依赖。
- All source-code comments, docstrings, identifiers, error codes, and developer
  log messages must be written in English. Do not mix Chinese into source files
  except in explicit localization resources or bilingual documentation.
  / 所有源码注释、文档字符串、标识符、错误码和开发日志消息必须使用英文。除明确
  的本地化资源或双语文档外，不得在源码文件中混入中文。
- Comments explain invariants and reasons, not syntax. Delete stale comments
  when behavior changes.
  / 注释用于解释约束和原因，而不是复述语法；行为变化时必须删除过时注释。
- Preserve public imports from `ruletask.*`. A new public symbol requires
  matching domain exports, facade exports, API docs, and package tests.
  / 保持 `ruletask.*` 公共导入兼容。新增公共符号时必须同步领域导出、门面
  导出、API 文档和包测试。

## Bilingual documentation / 中英双语文档

- Keep all human-facing Markdown documentation under the root `docs/` tree,
  except the conventional root `README.md`, `README.zh-CN.md`, and this one root
  `AGENTS.md`. Do not add documentation or agent files inside source packages.
  / 除根级 `README.md`、`README.zh-CN.md` 和唯一的 `AGENTS.md` 外，所有面向
  人的 Markdown 文档必须位于根级 `docs/` 目录；不得在源码包内增加文档或代理
  规范文件。

- All human-facing Markdown documentation must contain complete English and
  Chinese content. Neither language may be a shortened summary of the other.
  / 所有面向使用者的 Markdown 文档必须同时包含完整英文和完整中文；任何一方都
  不得只是另一方的缩略摘要。
- Keep English first and Chinese second within each section unless an existing
  document has a clearly established bilingual layout. Use matching heading
  levels and keep code examples shared when they are language-neutral.
  / 除非现有文档已确立其他双语布局，否则每节先英文、后中文，并保持标题层级
  对应；与语言无关的代码示例可以共用。
- Any documentation change must update both languages in the same patch. Public
  schema, API, recipe, error, retry, and runtime changes require corresponding
  bilingual documentation and examples.
  / 任何文档变更都必须在同一补丁中同步两种语言。公共模式、API、配方、错误、
  重试和运行时行为的变化必须同步更新双语文档及示例。
- File names, API names, serialized fields, commands, and code remain unchanged
  between languages. Prefer stable project terminology: Task（任务）、Action
  （动作）and Motion（动作单元）.
  / 文件名、API 名、序列化字段、命令和代码在两种语言中保持不变。术语优先固定为
  Task（任务）、Action（动作）和 Motion（动作单元）。

## Change workflow / 修改流程

1. Inspect relevant implementation, tests, facade exports, and contract docs.
   / 检查相关实现、测试、门面导出和契约文档。
2. Make the smallest coherent change; do not refactor unrelated code or edit
   `build/`, `dist/`, `*.egg-info`, or `__pycache__`.
   / 进行最小且完整的变更；不得重构无关代码或编辑生成物与缓存目录。
3. Add or update tests with the implementation. Prefer observable contract
   tests over private implementation assertions.
   / 实现必须同步新增或更新测试；优先测试可观察契约，不依赖私有实现细节。
4. Update both documentation languages and examples when public behavior changes.
   / 公共行为变化时同步更新中英文文档和示例。
5. Add an ADR entry only for a durable architectural decision not already
   covered. Never rewrite accepted history; explicitly supersede it.
   / 仅当出现尚未覆盖的长期架构决策时新增 ADR；不得改写已接受的历史，必须明确
   标记取代关系。
6. Run focused checks while iterating and all required checks before completion.
   / 迭代时运行聚焦检查，完成前运行所有必需检查。

## Tests and verification / 测试与验证

- Mirror production areas under `tests/`; deterministic shared fakes belong in
  `tests/support`. Cover success, strict rejection, boundary values, and affected
  failure/recovery paths.
  / 测试目录应映射生产模块；确定性的共享假对象放在 `tests/support`。覆盖成功、
  严格拒绝、边界值及受影响的失败与恢复路径。
- Assert ordering and immutability when contractual. Do not depend on a running
  simulator, network, wall-clock timing, test order, or global mutable state.
  / 当顺序和不可变性属于契约时必须断言。测试不得依赖运行中的仿真器、网络、墙钟
  时间、测试顺序或全局可变状态。
- For new code, test every `Ok` and `Err` branch and demonstrate that callers
  handle errors without `unwrap` or exceptions.
  / 新代码必须测试每个 `Ok` 和 `Err` 分支，并证明调用方不使用 `unwrap` 或异常
  即可处理错误。

Run from the repository root / 在仓库根目录执行：

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python -m pytest -q
python -m mypy
python -m compileall -q scenario ruletask
python -m build
```

Use the narrowest relevant test during iteration, but run the full suite for
shared contracts or public behavior. Report skipped or unavailable commands and
their exact reason; never imply a check passed when it did not run.

迭代时先运行最相关的最小测试；共享契约或公共行为发生变化时必须运行完整测试。
若命令被跳过或不可用，应报告准确原因，未运行的检查不得声称已经通过。

## Final review / 最终检查

Before finishing, confirm / 完成前确认：

- no new `raise`, `try`, `except`, `unwrap`, or equivalent escape hatch exists;
  every expected failure is an explicitly handled typed `Err`;
  / 未新增 `raise`、`try`、`except`、`unwrap` 或等价逃生口；所有可预期失败都以
  强类型 `Err` 显式处理；
- side effects are isolated and domain transformations are pure where practical;
  / 副作用已隔离，领域转换在可行范围内保持纯函数；
- simulator/solver independence and immutable admitted input are preserved;
  / 保持仿真器与求解器独立，并保持已准入输入不可变；
- failure origin, error code, retry hint, state revision, and trace context are
  retained;
  / 保留失败来源、错误码、重试提示、状态版本和追踪上下文；
- public facade exports, bilingual docs, examples, and tests agree;
  / 公共门面导出、双语文档、示例和测试相互一致；
- comments are English and no generated files, caches, credentials, machine-
  specific paths, or unrelated edits were introduced.
  / 注释使用英文，且未引入生成文件、缓存、凭证、机器特定路径或无关修改。
