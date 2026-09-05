# 独立 Evaluation 与统一执行图

[English](blueprint-evaluation-control.md) | [简体中文](blueprint-evaluation-control.zh-CN.md)

状态：`mission-blueprint/2` 已实现版本化编译器、执行调度和图形编辑器。
Action、Motion、Evaluation 使用相同控制接口，顺序、分支、并行和汇合由图表达。
本文件描述当前 v2 契约；`mission-blueprint/1` 及
[纯评测 v1 示例](../../examples/blueprint/evaluation-only.yaml) 保留原义。
Checkpoint 按用户要求暂缓；本功能不依赖首节点暂停配置。

## 1. 一个图模型，三种平级能力

每个工作节点有输入与两个控制出口：`success`、`failure`。Action/Motion 的成功
表示自身执行和必要收尾成功，不附加目标位置、物品状态等业务评测。
Evaluation 独立计算指标，按其检测模式选择成功或失败出口。
任何一种节点都可以接在另一种节点之后，也可以与另一种节点并行。

```mermaid
flowchart LR
    A[Action A] -->|success| B[Evaluation B]
    A -->|success| C[Evaluation C]
    A -->|failure| R[恢复节点]
    B -->|success| J{AND / OR}
    C -->|success| J
    J -->|success| D[下一节点 D]
    J -->|failure| F[失败处理]
```

图中的阶段是一段分叉后汇合的流程，没有独立 Stage 或 `checks` 容器。
AND/OR 使用通用 `join` 节点，也有成功和失败出口。汇合有独立运行记录：
汇合失败时 D 尚未执行，因此不能把汇合失败记成 D 的 Action 报错。
当前编辑器将汇合作为可编辑节点显示，不依赖折叠到后继入口的特殊界面。

`scenario.evaluation` 保存指标定义、判据和可选报告；`scenario.behavior.task`
保存节点和连线。Action 保留固定 Motion 配方。指标不放进 Action/Motion 参数中，
纯评测流程使用同一个图引擎。同一指标可以被多次引用，定义不可变，结果、检测窗口、
循环轮次与尝试状态属于各次调用。

## 2. 连线就是控制流

1. `A.success → B`：A 成功才启动 B；失败出口只在 A 失败后激活。
2. 同一个实际触发的出口连接 B、C、D，就同时激活三个并行分支，连线数组顺序不决定串行执行。
3. 成功和失败出口互斥；同时连接两个出口不会同时执行两边。
4. AND/OR 汇合结果只激活后继一次，不会每到一条线就运行一次后继。
5. 失败可以连接恢复、重新检测、其他 Action 或失败结束，处理方式由图声明。

`A.failure → R` 会启动 R，R 再按自身结果选择出口。直接把 failure 连接到
`join.input`，则向该输入槽提交失败结果；成功恢复节点再连接到同一槽可以提交成功。
错误保留类型化 code 和执行记录。代次变化、未知控制结算等致命错误终止执行，
不能通过普通失败边或重试继续派发运动。

并行表示同时可调度，运动仍遵守真实实体和控制轴资源仲裁，不抢占冲突资源。
Evaluation 不占运动写锁，使用独立的有界评测调度池，持续等待新事实时释放采样槽位。
`max_parallel` 控制执行容量，普通 v2 多边扇出可以超过槽位数并排队；
它不会把 Motion 和 Evaluation 放在同一个会互相饿死的执行池中。

`success` 和 `fail` 节点可以分别从自身的成功、失败出口继续连线，未连后继时才结束
当前路径。`success.failure` 和 `fail.success` 属于不可能激活的出口，编译器拒绝。

## 3. AND 与 OR 的准确含义

| 汇合 | 成功 | 一路失败 | 放行下一节点前 |
| --- | --- | --- | --- |
| AND | 本次并行域所有输入槽成功 | 该分支的恢复路径已经结束仍失败时，汇合失败并取消其余分支 | 等待域内实际操作收尾 |
| OR | 任一输入槽成功 | 其他分支仍可能成功时继续等，全部失败才失败 | 选定唯一赢家，取消其余分支并等待收尾 |

OR 固定采用取消并排空其余分支的策略，不留下后台动作，也不取消本域之外的任务。
迟到的成功不能再次触发后继。多个完成结果同时可处理时，按记录的调度完成顺序
选定一个逻辑赢家；这不表示它在物理上更早完成。

取消不是普通业务失败，OR 取消败者不会触发败者的失败恢复路径。
节点记录保留 `cancelled` 状态与原因。收尾异常或未知控制/副作用结算可以阻止汇合
成功放行；已有成功候选也不能绕过这项要求。

未声明显式汇合的扇出，在当前流程边界按隐式 AND 汇总并排空。
需要共享后继时应使用显式 `join`；并行分支不能直接接到同一个普通节点，
由到达次数隐式触发它。

## 4. 汇合按本次分支归属，不按入线数量

一次实际出口扇出创建一个运行时 fork 域。汇合只接收本域分支的结果和关闭记录。
子图调用、循环、重试以及嵌套扇出创建独立实例，旧尝试的结果不能进入新实例。
这些身份由调度器管理，不要求配置手写 token。

例如 A 成功后启动 B、C；B 失败后执行 R；B 成功或 R 成功都接入 AND 的输入槽 `b`，
C 接入输入槽 `c`。汇合等待两个槽，而不是三条静态入线。未选择的互斥路径不是
额外待完成分支。B 失败后仍有恢复路径，整个 B 分支就仍在执行。

当前编译器要求可审阅的 `fork: {node, port}` 和 `inputs`。一个实际扇出出口对应
至多一个显式汇合；输入槽数量等于该出口的并行分支数量。每个分支必须存在一条
到达自己输入槽的路径。互斥成功/恢复路径可以共享槽，真正并行的路径不能共享槽。
嵌套扇出必须先完成自己的汇合再进入外层汇合；跨 fork 的入线、一个分支认领多个槽、
无来源的槽、歧义普通节点合并均拒绝编译。

对于显式汇合，未到达汇合就结束的路径会关闭分支，不能凭“最后一个节点成功”
冒充该槽已经成功到达。成功死路使用 `BRANCH_CLOSED` 诊断；无恢复后继的失败
保留失败结果。根流程的未处理失败使执行失败，OR 域内部的失败由 OR 规则处理。

`sequence`、`branch`、`parallel`、`retry`、`loop`、`foreach` 和 `subgraph`
等已有控制节点仍可使用。容器的各个 children/body/recover 保有独立作用域，
控制边不得穿越这些边界。子图定义包含 `entry`、`nodes`、`edges`，可带 `inputs`
和 `outputs`，继承根图 v2 版本。直接回边、递归子图和无预算反馈关系均拒绝；
反复执行通过有界 Loop/Retry/Foreach 表达。

## 5. YAML 与画布对应

以下是当前编译器可接纳的场景片段：A 执行后同时启动 B、C，汇合后进入 D。
将 `join.mode` 从 `and` 改为 `or` 即可改变汇合规则。它不是完整 Run；实际运行时
仍需声明插件和真实场景，并解析机器人别名、控制轴和指标实体身份。

```yaml
scenario:
  evaluation:
    schema: mission-evaluation/2
    metrics:
      target_position:
        kind: joint_error
        entity_id: robots.robot_a
        joint_id: arm_joint
        target: 0.25
        unit: rad
        tolerance: 0.02
      low_speed:
        kind: linear_speed
        entity_id: robots.robot_a
        tolerance: 0.05
  behavior:
    task:
      schema: mission-blueprint/2
      name: uniform-flow
      entry: a
      limits: {timeout_s: 30, max_activations: 30}
      nodes:
        a:
          kind: action
          action:
            name: move-arm
            type: move_to_joint_state
            robot: robot_a
            motions:
              move: {kind: joints, arm: right, joints: {arm_joint: 0.25}}
        b: {kind: evaluation, metric_id: target_position, mode: check}
        c: {kind: evaluation, metric_id: low_speed, mode: check}
        join:
          kind: join
          mode: and
          fork: {node: a, port: success}
          inputs: [b, c]
        d: {kind: success}
        failed: {kind: fail, code: FLOW_FAILED}
      edges:
        - {id: a_b, from: {node: a, port: success}, to: {node: b}}
        - {id: a_c, from: {node: a, port: success}, to: {node: c}}
        - {id: a_failed, from: {node: a, port: failure}, to: {node: failed}}
        - {id: b_join, from: {node: b, port: success}, to: {node: join, input: b}}
        - {id: c_join, from: {node: c, port: success}, to: {node: join, input: c}}
        - {id: join_d, from: {node: join, port: success}, to: {node: d}}
        - {id: join_failed, from: {node: join, port: failure}, to: {node: failed}}
```

B、C 未连接的 failure 会关闭各自分支并通知 join。若增加 `B.failure → R`
和 `R.success → join`，后者仍接 `input: b`。

v2 使用独立 `edges` 数组，不接受节点内的 v1 `on_success`/`on_failure`。
每条边需要唯一 `id`，起点指定 `node` 和 `port`，普通终点只指定 `node`，
汇合终点还必须指定有效的 `input`。重复边、不存在的节点和错误端口均拒绝。
节点参数、连线、布局和运行实例独立；控制线不会隐式覆盖参数。

数据继续使用显式类型化绑定，例如 `{from: {node: b, output: value}}`。
编译器检查每条可执行路径上的可用性：并行兄弟运行中不能读取对方尚未保证产生的值；
AND 成功后可以读取所有已成功分支保证产生的值；OR 后只保证所有可能赢家均有的数据。
`join.result` 提供包含 `winner`、`branches` 和域身份的结果对象，保留赢家来源；
不能直接引用一个可能被取消的分支并假定其值存在。

## 6. 纯 Evaluation 图、持续检测与可选报告

把上例 A 改成 Evaluation，同样的边就成为纯评测图。A 使用 `await` 达标后，
再扇出 B、C，就能表达“持续检测 A，结束后并行检测 B/C”。执行后检测只需连接
`Action.success → Evaluation`，不附加并行生命周期规则。

| Evaluation 模式 | 未达标 | 达标 | 完成边界 |
| --- | --- | --- | --- |
| `check` | failure | success | 一次有效检查 |
| `await` | pending，等待新事实 | 满足 `stable_ticks` 后 success | 达标、`timeout_s` 或 `stop_when` |
| `maintain` | 有效证据显示约束违反即 failure | 继续监视，不提前成功 | 在 `stop_when` 边界判定已接纳证据与稳定窗口 |

`await` 必须声明 `timeout_s` 或 `stop_when`；`maintain` 必须声明 `stop_when`，
也可使用 `timeout_s` 设置额外上限。二者 `stable_ticks` 默认为 1，范围 1–100000；
`check` 不接受此字段。重复或倒序证据失败，不能累计稳定次数；`await` 遇到跳 tick
重新开始稳定计数，`maintain` 遇到跳 tick 则以 `EVALUATION_COVERAGE_GAP` 失败。
`maintain` 要求整个已接纳采样窗口均通过，截止前还需满足 `stable_ticks`；
否则以 `EVALUATION_STABILITY` 失败。未达到目标而继续等待，应使用 `await`，
不要把 `maintain` 当成允许前期不达标的等待模式。

任意 `maintain` 节点（包括默认只要求一个样本）以及 `stable_ticks > 1` 的 `await`
都在 Mission prepare 时要求公开 `observations` 授权。tick 通知只唤醒读取，
指标事实仍来自 SceneQuery；不能用假定达标的样本补齐覆盖缺口。

指标结果保留 validity、value、unit、passed、score、evidence、error。
证据不可用属于类型化错误，不能静默略过，也不是一次有效的“不达标”。
只定义数值/分数而没有判据的指标可用于报告或 `evaluate` 取值，不能用于
`evaluation` 的三种决策模式。v1 `evaluate` 的“成功取得 false 仍然执行成功”
原义保留，在 v2 中继续使用 `kind: evaluate` 也保持这一点。

`mission-evaluation/2` 的 `report` 可选。仅定义 `metrics` 不产生最终评测报告；
按节点检测仍正常工作。需要报告时，在同一 evaluation 映射内显式增加：

```yaml
report:
  boundary: execution_end
  metrics: [target_position, low_speed]
  aggregate:
    weights: {}
    require_pass: [target_position, low_speed]
    missing: error
```

报告只评选中的指标，全部来自一次新的原子快照，不复用各节点的历史分数。
`weights` 非空时，只能引用已选中且定义了 score 映射的指标，权重必须为正；
空权重允许只有通过判定、没有总分的报告。`require_pass` 必须引用选中且有判据的指标，
缺失策略固定为 `error`。报告边界当前只支持 `execution_end`。

未配置 report，或执行被取消、超过总超时、发生致命错误而未进入最终采样时，
执行记录中的 `evaluation: null` 表示没有产生最终评测，不表示零分或未达标。
报告读取也受剩余执行超时约束。`mission-evaluation/1` 保留必填全目录 aggregate 原义。

只读运行入口是同一 Mission distribution 内的 `plugin://fastsim/mission-evaluation`：

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission-evaluation
    config:
      blueprint:
        inputs: {}
```

该入口角色为 `data_consumer`，声明 `event.publish`、`run.lifecycle`、
`scenario.read`、`scene.query`，按检测模式使用 `observations`；不请求
`control`、`control.targets`，不创建控制 session。它只接纳没有物理执行叶子的
Blueprint，出现 Action、Motion 或 coordinated_motion 时拒绝准备。
需要物理执行的混合图使用 `plugin://fastsim/mission`。纯评测图本身不会推动物理世界，
世界改变由仿真或其他已授权系统负责；本地蓝图调试接口也不会增加机器人控制授权。

## 7. 运动结束即截止检测

普通 AND 会等待两边成功。Motion 成功后，尚未完成的 Evaluation 仍可继续等待，
直到自己的截止条件；这是普通 AND 语义。

需要“Motion 结束时 Evaluation 仍 pending 就失败”时，将 M、E 作为同一出口的
两个直接分支入口，让它们接入 AND，并在 E 上显式声明：

```yaml
stop_when:
  node: m
  event: settled
  boundary: logical_completion
```

这里 E 使用 `await`：目标提前达到可先成功，M 自身失败仍使 AND 失败；M 先结束而
E 尚未完成时，E 以 `NODE_DEADLINE` 失败，且截止后的新采样不能补算成功。
使用 `maintain` 可以表达“从首次有效采样起一直成立，直到 M 结束”；它会在任何
有效样本违反约束时立即失败，而不是只检查结束时的一个目标值。

为确保持续检测先完成初始检查并订阅就绪，再派发 M，在 M 上增加：

```yaml
ready_after: [e]
```

就绪是评测源确认订阅已经打开的 ack，不是创建了一个异步任务，也不是下一份指标
事实已经到达。如果 await 已提前成功，其完成结果也满足依赖；检测在就绪前失败则
M 以 `READY_DEPENDENCY_FAILED` 失败，不派发物理操作。缺失订阅确认以
`EVIDENCE_READY_MISSING` 失败。评测输入仍以新的 SceneQuery 原子事实为准，
通知只用于唤醒采样。

`stop_when` 和 `ready_after` 都是显式节点属性，不复用普通控制边。
当前引用必须位于同一 fork 的不同直接入口，不能引用条件路径中可能不启动的节点、
另一个尝试、子图或后继阶段。`ready_after` 的目标必须是 await/maintain Evaluation；
就绪依赖循环拒绝。通用节点也可使用 `stop_when`，截止时尚在运行就取消并排空，
以 `NODE_DEADLINE` 失败。

`settled` 是引用节点在 Mission 调度器中完成自身执行和必要收尾的逻辑事件，
不等于最后一个物理 tick。当前只支持 `boundary: logical_completion`。
严格物理策略以 `CAPABILITY_UNAVAILABLE` 拒绝，不把结束后读取的 latest 状态
冒充结束瞬间证据。SceneQuery 尚不能普遍重建 Motion 最后物理 tick 的全部指标事实；
若将来提供严格物理边界，需要同 Run/generation 的真实终止戳、完整证据和有界排空。
涉及 Core 公共接口的改动仍需独立必要性报告与授权。

## 8. 预算、兼容性与验收证据

单图 1–1024 个节点、最多 8192 条控制边、单出口最多 1024 条边，子图定义最多 128 个。
既有有限执行预算继续生效：默认 `max_activations: 100000`、`max_depth: 32`、
`max_parallel: 32`、`timeout_s: 3600`，配置只能收紧。嵌套容器与运行时 fork 都受深度
预算约束。编译器还限制文档深度/值数量和数据流分析工作量；预算耗尽明确失败。
既有 v1 `parallel`/`coordinated_motion` 节点自身的成员预算保留原义。

v1 不会被静默改成多边语义。迁移时显式改 schema、转换控制边，并检查 evaluate
取值与 evaluation 决策之间的区别。编辑器同时支持两种文档，服务端编译验证仍是
逻辑权威；布局文件和运行快照不改变冻结的执行图。

实现证据分别位于 [v2 编译器测试](../../tests/blueprint/test_compiler_v2.py)、
[v2 调度测试](../../tests/blueprint/test_runtime_v2.py)、
[评测测试目录](../../tests/evaluation/)和[编辑器测试目录](../../editor/tests/)。
它们覆盖分支归属、恢复、AND/OR、取消排空、跨尝试隔离、类型化数据、持续评测、
逻辑截止及 YAML/画布往返；只读入口另由插件契约和实际服务访问测试验证。
这些证据与物理验收范围分开：既有真实关节 Motion 并发验收不证明全部 v2 规则
已在所有 Action、Motion、物理后端上完成验收。
