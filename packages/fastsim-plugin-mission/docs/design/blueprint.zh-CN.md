# Mission Blueprint 配置契约

[English](blueprint.md) | [简体中文](blueprint.zh-CN.md)

`mission-blueprint/3` 是唯一可执行的 Task 表达方式。FastSim 原样冻结
`scenario.behavior.task`，Mission 负责解析、校验和调度。编译器、编辑器和运行时读取
同一份定义。物理状态仍由 FastSim 的公开场景、控制、采集和检查点服务负责。

## 平铺节点与具名出口

`simulation_wait` 根据已提交的仿真时间等待，不发送控制命令：

```yaml
brew:
  kind: simulation_wait
  duration_simulation_seconds: 30
  timeout_s: 600
  next:
    success: [press_stop]
```

时长必须为正且不超过 86400 仿真秒。必须显式提供正数墙钟超时 `timeout_s`，
其上限仍受任务超时约束。节点在调度时记录起始仿真时间，在第一份达到指定时长的
新发布状态上完成。物理仿真暂停不累计时间；发布间隔可能推迟完成。证据来自公开的
`scene.query` 和 `observations`；运行或 generation 变化、证据回退会导致失败。
完成、失败、超时和取消都会关闭订阅，无需配置评估指标。结果记录起止及累计仿真
时间、generation 和发布序号。调度器暂停仅阻止新节点，不会暂停物理仿真或已开始的
等待。串行动作稳定检查支持插入等待；文件检查点恢复默认仍要求纯 Action 链。
显式启用 `checkpoint.allow_simulation_wait: true` 后，只接纳编译器证明的静态
Action/等待单链，边界仍只能在 Action 前。恢复跳过前缀等待，后缀保留原时长和
超时；等待不改变 Action、Motion 和载荷前缀计数。动态状态、分支、循环、并发
及子图仍拒绝，原 Plan/backend/world 身份校验不变。后缀回放不能作为全流程成功。

节点直接以 ID 放在 `task` 下。`schema`、`name`、`entry`、`inputs`、`outputs`、
`limits`、`subgraphs` 是保留的元数据键，不能用作节点 ID。节点 ID 遵循
`[A-Za-z_][A-Za-z0-9_-]{0,127}`。子图同样平铺，以 `entry` 指定局部入口。

每个节点通过 `next` 声明后继，出口对应非空目标列表。一个出口被激活时，所有目标
同时分发；只有一个目标就是顺序衔接。没有后继时，当前路径以当前结果结束。
允许 `next: {}`，拒绝空目标列表、重复目标、未声明的出口和不存在的目标。
不再支持 `nodes` 包装层、`edges` 表、`on_success` 或 `on_failure`。

```yaml
schema: mission-blueprint/3
name: route-and-join
entry: route
inputs:
  available: {type: boolean, default: true}
route:
  kind: switch
  match: first
  cases:
    - port: ready
      when: {input: available}
  default: unavailable
  next:
    ready: [left, right]
    unavailable: [failed]
left:
  kind: success
  next:
    success: [{node: joined, input: left}]
right:
  kind: success
  next:
    success: [{node: joined, input: right}]
joined:
  kind: join
  mode: and
  fork: {node: route, port: ready}
  inputs: [left, right]
  next:
    success: [done]
    failure: [failed]
done:
  kind: success
failed:
  kind: fail
  code: UNAVAILABLE
  message: Required resources are unavailable
```

`done`、`failed` 只是节点 ID。`kind: success` 产生成功结果，`kind: fail` 返回错误码
与可选错误说明。它们既可以结束当前分支，也可以通过自己的 `next` 继续。
整个 Run 只由根 Mission 在所有工作及收尾完成后结束。

## 条件、并行与汇合

`switch.cases` 是有序的 `{port, when}` 列表。条件使用布尔常量或类型化引用：
`{input: name}`、`{from: {node: id, output: passed}}`。`match: first` 选择第一个
命中的条件，`match: all` 激活所有命中的出口，全部未命中时才走 `default`。
出口名称可以自定义，但条件出口、默认出口互不重复，且不能占用 `success`、`failure`。
条件求值错误走 `failure`。复杂分发通过逻辑节点组合，Action 内保留物理动作配方。

同一出口的多个目标形成分叉。`join` 显式声明所属的分叉节点、出口和输入槽；各分支
尾部通过 `{node: join_id, input: slot}` 到达汇合。恢复路径仍属于原分支，互斥路径
可以到达同一输入槽；并行路径不能复用一个槽。拒绝没有明确归属的汇合。
`match: all` 的各出口要求后继区域互不相交；汇合属于某一个出口，不属于不确定的
多个条件命中组合。

- `and`：所有分支成功才成功；失败时取消其他工作并等待收尾。
- `or`：第一个成功分支获胜；取消其他工作并完成收尾后才继续。全部失败则失败。
- `all_settled`：等待所有分支结束，成功返回收尾结果；各分支成败保存在结果中。

未显式连接 join 的分叉按 AND 规则等待并收尾；需要在汇合后继续时使用显式 join。
Foreach 与 Subgraph 隔离每次激活的状态；`sequence.children` 表达有序子流程。
重复执行通过显式回边表示；递归子图仍拒绝。

## 完成依赖与候选择一

这些能力属于蓝图，与节点业务实现无关。节点自行决定何时成功放行，蓝图只处理生命周期
事件。所有转发仍写在节点自己的 `next` 中，不增加独立 edge 声明；已有 AND／OR 配置的
语义保持不变。

只在需要额外完成条件的节点上增加 `after: [microwave]`。节点必须同时收到流程转发、
并等到列表中的所有节点成功，才开始执行。完成事实会被记住，可供任意多个依赖者复用，
包括更深层的并行分支，不会被消费。等待不占物理资源锁或派发名额。依赖节点失败或取消时，
当前节点以 `AFTER_DEPENDENCY_FAILED` 失败，不启动自身工作；带 `after` 的 `success`
控制节点因此也提供 `failure` 出口。这是历史完成事实，不是持续状态判据，也不允许读取
并行兄弟尚未汇合的输出。

依赖源必须是同一容器内的前置控制祖先，或当前／外层分叉中非竞争兄弟分支的无条件入口。
拒绝可选后继、竞争候选之间的依赖；同时拒绝控制与依赖构成的环、跨容器引用、跨轮次依赖
以及跨 checkpoint restore 的完成引用。子图调用、循环轮次和分叉激活不会复用旧的选路或
完成状态。

普通节点（包括 Action 和评分节点）完成自身工作后直接沿 `next` 转发，不增加选路判断。
原有成功／失败语义仍然有效：评分节点可以在分数低时正常完成，而执行失败的 Action
仍走失败路径。

只有负责确认候选的节点声明 `feedback: true`。反馈节点自行实现放行条件，在**成功完成后**
向前反馈“此路成立”；蓝图不解释节点内部业务。反馈节点必须是 `mode: choice` 汇合所属
分叉的候选入口，反馈目标由归属关系推导，不需要配置额外目标或事件。choice 分叉的所有
候选入口都必须是反馈节点；其他地方省略 `feedback`（或设为 false），节点完成后直接转发。

第一份成功反馈锁定对应分支，取消并收尾其他候选后才允许选中入口继续转发。选中分支随后
运行到汇合点；途中失败仍然是失败，不自动换路。反馈节点失败时关闭该候选，不确认选路；
所有候选都失败时，choice 失败。与 `or` 等整路分支完成不同，choice 在反馈入口完成时
就完成选路。反馈入口不能通过 failure 或 switch 出口绕过选择，也不能从分叉跳过反馈
入口直接连到 choice 汇合。

启动节点不会触发选路。并发反馈由调度器串行接纳，保证只放行一路；`choice.selected`
记录选路决定，`fork.decided` 另行记录最终分支结果。

例如，相关节点上的配置增量为：

```yaml
# 完整字段与节点见 candidate-flow.yaml。
pick_a:
  # ...
  next:
    success: [direct_a, temporary_a]
direct_a:
  # 入口节点自行实现放行条件。
  feedback: true
  after: [microwave]
  next:
    success: [{node: selected_a, input: direct}]
temporary_a:
  # 此入口确认临时放置候选。
  feedback: true
  next:
    success: [temporary_place_a]
repick_a:
  # 临时放置完成后由前置节点转发到这里。
  after: [microwave]
  next:
    success: [{node: selected_a, input: temporary}]
selected_a:
  kind: join
  mode: choice
  fork: {node: pick_a, port: success}
  inputs: [direct, temporary]
  next:
    success: [place_a]
```

[完整的双物品示例](../../examples/blueprint/candidate-flow.yaml)同时启动两个开门检测，
冰箱入口成功后展开 A／B，两件物品独立选路，直放和临放路径共享微波炉完成事实，最后
等待两件物品都完成放置再结束。示例指标目录需要按实际场景适配，不是已标定的物理检测器
或动作规划。

## Action、Motion 与 Evaluation

`action` 字段只填写标准动作的 `type` 和核心目标；机器人、求解配置和夹爪关节目标直接在 Action 中声明。详见[最简 Action 配置](../reference/actions.zh-CN.md)。
物理执行必须遵守 **Mission → Action → Motion**：只有 `action` 节点可以发起物理执行，
标准 Action 自动展开为 Motion；显式 Motion 列表只允许放在 `type: custom` 的 `action.motions` 内。
直接 `motion` 和 `coordinated_motion` 节点在编译时以 `ACTION_REQUIRED` 拒绝，
sequence、foreach 和子图内同样如此。编辑器的物理执行入口只提供 Action。
已有直接 Motion 配置必须显式改写，不自动包装 Action，也不把并行执行解释为同步提交。
`revolute` 使用现有 `revolute_door` Motion 及全身 QP profile；双手辅助等复杂设置使用 custom。`pose_path` 已删除。
Action 节点提供 `success`、`failure`。
并行分发仍受资源锁约束，共用物理关节、求解器或效果对象的工作会串行执行。

Evaluation 引用独立的 `scenario.evaluation` 指标目录。`measure` 读取有效测量，
即使 pass 为 false 也返回测量成功；`check` 做单次通过判断；`await` 等待连续达标；
`maintain` 持续监视至截止时间或显式停止关系。缺失或无效证据返回错误。
`ready_after` 等待监测订阅就绪，`stop_when` 绑定同级节点的逻辑完成，不推断物理 tick。
最终评测报告与执行成功分别判断。

输入、导出值及标量参数绑定均有类型检查。分支不能读取并行兄弟尚未完成的部分输出。
编译器检查可达性、归属、数据可用性、生命周期依赖和预算；运行时执行超时、激活与
深度上限、资源锁、暂停/单步/取消和收尾。无法确认物理工作已结束时，禁止继续分发，
包括失败恢复动作。

## 回边与显式检查点恢复

节点的出口可以指向自己或前面的节点；每次进入都会创建新调用和新的生命周期状态。
删除 `retry`、`loop` 类型。循环必须只有一个入口，所有回边都经过该入口；回边不能
跨容器或并行分支，必须等待所属分叉收尾后再回到分叉入口，不能直接回到 join。
生命周期依赖不能跨轮次。`limits.max_activations` 与 `limits.timeout_s` 限制整个执行，
回边和 checkpoint 恢复都不会重置它们。

`checkpoint` 节点通过 `operation: save` 或 `operation: restore` 声明操作，使用同一图内
匹配的 `checkpoint` 名称。通往恢复节点的所有路径都必须成功保存过该检查点。每个名称
只允许一个保存节点；再次进入保存节点返回 `CHECKPOINT_EXISTS`，不会覆盖原检查点。

只有**恢复节点**声明 `max_restores`，取值为 1 到 100000 的整数。计数属于当前执行中的
这个节点，跨多次进入累计，失败的恢复调用也计入。恢复成功走该节点自己的 `next.success`，
失败走 `next.failure`；额度用尽直接选择 `exhausted`，不再调用物理恢复。未连接的
`exhausted` 出口以失败结束。因此 `max_restores: 3` 允许首次 Action 加上恢复后的
最多 3 次执行。不同恢复节点各自拥有独立额度。

```yaml
schema: mission-blueprint/3
name: explicit-recovery
entry: save
save:
  kind: checkpoint
  operation: save
  checkpoint: before_move
  next:
    success:
    - move
move:
  kind: action
  action:
    type: move_to_joint_state
    joints:
      joint1: 0.25
    robot: robot_a
  next:
    success:
    - done
    failure:
    - restore
restore:
  kind: checkpoint
  operation: restore
  checkpoint: before_move
  max_restores: 3
  next:
    success:
    - move
    failure:
    - failed
    exhausted:
    - failed
done:
  kind: success
failed:
  kind: fail
  code: RECOVERY_FAILED
```

恢复通过 FastSim 公开 checkpoint 服务回退物理状态，并恢复保存时的图输出绑定、
附着物选择和发射器使用记录。保存之后产生的输出被丢弃，保存的测量保留原有历史证据。
当前流程位置、输入、遍历局部变量、调用日志、恢复额度和执行期限均不回滚；它不会保存或
重建任意运行中分支的续执行位置。

检查点节点必须位于并行分支外，包括并行分支内的容器、子图调用和 `match: all` 的并发
出口；先汇合，再保存或恢复。Mission 关闭旧控制、client、solver 会话，使规划、几何、
导航缓存失效，重新打开控制并将后续评测绑定到恢复后的 generation。收尾状态未知或
恢复中断会停止后续派发。公开 checkpoint 契约之外的外部副作用不由这些节点回滚。

Mission 清单把 checkpoint 声明为可选公开服务，使用这些节点的图在准备阶段必须获得
兼容服务；纯评测插件拒绝这些节点。内存检查点仅在本次执行中有效，不需要配置
`plugins.mission.config.checkpoint`，与下面受限的文件保存、启动恢复是不同功能。

## 迁移与检查点

所有配置入口拒绝原 Action 列表、Blueprint 1/2 和旧后继字段。
`tools/migrate_blueprint.py SOURCE DESTINATION` 是显式离线转换工具，不参与运行时
解析，也不会覆盖已有目标文件。转换后审阅连线并重建 FastSim Plan 和物理检查点。
布局与执行记录仍保存在独立文件中。

`plugins.mission.config.checkpoint.before_node` 指向 Action 节点。只有编译器证明
整个图为固定 Action 的单条 success 路径，且没有输入、导出、动态绑定、生命周期依赖
或子图时，才支持检查点恢复。恢复身份必须匹配公开的初始恢复事件；已完成前缀用于
重建 cuRobo 附着选择及执行计数。一般并行/条件图需要额外的流程快照，目前明确拒绝，
不会把跳过节点当成恢复流程状态。

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/single-robot-parts.yaml --json
```

离线校验不证明资产有效、物理可达、碰撞安全或真实仿真成功。已有
[原生验收记录](blueprint-native-acceptance.zh-CN.md) 对应当时实际测试的版本与场景，
不能作为新配置的端到端物理验收。
