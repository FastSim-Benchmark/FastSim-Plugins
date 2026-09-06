# Mission Blueprint 配置契约

[English](blueprint.md) | [简体中文](blueprint.zh-CN.md)

`mission-blueprint/3` 是唯一可执行的 Task 表达方式。FastSim 原样冻结
`scenario.behavior.task`，Mission 负责解析、校验和调度。编译器、编辑器和运行时读取
同一份定义。物理状态仍由 FastSim 的公开场景、控制、采集和检查点服务负责。

## 平铺节点与具名出口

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
可以到达同一输入槽；并行路径不能复用一个槽。拒绝没有明确归属的汇合和控制回边。
`match: all` 的各出口要求后继区域互不相交；汇合属于某一个出口，不属于不确定的
多个条件命中组合。

- `and`：所有分支成功才成功；失败时取消其他工作并等待收尾。
- `or`：第一个成功分支获胜；取消其他工作并完成收尾后才继续。全部失败则失败。
- `all_settled`：等待所有分支结束，成功返回收尾结果；各分支成败保存在结果中。

未显式连接 join 的分叉按 AND 规则等待并收尾；需要在汇合后继续时使用显式 join。
Retry、Loop、Foreach 和 Subgraph 节点限制重复执行并隔离每次激活的状态。
`sequence.children` 仍可作为逻辑节点表达有序子流程。没有隐式重试、无限循环或递归子图。

## Action、Motion 与 Evaluation

`action` 节点的 `action` 字段保存原有 Action 配置，保留 Motion 配方和全部参数。
`motion` 节点配置 `robot` 与 `motion`；`coordinated_motion` 在一个控制 chunk 中
同步提交 2–16 个资源独立的直接 JointMotion。这些节点提供 `success`、`failure`。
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
