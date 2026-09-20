# Mission Blueprint 配置示例

`minimal-actions.yaml` 展示直接指定 `robot`、`solver_profile`、`ee` 和夹爪关节目标的 pick；参见[完整配置](../../docs/reference/actions.zh-CN.md)。

[English](README.md) | [简体中文](README.zh-CN.md)

这些文件是符合 Mission 蓝图与评测 schema 的**配置片段**，不是完整 FastSim Run，
尚未进行物理执行验证。

| 文件 | 演示的控制流 |
| --- | --- |
| `minimal-pick-and-place.yaml` | 四个 Motion 的抓取放置组合，使用内置边界接触默认值。 |
| `single-robot-parts.yaml` | 同一机器人左右两侧 Action 并行，指标驱动分支，有界恢复与重试，连续 tick 等待，以及显式图输出。 |
| `multiple-robots.yaml` | 两个机器人并行，物品位置评测，有界纠正重试，并行纠正 Action（各自提交控制），以及 attachment 和关节评分。 |
| `evaluation-only.yaml` | 等待 A 达标后，并行等待 B 与 C；不派发 Action 或 Motion。 |
| `evaluation-flow.yaml` | 独立 Evaluation 节点：等待 A 后通过两条边并行检测 B/C，AND 汇合；不生成最终评测报告。 |
| `candidate-flow.yaml` | A/B 独立候选择一，共享开门完成条件，临时放置／再次取回和最终 AND 汇总。 |
| `monitored-motion.yaml` | Action 与 Evaluation 并行，显式就绪与逻辑结束截止、AND 失败分支，以及指定指标的最终报告。 |

在 Mission 包目录运行离线检查：

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/single-robot-parts.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/multiple-robots.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/evaluation-only.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/evaluation-flow.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/monitored-motion.yaml --json
```

`rejected/pose-path.yaml` 保留旧直接 Motion 为迁移反例，校验以 `ACTION_REQUIRED` 失败。
`revolute-door.yaml` 演示 `custom` Action 中抓取完成后的门交互 Motion。省略 `secondary_ee`
即保留单手版；添加它会给同一个 QP 增加朝向自由的第二 EE 位置目标。需要提供实际场景绑定、
把手碰撞几何、全身控制授权和求解器配置，参见[门交互契约](../../docs/reference/revolute-door-motion.zh-CN.md)。
多机器人示例的并发 Action 不保证共用同步控制 chunk。

纯评测示例需要其他系统改变场景。判据为 false 时，Wait 持续等待新事实，直到达标
或有限期限耗尽。A 完成后才启动 B、C，此后不再持续监视 A。蓝图使用 schema 3，指标目录使用 schema 1；
标准 Mission 组件虽不为该图创建控制 session，仍要求其已声明的控制服务。
v1 必填 aggregate 在结束时重新读取全部声明指标，空选择集不生成整体分数或判定。

纯评测图通过独立节点和节点内的 `next` 目标表达相同流程。只读 Run 选择
`plugin://fastsim/mission-evaluation`：

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission-evaluation
    access:
      control: {}
      observe: []
      services: [event.publish, run.lifecycle, scenario.read, scene.query]
    config:
      blueprint: {control_enabled: true}
```

该组件不要求机器人绑定、控制组、求解器或控制服务；动态绑定声明允许场景别名，
但不要求提供别名。场景仍需提供指标引用的实体。省略 v2 `report` 时不在结束后再次
读取评测事实，图中已经产生的指标结果仍保存在执行记录中。

`monitored-motion.yaml` 中，监测器确认订阅已建立后才派发 Motion。
`await` 在曾经观察到目标达标时成功；Motion 逻辑结束时若仍未达标则失败。
这不表示在最后一个物理 tick 仍保持达标。可选的最终报告在整个执行结束时另读一次。
AND 失败时先取消其他分支并收尾，再走失败边；将汇合改为 `or` 后，任一分支成功就
取消其余分支，全部失败才算失败。恢复路径、致命错误和生命周期限制见
[执行契约](../../docs/design/blueprint-evaluation-control.zh-CN.md)。

配置真实实验时，把 `scenario.behavior` 和 `scenario.evaluation` 合并到包含所需场景
组件及 Mission 插件的 Run 中。机器人别名、entity、link、joint 与控制组身份必须
对照该场景解析；示意关节目标应替换为实验实际接纳的 Motion。第二个示例中的调整
不是经过碰撞验证或标定的物品交接方案。初始物品 attachment、几何、solver 和物理
能力仍需单独完成 Run 接纳与仿真验证。

墙钟执行预算与轨迹仿真时长需分别配置。
`plugins.mission.session.lease.timeout_s` 限制每个已接纳控制块的有效期，
`plugins.mission.session.heartbeat.timeout_s` 限制 session 存活；心跳不会延长
控制块的 lease。在较慢或负载较高的仿真器上，3 秒仿真轨迹可能需要超过 5 秒
墙钟时间。根据 `motion_timeout_s` 和实测耗时声明有限的 lease 预算，并保持心跳
期限生效。本次原生蓝图验收使用 30 秒 lease、2 秒心跳期限，未改变评测容差。

`stable_ticks` 大于 1，以及任意 `maintain` 节点，都需要 Mission 的公开
`observations` 服务授权。
Run 必须至少提供一个可发现且已授权的观测通道，仅将 `observations` 列为可选
服务不会创建该授权。Evaluator 仅使用该服务获取已提交 tick 的通知；指标事实仍
来自原子 `scene.query` 快照。
发生 tick 跳跃时，连续达标计数重新开始。仅靠场景 delta 订阅无法在物体保持静止
时证明连续稳定。

CLI 验证控制流与数据流结构、现有 Action/Motion 配置语法，以及声明的指标和评分
契约。输出明确列出未执行的物理检查。编译成功不等于无碰撞、资产可用、控制受支持、
执行成功或评测达标。

两个示例均在准备流程汇合后显式保存检查点，恢复节点分别允许恢复两次和一次。
[`checkpoint-recovery.yaml`](checkpoint-recovery.yaml) 是独立最小示例，
在恢复节点内部声明 `max_restores: 3`。

candidate-flow 示例使用蓝图通用的 `after` 完成依赖与 `choice` 汇合；仅候选入口声明 `feedback: true`，自行判断放行条件并在完成后反馈选路结果；普通节点完成后直接转发。指标目录的场景身份与目标值仅用于示意，真实运行前需按所需的节点判据替换。最终报告只选择两件物品的最终放置指标。
