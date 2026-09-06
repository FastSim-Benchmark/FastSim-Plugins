# Blueprint 评测与执行

[English](blueprint-evaluation-control.md) | [简体中文](blueprint-evaluation-control.zh-CN.md)

当前执行格式为 `mission-blueprint/3`，节点、具名出口、并行汇合和生命周期的
权威说明见[Blueprint 配置契约](blueprint.zh-CN.md)。旧 Action 列表和 Blueprint 1/2
均在入口拒绝，评测目录的版本仍独立管理。

`scenario.evaluation` 独立声明指标，`scenario.behavior.task` 中的 `evaluation`
节点选择指标和 `measure`、`check`、`await`、`maintain` 模式。`measure` 中未达标
是测量值，`check` 中未达标是执行失败。Await 必须有界超时或停止关系；Maintain
要求持续 tick 证据，覆盖缺失即失败。指标不会因为出现在目录中就自动采样。
显式最终报告在执行结束时选择自己的指标与聚合通过规则。

`ready_after` 等待同一激活域中的监测订阅就绪。
`stop_when: {node: peer, event: settled, boundary: logical_completion}`
在同级节点逻辑结束时停止监测，不支持严格物理 tick 边界。这些关系独立于普通
success 连线和汇合。取消必须先收尾订阅和物理操作，再释放资源或继续 OR 汇合。

[示例](../../examples/blueprint/README.zh-CN.md)覆盖独立评测、运动监视、恢复和
显式汇合。原生验收的历史证据只对应记录中的版本与具体场景。
