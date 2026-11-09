# 相对位姿指标

`position_error`、`orientation_error` 可选指定 `parent_entity_id` 和
`parent_link_id`。省略父实体时保持世界坐标含义；指定后目标表示子实体在父坐标中
的位置（米）或 XYZW 四元数，指标类型、容差与报告语义保持不变。

```yaml
scenario:
  evaluation:
    schema: mission-evaluation/2
    metrics:
      socket_position:
        kind: position_error
        entity_id: objects.plug
        parent_entity_id: objects.phone
        target: [0, -0.082, 0]
        tolerance: 0.0015
      socket_orientation:
        kind: orientation_error
        entity_id: objects.plug
        parent_entity_id: objects.phone
        target: [-0.5, -0.5, 0.5, 0.5]
        tolerance: 0.020
```

只读评测器从同一不可变场景快照和证据标记读取两端，复用 UniSolver 的后端无关刚体
变换，不发送控制、不修改位姿。目录必须包含父实体及其可选连杆；证据缺失、无效或
坐标系错误不能通过。拒绝自身作为父实体，以及没有父实体的父连杆声明。

这些指标可用于 Blueprint 的 `evaluation` 节点（如 `check`、`await`）或结束报告。
若需以指标拒绝任务成功，在 `report.aggregate.require_pass` 中选择指标，并启用
`plugins.mission.config.blueprint.require_evaluation_pass: true`。运动成功本身不
代表插接或保持成功。该扩展仍需完整原生物理任务验证，不代表已发布或部署验收。
