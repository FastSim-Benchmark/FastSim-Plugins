# 物理关节姿态保持

[English](joint-holds.md)

`fastsim_plugin_mission.task.unisolver.arm` 导出 `JointHoldLayout` 和
`ArmJointHoldLayoutProvider`。布局区分规划活动关节、物理上保持姿态的关节、
数值模型保留的保持关节。数值保持集合必须属于物理保持集合，活动集合不能与保持集合重叠。
`project(positions)` 要求完整、无重复、有限的 SI 位置值，并返回按名称排序的数值模型投影。
即使数值树裁剪了某个关节，缺少它的物理状态也会被拒绝。

```python
from fastsim_plugin_mission.task.unisolver.arm import JointHoldLayout

layout = JointHoldLayout(
    active_joint_names=("shoulder",),
    held_joint_names=("slider", "follower"),
    modeled_hold_names=("follower",),
)
modeled = layout.project((("slider", -0.019), ("follower", 0.4)))
assert modeled == (("follower", 0.4),)
```

现有 `locked_joint_positions` / `apply_locked_joint_positions` 协议现在传递完整的物理保持状态。
cuRobo 在内部投影，数值锁定和模型描述仍独立保存；任何物理保持状态变化（包括已裁剪关节）
都会使规划上下文失效。数值更新失败时不发布新的物理状态证据。
Lula 提供相同布局接口，其物理保持集合与数值保持集合一致。

机器人/配置编译器在裁剪数值锁定之前，将声明的独立保持关节保存到生成的 cuRobo
`physical_hold_positions` 字段。对于三层资产，该字段由编译器管理；任务作者仍使用
profile 的 `lock_joints`。实现不写死机器人名称、关节数量、驱动比例或夹爪类型。
切换 profile 后重置物理状态证据，下一次规划采集绑定实际值。Mission 从同一规划租约
读取位置、速度和单位，检查闭环覆盖，并在执行交接前复核保持关节是否发生漂移。
物理驱动和约束保持原有行为。

适用流程是夹爪稳定、采集并规划手臂、操作夹爪、下次手臂运动前重新采集。
mimic 运动学仍由对应后端负责；树形求解器仍拒绝独立优化闭环坐标。
简化模型仍须提供有效碰撞几何或合适的保守表示，本接口不保证其几何正确性。
软体形变及手臂与夹爪同时运动需要相应模型支持。
