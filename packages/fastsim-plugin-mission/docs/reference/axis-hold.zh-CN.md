# 每次运动的轴向保持参数

[English](axis-hold.md)

`PoseMotion` 和 `JointMotion` 接受相同的可选参数 `hold_axis`。声明复用 pose
的坐标系：`world`、`robot`、`object`、`object_link`、`ee`。`axis` 是该坐标系中的
非零方向向量，由 Mission 归一化；`object`、`link` 的规则与 pose 一致。

```yaml
carry:
  kind: joints
  robot: g2
  solver_profile: left_curobo
  joints: {joint_1: 0.5}
  hold_axis:
    ee: tool
    frame: object
    object: cup
    axis: [0, 0, 1]
    tolerance_rad: 0.01
```

同一个 `hold_axis` 块也可以放在 `kind: pose` 的 `target` 旁边。若要保持 EE
自身的局部 Z 轴方向，使用 `hold_axis: {ee: tool, frame: ee, axis: [0, 0, 1]}`。这项参数
不限制 XYZ 平移，也不限制绕所保持方向的旋转。其他约束与运动终点仍然有效：
pose 终点保留声明的姿态，joint 终点保留指定关节值；冲突的终点会被判定为不可行。

Mission 从同一次规划快照中解析参考坐标系和 EE，将参考轴换算到 EE 坐标系后，
在本次调用中固定下来。cuRobo 在整条轨迹优化中保持该轴的初始方向，并对插值轨迹
再次检查。这个参考独立于目标四元数，执行期间不会跟着参考坐标系移动。每次规划结束
都会清除参数，规划失败也一样。

对于起点朝上且刚性夹持的杯子，选择杯子局部 Z 轴可以在 EE 初始朝向任意的情况下
保持杯口朝上。前提是声明的 Z 确实代表杯口轴，夹持变换保持固定。如果起点杯子已经
倾斜，这个参数保持的是初始倾斜方向，不负责自动扶正。`tolerance_rad` 默认
`0.01` 弧度（约 0.57 度），必须大于零且小于 pi。这是采样运动学约束，
不构成连续时间或实际液体不洒出的保证。

该参数要求选择 cuRobo solver profile，并使用提供每次运动 `AxisHold` API 的
cuRobo v2。不支持的后端会明确拒绝。它增加独立的轴向代价与可行性检查，碰撞检查
继续有效。原生 `StartContact`、`GoalContact`、`NormalLanding` 可以与它组合，
各自显式指定的碰撞对和容差仍按原规则生效。

UniSolver 接口中的 `PosePlanRequest`、`JointPlanRequest` 都接受
`hold_axis=ToolAxisHold(ee="tool", axis=(...), tolerance_rad=...)`，其中轴已经换算到受控
EE 坐标系。直接调用 cuRobo 时，以 tool 名称传入：

```python
from curobo.types import AxisHold

hold = {"panda_hand": AxisHold(axis=(0, 0, 1), tolerance_rad=0.01)}
result = planner.plan_pose(goal, start, hold_axis=hold)
result = planner.plan_cspace(joint_goal, start, hold_axis=hold)
```
