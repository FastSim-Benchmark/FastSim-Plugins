# cuRobo V2 MPC 调研

[English](curobo-v2-mpc.md) | [简体中文](curobo-v2-mpc.zh-CN.md)

调研日期：2026-09-05。核对了官方提交 `8e734f3ced1df898990bcd92de40abce475907db`
与本地已安装 fork 提交 `11573bfed07513c540cd1b90386333436951ea0d`。
安装版本显示为 `nvidia-curobo 0.0.post1.dev1`，因此提交号更能准确标识版本。
V2 的公开 API 有较大变化；本次使用 `curobo.model_predictive_control`，不用已删除的
`curobo.wrap` API。

| 能力 | V2 的支持及边界 | 本次 Mission 接入 |
| --- | --- | --- |
| 末端位姿目标 | 在线更新位置/姿态，可用 IK 辅助生成关节目标 | 单工具、冻结的世界位姿有序点列 |
| 关节目标 | `update_goal_state`，可独立开关跟踪代价 | `pose_path` 不暴露此功能 |
| 多工具/批处理 | 工具目标、`max_batch_size`、`multi_env`、候选目标集 | 本次未接入或验证物理效果 |
| 热启动 | 复用上次解并移动内部控制缓冲 | 每段 Motion 保留一个 MPC 会话 |
| 执行输出 | 下一条指令、短指令窗口，以及额外预测状态/控制数据 | 提交返回的 4 条指令，再重新捕获状态 |

依据：[固定版本 MPC 源码](https://github.com/NVlabs/curobo/blob/8e734f3ced1df898990bcd92de40abce475907db/curobo/_src/solver/solver_mpc.py)、
[配置工厂](https://github.com/NVlabs/curobo/blob/8e734f3ced1df898990bcd92de40abce475907db/curobo/_src/solver/solver_mpc_cfg.py)。

库的 scene/mapping 路径支持动态碰撞场景与实时深度/ESDF 更新，但应用必须提供及时的
几何和标定观测；它不会自动估计铰链，也不会自动追踪抓取是否有效。可参阅官方
[反应式控制教程](https://nvlabs.github.io/curobo/latest/getting-started/reactive_control.html) 与
[实时建图 MPC 示例](https://nvlabs.github.io/curobo/latest/reference/live_volumetric_mapping_mpc.html)。

默认 MPC 使用三次 B 样条和 L-BFGS，关节状态代价包含速度、加速度、jerk。
核对的优化器配置中 torque-limit 权重为零，metrics 配置另行定义。因此不能把整个库的
“动力学感知规划”描述直接解释为默认 MPC 提供力矩控制或门接触约束。
依据：[优化器配置](https://github.com/NVlabs/curobo/blob/8e734f3ced1df898990bcd92de40abce475907db/curobo/content/configs/task/mpc/lbfgs_mpc.yml)。

本次核对的公开 MPC 接口没有现成的铰链约束、抓取滑脱估计器、阻抗/力控制器、摩擦接触
模型或开门成功条件。路径采样和基于实测的任务评价仍由应用负责。途经点容差也不能
约束点间的连续路径。`GoalToolPose` 有 horizon 维度，但本次不将它宣称为已经验收的
任意带时间索引目标轨迹；当前实现使用明确的逐点在线更新。

实际接入时需要注意：

- 本地包顶层不导出 `ModelPredictiveControl`，应从公开子模块
  `curobo.model_predictive_control` 导入。
- `setup` 要求 `[batch, dof]` 状态，本地默认状态是一维的。
- `interpolation_steps` 必须为 4；`optimization_dt` 决定指令时间步长。
- `optimize_next_action` 可能先消耗缓冲中的指令；`optimize_action_sequence` 每次重新求解。
- 本地结果将可行性写入 `success`，`feasible` 字段为空。预测位姿误差和这个标志都不能
  证明实测状态已收敛。
- 库提供失败减速轨迹，但不能将其视为经过物理认证的停止或保证成功的任务恢复。

可复现的有界[求解器探测脚本](../../examples/curobo_v2_mpc_probe.py)：

```bash
conda run -n isaac6 python examples/curobo_v2_mpc_probe.py
```

RTX 5090 上，空场景 Franka 向 Y 方向偏移 0.10 m，进行 20 次理想反馈迭代：返回
`[1, 4, 7]` 指令窗口、0.02 s 时间步长，两次运行的热启动求解中位数约 10–11 ms，最终位置误差
约 0.0348 m。虽然 `success` 为真，仍未达到 5 mm 容差。该耗时不含初始化、感知、
场景捕获、控制提交和仿真动力学，不能换算成插件的端到端控制频率。探测以指令作为
理想状态反馈，不构成真实机器人或拉门验收。

另一个真实 CUDA 集成测试让新 Motion 执行器依次跟踪 Y 方向偏移 0.02 m 和 0.04 m
的目标。在理想指令回放下，它在 200 步预算内完成两个参考点，并满足配置的 5 mm、
0.05 rad 和 0.01 关节速度容差。测试也验证了同一会话切换目标和更新原生碰撞世界。
这证明了求解器执行流程，尚不能证明物理接触跟踪效果或端到端控制频率。

[新 Motion 契约](pose-path-motion.zh-CN.md) 记录了实际接入范围。本工作区的物理验证
还受后端元数据不匹配影响：FastSim 冻结 Isaac Lab `0.10.18`，有本地改动的后端仍为
`0.10.17`。Python 包版本与各自源码一致、`pip check` 成功，也不能消除这一运行时不匹配。
