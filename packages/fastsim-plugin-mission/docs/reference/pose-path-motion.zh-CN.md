# PosePathMotion

[English](pose-path-motion.md) | [简体中文](pose-path-motion.zh-CN.md)

`kind: pose_path` 是 Blueprint 的独立 Motion：在同一个 cuRobo V2 MPC 会话里跟踪
有序工具位姿。点列表示依次经过的参考点，不表示可选的 IK 目标。现有 Action 配方
（包括 `pull_revolute`）保持原有配置结构；可在 Blueprint sequence 中将本 Motion
放在抓取与释放 Action 之间。

[圆弧示例](../../examples/blueprint/pose-path.yaml) 假设铰链位于世界坐标 `[0, 0, 1]`，
半径为 0.5 m，工具与把手保持固定相对位姿。它不是标定好的真实门目标。使用时必须
将 `robot`、`arm`、`solver_profile` 绑定到外层 Run，填入实际世界位姿，并先完成接近与抓取。

必填字段为 `kind`、`arm`、`solver_profile`、`target`，Motion 名称由外层节点提供。
`target` 沿用现有位姿目标结构，但必须使用 `trans: []`、`source: inline`、
`frame: world`，以及 1–4096 个有名称的位置/WXYZ 四元数条目。拒绝相对坐标系、
外部位姿源和采样变换链；执行期间路径冻结。

| 可选字段 | 默认值 | 含义 |
| --- | ---: | --- |
| `position_tolerance_m` | 0.005 | 实测工具位置容差 |
| `orientation_tolerance_rad` | 0.05 | 实测四元数最短转角容差，最大为 pi |
| `terminal_joint_velocity_tolerance` | 0.01 | 授权机械臂各关节的绝对速度容差，单位为 SI 单位/秒 |
| `max_steps` | 1000 | 最大捕获/求解迭代次数，允许 1–100000 |

容差必须有限且为正。每次迭代都要求实测关节位置、速度、更新的状态 revision，以及同一
世界坐标系下的 FK。中间参考点在位置和姿态误差均满足容差后推进；末点还要求关节速度
收敛。相邻相同参考点可由一次观测确认；不能跳过未到达的参考点。预测指令和 cuRobo 的
`success` 标志本身均不构成 Motion 成功。

每次 V2 求解返回 4 条指令的短执行窗口。Mission 在前面补入捕获的关节状态，保留返回的
时间步长，校验短路径，并通过现有的一次性规划 seal 提交。中间 chunk 在
`ALL_FRAMES_APPLIED` 时结束，不要求每个途经点都等待控制器收敛。下一次求解使用新的
状态捕获。这是有界的顺序控制；捕获、重验证和调度可能在窗口间引入间隔，因此不承诺
固定实时控制频率或完全连续的速度。

整段 Motion 共用 `motion_timeout_s`，求解同时消耗步数预算。不可行指令、坐标系/
后端/路径/策略变化、过期状态、锁定关节变化、不支持的几何或控制权拒绝都会明确失败。
取消时等待已提交控制结束并关闭路径的 MPC 会话。`mission.pose_path.progress` 事件
记录当前点索引、点数、迭代数和最终收敛状态；仅在实测终点收敛后发布普通 Motion 完成事件。

首版要求 cuRobo profile、单个工具和固定规划底座。沿用既有模型对齐、世界捕获和控制
频率校验。V2 使用 L-BFGS（`mpc_use_mppi: false`、`mpc_use_lbfgs: true`），拒绝
V1 MPPI 选择和自定义 V1 重试次数。`interpolation_dt` 对应 MPC 指令时间步长，插值
步数固定为 4。现有 cuRobo attachment 对 MPC 的限制继续生效。本 Motion 不引入
接触碰撞排除、力控、移动坐标系重规划、门角监测，也不保证参考点之间严格沿圆弧运动。
开门是否成功应由 Action/Blueprint 的评价逻辑判断。

实现包含无仿真器契约测试，以及验证指令窗口、目标切换和碰撞世界更新的真实 CUDA V2
测试。实际拉门和端到端延迟仍需在目标机器人与场景中验收。
