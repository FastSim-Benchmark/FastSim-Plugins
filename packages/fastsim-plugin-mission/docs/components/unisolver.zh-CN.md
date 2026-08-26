# UniSolver

UniSolver 是嵌入 Task 产品、与仿真器无关的求解器子系统。内置 backend 包括
用于手臂求解的 cuRobo，以及用于 SE(2) Hybrid A* 全局导航的
`fastsim_navigation`。capability 和 registry 为后续求解器保留内部扩展边界。

FastSim 部署调用方只使用 `scenario.ScenarioPlugin`，不会独立构造
UniSolver。内部一次 Task 执行持有一个 `UniSolverSession`，session 持有其
backend instance 直到 Task 进入终态。本仓库记录子系统契约是为了服务内部
backend 实现者与维护者，而不是提供面向应用的 composition root 或独立受支持
扩展 API。

详细内部契约见 [UniSolver 接口](../interfaces/unisolver.zh-CN.md)，导航路径
规划契约见 [navigation 接口](../interfaces/navigation.zh-CN.md)。文档定义了：

- 内嵌 package 布局以及内部多 backend 发现方式；
- typed pose、joint state、world、手臂求解、导航和 MPC 数据；
- 显式 `build/rebuild/update_*` 生命周期；
- collision policy 和 robot-root 转换；
- Task/Plugin 推入的导航 context 与上游 Geometry projection；以及
- 上下游责任、错误、版本和验收要求。

已经实现的分层碰撞模型、只更新 pose 的 object/link 接口，以及 cuRobo
机器人原点转换见 [collision-world 接口](../interfaces/collision-world.zh-CN.md)。
`CollisionWorld` 和 `RobotRootState` 是唯一的环境与机器人根输入；原有扁平
scene API 已删除。

求解器只在收到明确的 `build`、`rebuild`、`update_*` 或 collision
mutation 操作后改变持久状态。solve 与 MPC step 不读取仿真场景，也不隐式更新
world。

## Task 持有的 session 边界

`UniSolverSession` 只接受 Task 推入的、冻结且带 revision 的 value，不接收
Simulator port、callback、USD handle 或 scene query object。arm 规划前，Task
原子应用一个包含 collision world、robot-root observation 和 attachment
observation 的 `ArmPlanningContext`，然后才调用 `plan_to_pose` 或
`plan_to_joints`。

session 生命周期为 `created -> prepared -> closed`。`create` 创建 backend 并
校验契约；`prepare` 构建 navigation backend；`close` 按配置逆序释放全部所持有
backend，并且幂等。预期 backend 失败和边界异常统一转成
`SolverSessionError`。

cuRobo 当前只接受空 attachment state，也不声明
`world.attachment_control`；非空 attachment context 会明确失败。Task 集成的
navigation 执行同样暂缓，直到命令链路能保留 `NavigationPath` 语义，而不是把
base pose 伪装成关节。

## 导航 backend

普通安装或 editable 安装 Mission 及原生导航求解器：

```bash
python -m pip install 'fastsim-plugin-mission[navigation]==0.1.8'
python -m pip install -e '.[navigation]'
```

registry id 为 `fastsim_navigation`，声明 `navigation.path_planning` 能力。
[navigation 接口](../interfaces/navigation.zh-CN.md)提供完整的 Result-based 示例。

## 真实 cuRobo 冒烟测试

在仓库根目录安装当前项目后，可以用资产中的 Franka 配置从仓库外部调用
registry，验证 FK、IK、MotionGen 和末端 FK 回算：

```bash
python -m pip install -e . --no-deps
cd /tmp
python /path/to/repository/examples/real_user_smoke.py
```

脚本逐阶段输出 JSON；IK 或规划失败、轨迹起点不一致、末端位置误差超过 1 mm
时会以非零状态退出。机器人配置也可通过 `--robot-config` 覆盖。
使用 `--root-x 10` 可以通过非单位机器人根位姿验证 world 到 cuRobo 原点的
转换。
