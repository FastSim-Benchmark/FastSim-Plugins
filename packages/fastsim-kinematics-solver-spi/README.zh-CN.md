# FastSim 运动学求解器 SPI

[English](README.md) | [简体中文](README.zh-CN.md)

这个轻量包定义 FastSim 可选 `kinematics.solve@1` 服务所使用的数据类型和 Provider 接口。它不依赖
求解器、仿真器、网络组件或 FastSim Runtime。

Provider 开发者实现 `KinematicsSolverFactory`，并通过 `fastsim.kinematics_solvers` entry-point
发布工厂。应用在创建 Solver 时传入一次不可变的 `KinematicsModel`，之后使用不可变的 `IKRequest`
调用 FK/IK。无解、超时、取消或不支持的碰撞模式会返回结构化 `IKSolveResponse`，不会伪装成 Provider
崩溃。

直接使用 Python 的用户可以把 `CancellationFlag` 传入 `solve()`，再从其他线程调用
`flag.cancel()`。框架集成也可以传入任何实现 `SolveCancellation.is_cancelled()` 的对象。

碰撞能力必须如实声明。Provider 只可在 `KinematicsSolverDescriptor.collision_modes` 中列出真正实现
的模式，绝不能接受 `world`、`self` 或 `self_and_world` 后偷偷按无碰撞 IK 求解。

首个官方实现是 `fastsim-kinematics-solver-portable`。
