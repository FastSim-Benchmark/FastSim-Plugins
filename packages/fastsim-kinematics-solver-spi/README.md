# FastSim Kinematics Solver SPI

[English](README.md) | [简体中文](README.zh-CN.md)

This small package defines the values and provider interface used by FastSim's
optional `kinematics.solve@1` service. It contains no solver, simulator, network,
or FastSim runtime dependency.

Provider authors implement `KinematicsSolverFactory` and publish the factory in
the `fastsim.kinematics_solvers` entry-point group. Applications pass an immutable
`KinematicsModel` once when creating a solver, then use immutable `IKRequest`
values for FK and IK. Expected outcomes such as no solution, timeout, cancellation,
or an unsupported collision mode are represented by `IKSolveResponse`; they are
not provider crashes.

Direct Python callers can pass `CancellationFlag` to `solve()` and call
`flag.cancel()` from another thread. Framework integrations may provide any object
that implements the small `SolveCancellation.is_cancelled()` protocol.

Collision behavior is intentionally explicit. A provider must list its exact
`collision_modes` in `KinematicsSolverDescriptor`. It must never accept `world`,
`self`, or `self_and_world` and silently solve without those checks.

The first official implementation is `fastsim-kinematics-solver-portable`.
