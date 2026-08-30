# 系统边界

FastSim 持有组件解析、Scenario 锁定、binding/service grant、planning capture、
control authority、backend execution、插件任务所有权、故障传播与生命周期监督。

FastSim Mission 持有严格的 `behavior.task` admission、Action/Motion recipe 顺序、
直接 joint target 构造、直接 embedded-base navigation target 构造、带 profile 的 pose/joint
规划、attachment-tail intent 与 Mission 专属诊断。物理 scene command 与 control authority
仍由 FastSim 持有；Mission 只能通过 scoped grant 使用。

```text
FastSim ExecutionPlan
        |
        v
PluginBinding + public PluginServices
        |
        v
MissionPlugin -> locked Scenario + 中心 captured facts -> scoped command/control services
```

边界由 V2 manifest 与公共 SPI 强制执行。Mission 不取得 Core composition object、
backend handle、无限制 scene state 或未编译资源。`CollisionWorld` 与
`RobotAttachmentState` 始终是中心规划事实；cuRobo 只接收派生且经 attest 的表示，不会
成为 attachment authority。缺少的公共能力会在 admission 阶段
被拒绝。权威细节见 [FastSim Mission 公共接口](fastsim-plugin.md)。
