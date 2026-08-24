# 系统边界

FastSim 持有组件解析、Scenario 锁定、binding/service grant、planning capture、
control authority、backend execution、插件任务所有权、故障传播与生命周期监督。

FastSim Mission 持有严格的 `behavior.task` admission、Action/Motion recipe 顺序、
直接 joint target 构造、直接 embedded-base navigation target 构造与 Mission 专属诊断。

```text
FastSim ExecutionPlan
        |
        v
PluginBinding + public PluginServices
        |
        v
MissionPlugin -> locked Scenario state -> ScopedControlSession.observe/submit
```

边界由 V2 manifest 与公共 SPI 强制执行。Mission 不取得 Core composition object、
backend handle、无限制 scene state 或未编译资源。缺少的公共能力会在 admission 阶段
被拒绝。权威细节见 [FastSim Mission 公共接口](fastsim-plugin.md)。
