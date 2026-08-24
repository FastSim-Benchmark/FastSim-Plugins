# 公共 API

受支持的集成方式是 installed discovery，而不是由应用直接构造对象：

- `fastsim.components`：`fastsim.mission` component index；
- `fastsim.plugins`：`fastsim.mission` factory；
- component URI：`plugin://fastsim/mission`；
- Scenario 值：`scenario.behavior.task`。

根 package `fastsim_plugin_mission` 导出 identity 常量、factory、生命周期实现和用于
契约测试的严格 behavior admission 函数。`fastsim_plugin_mission.task` 与
`fastsim_plugin_mission.runtime` 以下模块都是内部实现，不构成另一套兼容或应用 API。
