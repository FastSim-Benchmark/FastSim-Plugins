# Blueprint 首节点调试配置增量

[English](blueprint-debug-start.md) | [简体中文](blueprint-debug-start.zh-CN.md)

状态：待授权的公开配置增量；尚未修改配置 schema 或执行实现。checkpoint 仍暂缓。

## 当前问题与现有接口

Mission 在发布 `mission.blueprint.control` 后立即调用 `BlueprintRuntime.run()`。
浏览器收到事件并连接需要时间，短蓝图可能已经完成，因此当前暂停和断点接口无法
保证在首个节点前接入。现有命令协议能够暂停处于 ready 状态的派发器；缺少的是
作者可以在 Run 配置中声明的初始暂停选项。

结束后的查看可以使用浏览器文件选择器打开既有 `execution.json`，无需新增 HTTP
端点。该只读界面沿用现有 `mission-execution/1` 产物，核对原始字节、值摘要与
可选发布事件；历史状态不提供运行控制。文件总上限独立设为 128 MiB，超限明确拒绝，
不能将 runtime 的 64 MiB values 预算误称为整个产物的上限。这项前端工作不改变
公开运行协议或配置，可以在现有图形编辑器授权范围内继续。

## 所需的最小公开配置

```yaml
plugins:
  mission:
    config:
      blueprint:
        control_enabled: true
        start_paused: true
```

新增 `plugins.mission.config.blueprint.start_paused`，严格布尔类型，默认 `false`。
当它为 `true` 而 `control_enabled` 为 `false` 时，接纳阶段明确拒绝。
已有配置保持原来的自动执行行为，不改变 `mission-blueprint/3` 定义。

启用时，在发布控制事件之前，通过已有 `pause_dispatch` 命令关闭派发 gate，然后
进入既有 runtime。浏览器连接后可以查看首个 ready invocation、设置断点、单步或
恢复。内部初始暂停使用独立命令身份，保留真实命令回执与事件；不伪造浏览器操作，
也不新增 Mission 控制协议方法。

暂停的是 Mission 新节点派发，仿真物理世界继续推进。现有 Blueprint
`limits.timeout_s` 和节点超时仍计算等待时间；没有无限等待，也没有暂停墙钟预算。
用户需要为调试声明足够的有限期限。若未来需要“调试暂停不消耗期限”，应另行设计
时间语义，不在这个布尔选项中隐式加入。

## 范围、验证与授权依据

修改范围仅为 FastSim-Plugins 的 Mission 配置接纳、插件 manifest、初始执行接线、
用户文档与测试；不新增依赖，不修改 FastSim Core、UniRoboSim 或后端，不启动或
创建新的 Run，也不涉及 checkpoint。

实施后验证默认行为、严格类型与不合法组合拒绝、控制事件发布前 gate 已关闭、
浏览器连接前零节点执行、首节点单步/恢复、取消和有限超时。仍通过已有公开服务，
不修改底层实现。

工作区协作协议要求新增或修改公开契约前说明影响并取得用户同意。本报告申请的
授权仅为上述 `start_paused` 配置和接线；本报告本身不构成授权。
