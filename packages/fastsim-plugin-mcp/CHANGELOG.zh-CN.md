# 变更记录

## 0.2.3 - 2026-08-29

- 新增发布可移植可视化图元、指标与事件，读取有界可视化快照以及清除指定图层的工具。
- 通过真实 MCP stdio、Server HTTP 和活动 Isaac Lab Run 验证完整 Agent 工作流，覆盖
  暂停、布局修改、单步、继续、截图和叠加层清理。

## 0.2.2 - 2026-08-28

- 新增 `fastsim_deformable_state`，返回有界的整体包围盒、质心、速度统计和可选的确定性节点采样。
- 仅在显式调用工具时读取 Server 0.8.2 的柔性体二进制接口。

## 0.2.1 - 2026-08-28

- 新增入门友好的只读计算工具 `fastsim_solve_ik`，调用 FastSim Server 当前选择的
  Kinematics 服务，并且绝不会移动机器人。
- 可选 Server 集成会安装有界兼容的 FastSim、Server、SPI 与 Portable Provider 版本线。

## 0.2.0 - 2026-08-28

- 新增面向初学者的已有实体位姿，以及拖拽 begin/update/end/cancel 工具，对接
  FastSim Server `0.8`。
- 仿真 `generation` 与 `command_id` 保持可选，自动栅栏当前 Server 槽位，并向 Agent
  保留 Core 结算字段与 HTTP 错误详情。
- 可选联装要求 FastSim Core `>=0.1.0a17,<0.2` 与 FastSim Server
  `>=0.8.0,<0.9`。

## 0.1.4 - 2026-08-28

- 可选 Server 集成现在可解析 FastSim Core `>=0.1.0a15,<0.2` 与
  FastSim Server `>=0.7.6,<0.8`。
- 保持 MCP 工具协议和按需独立安装方式不变。
