# 变更记录

[English](CHANGELOG.md) | [简体中文](CHANGELOG.zh-CN.md)

## 0.8.4 - 2026-09-02

- 动态 Launch 请求新增逐 Run 的 `planning_reads` 选择；省略时继承 Server 默认值，普通 Launch 默认保持轻量。
- 能力接口返回当前 Run 的实际规划读取模式，规划相关端点也按该模式执行门禁。

## 0.8.3 - 2026-08-29

- 通过现有鉴权 HTTP 边界提供 FastSim `0.1.0a19` 的可视化发布、快照、图层显隐与
  清除操作。
- 在 Capability 中准确声明可视化支持，并向浏览器和 MCP 客户端保留结构化 FastSim
  错误。

## 0.8.2 - 2026-08-28

- 新增按需读取柔性体节点位置与速度的接口，使用有界的小端 float64 二进制格式。
- 能力文档会如实声明柔性体读取能力；未显式请求时不会产生常驻读取开销。

## 0.8.1 - 2026-08-28

- 通过 Descriptor 与入门 IK Endpoint 暴露 Core 当前选择的
  `kinematics.solve@1` Provider，但不会执行返回的关节解。
- 保留 FastSim Application 公共服务的当前状态捕获、Generation 围栏、有界错误与
  Solver 证据。
- 新增按需安装的 `kinematics` Extra，并要求 FastSim `>=0.1.0a18,<0.2`。

## 0.8.0 - 2026-08-28

- 新增 Core 已有实体 `set_pose` 与拖拽 begin/update/end/cancel 的直接 HTTP 接口。
- 原样保留 Core command ID、generation 栅栏、drag ID、幂等结算、拒绝结果与结构化
  边界错误；Server 不另建仿真逻辑或幂等实现。
- 分别声明位姿与拖拽写能力，并要求 FastSim Core `>=0.1.0a17,<0.2`。

## 0.7.7 - 2026-08-28

- 把 Core alpha 精确锁定改为有上界的兼容范围 `fastsim>=0.1.0a15,<0.2`。
- 保持 `fastsim-http/1` 与运行时行为不变，并把下一条 Core minor 版本线作为显式兼容复审边界。

## 0.7.6 - 2026-08-28

- 使用明确的内部日志条目类型保存整数游标，读取日志分页时不再反复转换无类型值。
- 在完整安装 `webrtc` 可选依赖后，通过严格类型检查与真实多相机 WebRTC 协商验证。
- 保持 WebRTC 按需导入，并保留显式快照与 `auto` 兼容回退行为。

## 0.7.5 - 2026-08-27

- 将 FastSim Core 精确依赖从 `fastsim==0.1.0a14` 升级到
  `fastsim==0.1.0a15`，Server 运行时行为不变。

## 0.7.4 - 2026-08-27

- 将 FastSim Core 精确依赖从 `fastsim==0.1.0a13` 升级到
  `fastsim==0.1.0a14`，Server 运行时行为不变。

## 0.7.3 - 2026-08-27

- 增加可重复指定的 `--trusted-host HOST`，使用通配监听地址时，可以安全地
  显式声明浏览器访问的 API Host。
- 通配监听仍然拒绝未显式信任的 `Host`，并保留 Origin、Fetch Metadata、
  Bearer Token 和 TLS 的全部安全校验。
- HTTP 与实时 WebSocket 连接使用同一套 trusted-host 规则。

## 0.7.2 - 2026-08-27

- 将 FastSim Core 精确依赖从 `fastsim==0.1.0a12` 升级到
  `fastsim==0.1.0a13`。
- 保持 WebSocket 兼容范围为 `websockets>=12,<17`。
- `fastsim-http/1` 协议与运行时行为相比 `0.7.1` 保持不变。

## 0.7.1 - 2026-08-27

- 将 WebSocket 支持范围扩展为 `websockets>=12,<17`。
