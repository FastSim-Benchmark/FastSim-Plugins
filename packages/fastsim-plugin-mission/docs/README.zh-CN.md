# 文档

这是 FastSim Mission 唯一的文档目录。

## 从这里开始

- [架构概览](architecture/overview.zh-CN.md)
- [系统边界](interfaces/system-boundary.zh-CN.md)
- [FastSim Mission Plugin 契约](interfaces/fastsim-plugin.md#fastsim-mission-plugin-契约)
- [ADR 0010：公共 FastSim 对接](architecture/adr/0010-public-fastsim-integration.md)
- [ADR 0006：Scenario Plugin 模式](architecture/adr/0006-scenario-plugin-modes.md#adr-0006--scenario-plugin-模式)
- [ADR 0007：FastSim 适配器与存储边界](architecture/adr/0007-fastsim-adapter-storage-boundary.md#adr-0007--fastsim-适配器与存储边界)
- [ADR 0009：FastSim Mission 产品身份](architecture/adr/0009-fastsim-mission-product-identity.md#adr-0009--fastsim-mission-产品身份)
- [公共 API](interfaces/public-api.zh-CN.md)
- [接入指南](interfaces/integration-guide.md)
- [Mission Scenario 配置](reference/configuration.md)
- [Blueprint 设计与当前语法](design/blueprint.zh-CN.md)
- [Blueprint v2：独立 Evaluation 与统一执行图](design/blueprint-evaluation-control.zh-CN.md)
- [Blueprint 图形编辑器](../editor/README.zh-CN.md)
- [Blueprint 原生验收](design/blueprint-native-acceptance.zh-CN.md)
- [Blueprint v2 集成与原生验收](design/blueprint-v2-acceptance.zh-CN.md)
- [PosePathMotion](reference/pose-path-motion.zh-CN.md)
- [RevoluteDoorMotion](reference/revolute-door-motion.zh-CN.md)
- [cuRobo V2 MPC 调研](reference/curobo-v2-mpc.zh-CN.md)

## 目录结构

- `architecture/`：系统结构和架构决策。
- `interfaces/`：权威的 Plugin、Task、runtime-storage、adapter 与 solver 契约。
- `components/`：Task execution 和 UniSolver 的组件说明。
- `reference/`：schema、支持的 Action 和实现审计。
- `design/`：尚未成为实现契约的双语设计提案。
- `development/`：验证与贡献流程。

文档存在独立中文版时使用 `.zh-CN.md` 后缀；部分既有参考文档在同一个文件中
同时包含中英文。
