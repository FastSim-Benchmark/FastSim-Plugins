# Blueprint v2 集成验收

> 本文保留 Blueprint /2 的历史验收结果。当前配置与运行时仅支持

本文保留历史验收记录。其中的直接 Motion 图已不符合当前 Mission → Action → Motion
约束，必须改为已注册的 Action 配方并重新进行物理验收；下述结果不代表迁移后的图
已通过验收。当前契约见 [Blueprint 设计](blueprint.zh-CN.md)。
> [Blueprint /3](blueprint.zh-CN.md)，本文不能作为迁移后版本的验收依据。

[English](blueprint-v2-acceptance.md) | [简体中文](blueprint-v2-acceptance.zh-CN.md)

2026-09-05，统一执行图通过编译器、运行时、插件、编辑器及三组原生 Isaac Lab
验收。[v2 契约](blueprint-evaluation-control.zh-CN.md)描述已实现语义。
Checkpoint 恢复仍暂缓，逻辑结束不等于精确物理完成 tick 的证明。

## 自动验证

全部命令在 `isaac6` 内针对 Mission 包运行。Python **1689 项通过、3 项跳过**；
跳过项为两个既有 attachment driver 用例和需要显式提供真实 cuRobo mesh cache 的
扫描。Ruff 与覆盖 141 个源码文件的严格 mypy 通过。sdist/wheel 构建通过，editable
安装可发现两个 Mission 工厂，`pip check` 未发现依赖冲突。

编辑器 **130 项模型/传输测试、24 项浏览器测试**及 TypeScript、Vite 构建通过。
真实 HTTP/IPC 用例覆盖 v2 多边 YAML/注释往返、独立 Evaluation 配置、命名与推导的
AND/OR 输入槽、逻辑截止、真实运行时 OR 取消和原始 v2 历史图。
当前浏览器桥接服务已用新编译器重启，打开 `evaluation-graph-v2.yaml` 后页面显示
四个节点、三个指标且校验通过。

公开 Run 编译测试验证 `plugin://fastsim/mission-evaluation` 使用空控制授权，
不需要机器人或绑定，仅获取四个必需的读取、事件、生命周期服务。显式请求
`control` 或 `control.targets` 均被拒绝。运行时测试在缺少这两个服务的条件下
执行纯评测图。省略 v2 `report` 时不做最终指标读取；启用时只为指定指标读取一次
快照。任意 `maintain`（包括被调用子图中的节点），即使 `stable_ticks: 1`，也必须
具备 tick 通知权限。

## 原生结果

环境：FastSim `0.1.0a37`、UniRoboSim `0.10.5`、Isaac Lab 后端 `0.10.18`、
Mission `0.1.17`，未修改受保护的 Core 或后端实现。物理用例沿用
[v1 验收](blueprint-native-acceptance.zh-CN.md)中已接纳的 G2 场景和公开关节身份：
轨迹持续三秒仿真时间，控制块墙钟 lease 为 30 秒、心跳期限为两秒，最终关节误差
容差保持 **0.005 rad**。

两个物理图均有四个直接分支：两个 Motion、两个 `await` Evaluation。
每个 Motion 等待对应监测订阅就绪，监测器在该 Motion 的显式 `logical_completion`
边界截止，四个命名输入槽汇入一个 AND 节点。六个节点实例均成功，另外配置的
最终评测也通过。

| 用例 | Run ID | 已应用物理帧 | 证据 | 最终分数 |
| --- | --- | ---: | --- | ---: |
| 单机器人 body 与右臂 | `562dec07c296423c97b19f8089cdfce1` | 722 | 两个 chunk 有 360 个重叠物理 tick | 0.993163721736559 |
| 两个机器人的右臂 | `2f8667f412524e83b5bb96b96c46b9cf` | 722 | 两个 chunk 有 361 个重叠物理 tick | 0.9875842766986067 |
| 只读 Evaluation OR | `026c556e1224479597e8e488da9f70dd` | 0 | A 成功；B 成功；等待中的 C 被取消；OR 成功 | 未配置报告 |

只读 Run 使用独立 `data_consumer` 组件，没有配置控制授权。通过目标取自 prepare
时公开读取的初始关节状态，C 则等待另一个目标。B 等到 C 订阅就绪后才执行，
因此 OR 用例验证的是对实际等待中的监测器发起取消。

三组应用均正常关闭，审计丢弃计数为零。物理帧来自公开的应用级审计订阅。
物理用例还保留目录/状态、插件事件、冻结 Run 配置及经过摘要核对的执行产物。
每组都有 `report.json`，本地证据包的 `acceptance-summary.json` 索引报告与摘要：

| 用例 | 报告 SHA-256 |
| --- | --- |
| 单机器人 | `69d199bbf4ce0a03da0abdaa348e3391eb15f8877067f0381ebb5d6b0136dd3b` |
| 双机器人 | `3952d23159e7243fab8149af35bca9e23c5e4155fbfb88005fc084218dd12e84` |
| 只读 OR | `144a520feb601638d8ea62846d3915e150222386c16db804e8e7595b0cc3dabe` |

这些用例证明物理并行与同步目标检测，以及没有控制授权的 OR 评测图；不表示所有
Action/Motion、碰撞规划、真实传感器丢失下的不变量覆盖或精确物理边界评测均已验收。
提前失败、逻辑截止拒绝、恢复、清理错误与作用域隔离另有确定性的运行时回归测试。
