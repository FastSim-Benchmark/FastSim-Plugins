# Mission Blueprint 原生并发验收记录

[English](blueprint-native-acceptance.md) | [简体中文](blueprint-native-acceptance.zh-CN.md)

2026-09-05，三种直接 JointMotion 场景通过了真实 Isaac Lab 执行：单机器人不同
部件并行、不同机器人并行，以及双机器人同步运动。本记录只确认这三种物理用例，
不表示完整 Blueprint 产品已经完成验收。更广的要求见[设计规格](blueprint.zh-CN.md)；
图 checkpoint 恢复仍暂缓。

## 环境与配置

全部执行与检查均使用 `isaac6` 环境。证据索引记录的安装版本为：

| Distribution | 版本 |
| --- | --- |
| `fastsim` | `0.1.0a37` |
| `unirobosim` | `0.10.5` |
| `unirobosim-isaaclab` | `0.10.18` |
| `fastsim-plugin-mission` | `0.1.17` |

本地 Isaac Lab 后端工作区位于 `63a14b1383b3614c83b96ba57aea6ae011ba24f6`，
状态干净。运行前已完成环境同步：后端 entry point 的 distribution、版本与 value
符合 FastSim 冻结元数据，`pip check` 未发现依赖冲突。验收工作没有修改受保护的
Core 或后端源码。

场景使用 `robot://type-1e/g2-crsb-swiftpicker`，可见启动配置、120 Hz 物理步进、
配置的 60 Hz 控制频率、随机种子 17，以及持续三秒仿真时间的轨迹。双机器人场景
的机器人原点相距四米。Motion 超时为 30 秒墙钟时间。成功运行显式配置了：

```yaml
plugins:
  mission:
    session:
      lease:
        timeout_s: 30.0
      heartbeat:
        timeout_s: 2.0
    config:
      motion_duration_s: 3.0
      motion_timeout_s: 30.0
      blueprint:
        require_evaluation_pass: true
```

上面是配置片段；完整控制授权、机器人绑定、任务、评测及产物配置保存在各 Run
交付的 `run-configuration.json` 中。`plugins.mission.session.lease.timeout_s`
是单个 chunk 的墙钟租约预算；`plugins.mission.session.heartbeat.timeout_s`
是独立的 session 存活预算。仿真秒数不能与这两种墙钟预算等同。

指标中的物理 `joint_id` 来自公开 prepare 场景目录，通过各 entity 内唯一的
`authored_name` 对应，未猜测关节 ID。每次执行在启动前均使用当次新目录重新核对
身份和单位。最初 body 的 +0.015 rad 目标超过目录上限，已在物理执行前修正为
−0.015 rad。全部最终关节误差阈值保持 **0.005 rad**。指标等权聚合，单项分数采用
零误差得 1 分、0.05 rad 误差得 0 分的线性映射。没有添加 Wait 节点，也没有放宽阈值。

## 结果

三组结果均为 `mission_outcome: succeeded`、执行状态 `succeeded`，最终评测有效且
通过，runner 错误与验收错误列表为空；应用正常关闭，没有记录到生命周期失败。

| 用例 | Run ID | 物理帧数 | 物理 tick 证据 | 分数 |
| --- | --- | ---: | --- | ---: |
| `single-robot` | `01f248c02dcc4fe7a7de72eee8170097` | 722 | 两个独立 chunk 均在 tick 2–362 apply，共 361 个重叠 tick | 0.9931348879896489 |
| `multiple-robots` | `d806cfeb05e14557b930a649d8eae225` | 722 | 两个独立 chunk 均在 tick 4–364 apply，共 361 个重叠 tick | 0.9875830846057112 |
| `coordinated-motion` | `ac163212f2304615b165632614690194` | 361 | 一个 chunk 在 tick 2–362 apply，361 个帧中的每个帧均包含两个机器人轨道 | 0.9875854687915022 |

`single-robot` 控制 `robots.g2/body` 和 `robots.g2/right_arm`。其余两组控制
`robots.g2a/right_arm` 和 `robots.g2b/right_arm`。每组均使用一个共享控制 session
及两个不同轨道。两组 Parallel 各有两个 chunk 身份，协调组只有一个。

| 用例 | 指标 | 最终关节绝对误差，rad | 通过 |
| --- | --- | ---: | --- |
| `single-robot` | `body` | 0.0000142719224095339 | true |
| `single-robot` | `arm` | 0.000672239278625586 | true |
| `multiple-robots` | `robot-a` | 0.000659126256775 | true |
| `multiple-robots` | `robot-b` | 0.0005825652826538796 | true |
| `coordinated-motion` | `robot-a` | 0.0006419601190796875 | true |
| `coordinated-motion` | `robot-b` | 0.0005994930017700906 | true |

## 证据权威与采集边界

Runner 在启动 Run 之前，通过公开
`ApplicationControlClient.subscribe_applied_frames()` 订阅，容量为 4096，
单项上限 1 MiB，过载策略为 `FAIL_RUN`。保存的内容为 `APPLIED_FRAME` 类型的
`ControlAuditEnvelope`，其公开 `AppliedControlFrame` payload 使用
`applied_frame_to_dict()` 序列化。

检查覆盖递增的来源 sequence、generation 与 tick 一致性、稳定的 chunk/session/
track 归属，并将命令中的实际 entity、资源组、轴、单位、command space 和 controller
与公开 target descriptor 核对。过滤后的审计流允许来源 sequence 跳号，但不允许
重复或倒退。Run 身份来自受控 application 订阅，并与插件事件、场景 DTO 和执行
产物核对；`AppliedControlFrame` 自身不包含 Run ID。

独立 Parallel 的证据是两个不同身份的 chunk 在同一物理 tick 对所需资源 apply。
协调运动的证据是每个已记录 tick 的**同一个实际 AppliedControlFrame**中都包含
两条必需命令，不只是编写了相同时间轴或提交了两个请求。首末 apply tick 不等于
`ChunkResult` 的 `accepted_tick`、`started_tick` 或 `finished_tick`；本次 application
接口没有采集这些字段，本文也不声称取得了这些字段。

三组最后一次成功读取的公开 `dropped_items` 计数均为零：

| 用例 | 该观测时已接收帧数 | 观测单调时间，ns |
| --- | ---: | ---: |
| `single-robot` | 722 | 233101002954814 |
| `multiple-robots` | 722 | 233140497717267 |
| `coordinated-motion` | 361 | 233207474968580 |

这些时间戳属于本机单调时钟，不是可跨机器比较的墙钟时间。终态切换随后撤销了
application 审计授权；采集与最终计数读取都记录到 `PluginServiceRevokedError`，
原因是 terminal-cut fence。报告将这些观测与执行错误分别保留。零表示**最后一次
成功观测到的计数**，不表示撤销后服务仍可读，也不表示取得了更晚的计数。没有收到
gap，也没有记录到过载失败。

## 先前五秒租约的失败

最初的有效目标配置沿用了 Mission 默认的五秒 chunk 租约。在该环境中，三秒仿真
时间的执行超过了五秒墙钟时间。单机器人与双机器人产物明确记录
`control.lease_expired`，Parallel 作用域失败并取消或收尾兄弟分支；它们仍分别记录
了 248 和 236 个重叠 apply tick。协调组基线在失败前记录了 222 个双轨帧，但其适配器
只暴露“no successful terminal control result”。该组的租约到期判断来自固定预算
与中断时点的推断，不是独立记录到的终态原因。

公开 session heartbeat 只更新 session 存活状态，不延长现有 chunk 的绝对租约
到期时间。公开 scoped session 没有续租方法；Mission 当时已经发送并等待心跳。
因此成功重测通过现有 Run session 配置显式声明了有限的 **30 秒租约**，并保留两秒
心跳和 30 秒 Motion 超时。这是配置预算修正，不是实现了续租，也不是修复 Core 或
后端。早先失败与配置仍保存在交付的 `baseline-lease-5s/summary.json` 和对应证据目录。

## 交付产物索引

Run 交付物包含 `acceptance-summary.json`，SHA-256 为
`d301bb731568eca87e51e3a180edd0cc3c41cac84ec6194f49e3ca077542ec71`。
其中记录三组 plan digest、指标、版本，以及各产物的字节数和摘要。下表文件名均相对
于各用例的证据目录；仓库不嵌入机器绝对路径，也不复制大体积原始产物。

| 用例 | 文件 | SHA-256 |
| --- | --- | --- |
| `single-robot` | `report.json` | `7259522666b65eb3e179d69c0006ef04d1d185fd2a1e0daa5c5151ca92696ade` |
| `single-robot` | `applied-frames.json` | `41dcd8c05321c400e3ebf26a16935228ce7cced96348909c5f1a6da13c3683f9` |
| `single-robot` | `execution.json` | `46d87893191448bf684ea3afb6a2bf128d44f77c494635e4d21936d79b7eace5` |
| `single-robot` | `run-configuration.json` | `e62f68d3f733fa8e5400fc7c3d16502fe90fc63776e97d17ff4b1b03d8e2a881` |
| `multiple-robots` | `report.json` | `26b627a2cb2183b1608a9f2cd10ca32f3cb4d30f5129516aa66352685b5be161` |
| `multiple-robots` | `applied-frames.json` | `5fa4f3e0314d4b692b587a4d710d87a1b9b3ef58bfbd111b6081d45ad3209b10` |
| `multiple-robots` | `execution.json` | `10a07e405990c9f3cf491ffca49df0a96db33030b94caf7fdc13a1e1828c65d2` |
| `multiple-robots` | `run-configuration.json` | `1d5a7e8103e5b5476c5911eae5be61f6b8aaed1d3c4de78bedfe2b33e022c303` |
| `coordinated-motion` | `report.json` | `53c81dfe69304acd7f5e32c753f00ec46ae143bdddf82e9513b089e784e7aa80` |
| `coordinated-motion` | `applied-frames.json` | `4e0cd6a0d2646ce0e827c291b9760c5be133427aca9f2a854b2f07873a0c95eb` |
| `coordinated-motion` | `execution.json` | `b50f24b69eefbefbefde7de89cd9b6251a11b8da19e63cbf04be593c62fa3dc0` |
| `coordinated-motion` | `run-configuration.json` | `dcf42ea9e94bd9996478786540e670de853c6d68a680161566525806b3199a1c` |

索引还标识每个 Run 的公开场景目录、初始场景状态、控制 target descriptor 和插件
事件。四项纯验收逻辑测试与 Ruff 检查通过。全部原生应用进程已退出，最后一次 GPU
计算进程查询为空。

`results/<case-run>/execution.json` 是经过格式化的证据副本，上表和
`acceptance-summary.json` 中的摘要对应这些副本。使用历史读取器时，应通过本地
文件选择器打开 `mission.blueprint.report` 发布事件的 `path` 所指的原始紧凑格式
产物；重新格式化会改变值引用所校验的字节。下表路径相对于验收交付根目录，三份
原始文件的字节数、SHA-256 和完整执行身份均已与各自发布事件核对一致。

| 原始产物 | 字节数 | SHA-256 |
| --- | ---: | --- |
| `artifacts/single-robot/51cb889b74024d23b6ebbf37613d6d37/execution.json` | 21805 | `93a3cf6201a03210d4eb183213ca8bb3b034e2c059f8fa5049bbc66394726b20` |
| `artifacts/multiple-robots/4b3c09ace1a14edfa00c4ca528ecc1df/execution.json` | 22674 | `f28b76d9078f7854326b777683bf10c2673952ad710a2f856475c29fe9310be3` |
| `artifacts/coordinated-motion/3df50a49ef8444b1a07d91ac8e88e8fc/execution.json` | 15325 | `5b3fb79dd00aac068798a8ae3ac0cb52a487d57cf8fbd7e2a8d9eb4d99611545` |

## 剩余范围

这些结果验证的是指定资产和配置上的直接 JointMotion 并发及最终关节误差评分，
没有完成所有 Motion 或 Action 配方、规划中的多机器人避碰、重试/恢复、传感器
观测、效果、attachment 清理或运动中机器人图形调试的物理验收。图 checkpoint
恢复仍暂缓。这些能力需要各自的证据；本次三组通过不表示完整 Blueprint 产品已经
完成验收。
