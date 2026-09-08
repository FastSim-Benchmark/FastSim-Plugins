# Mission Blueprint checkpoint：设计与底层必要性报告

[English](blueprint-checkpoint.md) | [简体中文](blueprint-checkpoint.zh-CN.md)

已实现运行中的显式保存、恢复节点，参见[当前配置契约](blueprint.zh-CN.md)。
在收尾边界恢复后走恢复节点自己的出口，`max_restores` 就声明在恢复节点内部；
不会将调度器续执行位置倒回保存点。

以下章节保留的是**历史、已暂缓的全图快照提议**，涉及尚未完成的并行分支和容器续执行。
文中的接口缺口属于当时的评审记录，不代表当前 FastSim 服务状态；本次没有实现或认证
这项更广泛的能力。

## 1. 要恢复的状态

目标是在全图安全点保存，并在相同 Plan、Blueprint 与评测策略下继续执行。
安全点可以位于 Parallel、Retry、Loop、Foreach 或 Subgraph 的中间；已经完成的
物理操作不得重放，尚未完成的流程不得跳过。首版安全点要求所有已接受的物理叶
操作完成结算，不承诺恢复半个 Motion 或原生求解器的内部迭代，也不承诺逐 bit
复现后端内部状态。

恢复必须同时覆盖物理世界、Core 自有的可变状态、Mission 的续执行位置，以及
其他会影响后续执行的插件状态。仅恢复关节位置或显示相同节点颜色不能证明这一点。

## 2. 当前公开能力及缺口

| 当前事实 | 对完整恢复的影响 |
| --- | --- |
| `checkpoint@1` 提供 `create/restore/save/load`；handle 含 checkpoint ID、Plan、源 Run/generation、tick/time 等身份。捕获经 Runtime authority 执行，并检查控制 executor 的 active/queued 数量。 | 能取得有明确身份的原子物理快照。 |
| 没有持久的全局排他屏障，也没有插件参与者的捕获/恢复接口；暂停 Runtime 并不会同时暂停插件，PAUSED 状态仍允许 authority mutation。 | Mission 无法单独阻止其他生产者或场景命令在逻辑状态冻结期间继续写入。 |
| 当前 `.fsc` 保存 backend world checkpoint 与 adapter persistent targets。Core 发射器的逻辑状态不在其中。 | 物理粒子恢复后，发射进度、分配游标或储量仍可能不同，后续执行会分叉。 |
| startup restore 在插件 prepare 前恢复物理世界，新 Run 从 tick 0 开始；原 Run 内 restore 保留当前 tick/generation。 | 必须记录来源时钟与恢复后时钟的区别，不能照搬绝对 deadline 或把旧证据当作新采样。 |
| Isaac 后端声明 `PHYSICAL` 恢复级别。 | 不能从该能力推断插件内存、外部文件、求解器缓存或原生内部状态也会恢复。 |

确定遗漏的 Core 发射器状态包括 `started_tick`、`first_particle`、
`reserved_particles`、`emitted_particles`、`accumulator`、`flow_time_s`、状态机状态，
以及根对象的分配游标与 reservoir 状态。原 Run 恢复会保留恢复前的这些逻辑状态；
startup restore 则创建新的状态，两者都不能证明与 checkpoint 一致。

证据位置：

- [公开 checkpoint 契约](../../../../../fastsim/src/fastsim/runtime/checkpoint.py)；
- [物理捕获与文件内容](../../../../../fastsim/src/fastsim/integrations/unirobosim/_checkpoint.py)；
- [Core 发射器状态](../../../../../fastsim/src/fastsim/integrations/unirobosim/_fluid_emitter.py)；
- [应用生命周期与启动恢复](../../../../../fastsim/src/fastsim/application/composition.py)；
- [Runtime authority admission](../../../../../fastsim/src/fastsim/runtime/kernel.py)；
- [Isaac 物理恢复能力](../../../../../UniRoboSim-isaaclab/src/unirobosim_isaaclab/world.py)。

## 3. Mission 的续执行模型

当前 [BlueprintRuntime](../../src/fastsim_plugin_mission/blueprint/runtime.py) 将重要状态
保存在递归协程局部变量中。`snapshot()` 是观察视图，`export_execution()` 只导出
已经结束的执行，二者均不足以恢复运行中的调用栈。

改造应引入显式、可序列化的 continuation frame 表。调度器是其唯一写入者，
子结果提交、父作用域合并、后继选择和预算扣账构成明确的原子状态转移。
协程负责等待操作，不能继续作为执行位置的唯一权威来源。

| 状态组 | 必须保存的内容 |
| --- | --- |
| 身份和兼容性 | 格式/运行时版本、Plan/Blueprint/评测策略摘要、源 execution、checkpoint ID、恢复谱系。 |
| 物理关联 | 物理 checkpoint 引用、文件摘要、源 generation/tick/time、状态版本以及参与者清单。 |
| 调用帧 | frame/invocation/parent ID、graph path、node ID、阶段、子调用返回点及结果是否已提交。 |
| 作用域 | 每个独立 context 的 inputs、locals、可见 outputs；值指向具体 invocation，不能仅按静态 node ID 重建。 |
| 调度 | 就绪与资源等待顺序、暂停状态、断点、并行汇合及取消/排空阶段。 |
| 预算 | 已消耗激活数、每个开放节点与 Mission 的剩余时间、循环/重试次数，以及输出和命令预算。 |
| 副作用账本 | 稳定逻辑操作 ID、实际参数摘要、结算状态、结果和物理回执；已完成操作不能重新提交。 |
| 历史和值 | 节点记录、revision/事件保留边界、命令幂等历史以及全部可解析的 values。 |

各容器还必须明确保存：

- Flow/Sequence：当前节点、下一子项索引、已完成结果、写回与后继选择阶段。
- Branch：已求值的条件及已选择的分支，恢复后不重新选择已提交的分支。
- Parallel：各分支的独立 frame/context、pending/results、`any_success` 赢家，
  以及其他分支的取消和结算状态。
- Retry：attempt、body/recover 阶段、失败结果、恢复作用域，以及下一次尝试是否已扣账。
- Loop：iteration 和 before/body/after 阶段，避免多执行一次 body 或跳过条件。
- Foreach：已经解析并冻结的 items、当前 index/item 及已完成结果。
- Subgraph：具体调用、绑定后的 inputs、子图 context、返回位置及 outputs 提交状态。
- Wait：等待阶段与剩余预算；恢复后关闭旧订阅，失效旧证据连续性，重新采样并累计
  `stable_ticks`。历史指标保留原证据，不能被重写为恢复后的现场证据。

普通 `pause_dispatch` 不能直接充当保存屏障：此时容器仍可能提交子结果，尚未执行的
节点也可能已经持有逻辑资源。checkpoint 屏障必须确认所有 frame 停在明确安全点，
无活动物理操作、无未知结算、无未完成的作用域提交。资源等待顺序可持久化，恢复时
重新接纳资源；不得恢复旧控制 session、ticket、lease 或单步许可。

## 4. 保存事务

1. Core 接纳 checkpoint 请求，建立有界的全局写入屏障。拒绝新控制、场景写入及
   其他受管可变操作；等待或明确拒绝尚未结算的操作。未知结算不能当作空闲。
2. 所有参与者进入安全点。Mission 冻结 continuation、作用域和值；其他插件确认
   可恢复状态。存在未支持的可变参与者时，整个请求明确失败。
3. 在同一事务内捕获物理世界、persistent targets、Core 发射器等 Core 状态和插件
   状态。每份状态必须绑定同一事务身份与一致的源时钟。
4. 写入有界、版本化的候选 bundle，校验每份 payload 的大小、摘要和参与者版本。
   物理文件与 Mission 状态不能仅凭相同文件名配对。
5. 所有持久化成功后，最后原子发布完成清单。完成清单引用 checkpoint ID、全部
   摘要与兼容性身份；任何失败均不得发布看似完整的 checkpoint。
6. 释放屏障并返回最终结果。取消、超时及磁盘写入失败必须有明确的事务终态，
   不能留下未排空的写入或悄悄恢复派发。

运行中暂停仍遵循原有时间预算。checkpoint 保存的是安全点上的剩余预算；保存
操作本身有独立、有界的事务预算。恢复不会重新赠送完整节点/任务预算，离线停机
时间也不能直接套用原进程的 monotonic deadline。

## 5. 恢复事务

1. 先验证完成清单、全部摘要、Plan/Blueprint/评测策略和参与者版本。不允许部分
   文件缺失时退回普通启动，或把不兼容的旧状态解释为当前结构。
2. 保持所有生产者关闭，在受控生命周期内恢复物理世界、Core 状态及插件状态。
   任意参与者恢复失败时，整个 Run 不得进入可派发状态。
3. Mission 从显式 frame 表恢复开放调用及作用域；已结算操作直接消费保存结果。
   无法证明是否已经完成的物理操作必须拒绝恢复，不能猜测重试。
4. 建立新的 execution 身份，保留来源谱系和逻辑 invocation。旧 IPC 身份与命令
   不能控制新执行；旧命令幂等历史用于审计，不自动重新派发命令。
5. 重新绑定恢复后的 Run、generation 和时钟，重建只读订阅与运行时能力。保留历史
   评测证据；Wait 的稳定计数重新建立，最终评分读取恢复后的新鲜一致快照。
6. 所有参与者完成校验后，才按保存的暂停状态和就绪顺序开放派发。

首版可先采用 startup restore 作为受控恢复入口；原 Run 内恢复同样必须经历完整
事务，不能仅调用物理 `restore()` 后继续运行旧协程。

## 6. 最小职责变更及授权边界

已确认必须修改的受保护仓库是 **FastSim Core**：

- 提供有界的全局 checkpoint 事务和参与者捕获/恢复契约，并与现有 authority、
  生命周期及终态清理统一。
- 将 Core 自有发射器等可变状态纳入同一事务；状态应由所属模块捕获和恢复。
- 在开放插件派发前完成恢复校验，并提供可验证的事务身份、参与者版本与失败结果。

Mission 负责显式 continuation、预算、副作用账本、序列化校验及通过公开接口注册
参与者。不能复制 Core 发射器内部实现或在运行时替换底层方法。

当前证据不要求修改 UniRoboSim 或 IsaacLab 后端。若进一步要求超出既有 `PHYSICAL`
能力的恢复保真度，应另行报告具体后端契约与最小改动，不能将本提议作为预授权。

这些变更影响公开接口和跨仓库恢复契约。旧 `.fsc` 不包含完整参与者状态，不能被
声明为完整蓝图 checkpoint；新格式须明确版本与兼容范围。实现、升级或迁移前均
需完成对应契约测试，未授权前不得生成或应用受保护底层补丁。

## 7. 已评估的替代方案

| 方案 | 结论 |
| --- | --- |
| 仅保存 `snapshot()`、事件历史或节点计数器 | 无法恢复协程阶段、作用域提交和并行汇合；不满足要求。 |
| 从 entry 重跑，并跳过看起来完成的节点 | 不能证明引用、条件、循环轮次和副作用一致；不采用。 |
| Mission sidecar 配对现有 `.fsc` | 可用于已证明参与者受限且没有遗漏 Core 副作用的场景，但不能解决其他生产者屏障或 emitter 状态缺失。 |
| 全面限制为无副作用、无其他可变参与者的场景 | 可作为用户明确选择的受限范围；不能冒充当前完整蓝图目标已达成。 |
| 调用私有工厂、猴子补丁或复制底层状态实现 | 违反职责与底层保护，且无法形成稳定公共契约；不采用。 |

## 8. 验收证据

| 要求 | 必须取得的证据 |
| --- | --- |
| 容器续执行正确 | Sequence、Branch、Parallel 各种 join、Retry recover、Loop before/after、Foreach 和嵌套 Subgraph 的边界恢复测试；调用和副作用次数精确一致。 |
| 资源与操作完整结算 | 保存与取消、超时、迟到结果、资源等待并发的确定性测试；未知结算拒绝，无部分资源或后台控制遗留。 |
| 真正的全局屏障 | 其他插件、直接控制与 scene command 并发请求被排队或明确拒绝，不能穿过捕获切面。 |
| Core 发射器状态 | 发射中、发射结束、剩余储量和粒子分配等恢复前后连续性；不能仅比较当前粒子位置。 |
| 成对发布与恢复拒绝 | 任意写入/恢复阶段注入失败、文件截断、摘要不符、缺参与者、版本不符均拒绝，无半个有效 checkpoint。 |
| 身份、时钟与预算 | 新 Run/tick 0 和原 Run 恢复分别验证；无额外预算、旧 IPC 无效、旧 Wait 证据失效。 |
| 真实物理恢复 | 使用支持的真实后端，在多部位与多机器人图中保存并恢复，核对实际控制审计、最终物理指标及参与者状态。 |

上述证据齐全之前，图 checkpoint 仍是未完成能力。现有编译器、普通运行时和物理
控制测试不能代替 checkpoint 恢复验收。
