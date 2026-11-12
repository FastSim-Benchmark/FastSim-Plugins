# 通用测量、判定与并行执行框架

本模块实现通用逻辑体系，不绑定具体设备任务。读取方式与 FWX evaluation 一致：
`scene.query → SceneQueryEvaluationSource → EvaluationSnapshot`。
机器人动作继续由原控制插件执行；本模块不申请机器人控制、不推进仿真。

## 模块边界

| 模块 | 基本单元 | 输出 |
| --- | --- | --- |
| `measurements.py` | 绝对/相对位置与姿态、关节量、基准、距离和线速度 | 数值、单位；缺证据明确不可用 |
| `conditions.py` | 原子条件、三值布尔、时间、边沿、时序状态机 | `Verdict`：true/false/null、生命周期状态、测量详情 |
| `execution.py` | 事件去重、执行额度、忙碌策略、资源仲裁、调用和清理 | 独立执行任务、计数与执行事件 |
| `runtime.py` | 规则激活、稳定 tick、重新武装、运行监护、证据边界 | 条件与执行器之间的触发事件 |
| `plugin.py` | 配置校验、对象绑定、SceneQuery 采样、action 适配器、产物 | 安装式插件 `plugin://fastsim/reactive-environment` |

配置片段见 [logic-framework.yaml](../examples/reactive/logic-framework.yaml)。示例不是可独立运行的物理任务，
名称和阈值都必须按实际场景配置。现有生产 YAML 不会自动迁移。

## 基础测量

测量配置使用 `kind` 与 `entity_id`，可选 `link_id`。实体/link 位姿必须明确处于世界坐标系。
关节、link 可以使用规范 ID 或在所属实体内唯一的 authored name；prepare 时解析并校验单位。

| kind | 参数与结果 |
| --- | --- |
| `joint` | `joint_id`、`unit: m/rad`；输出关节位置/角度；可选 `direction: 1/-1` |
| `position` | 输出 XYZ，单位 m；可选 `axis: x/y/z/norm` 转成标量 |
| `orientation` | 输出单位四元数 XYZW；角度误差使用 rad |
| `linear_speed` | 输出世界线速度模长，单位 m/s |

位置和姿态可指定 `reference_entity_id`、`reference_link_id`，转换到参考对象当前的局部坐标系。
被测对象和参考对象来自同一份快照。线速度暂不支持运动参考系。

`reference` 指定时间基准：

- `absolute`：直接读取当前值，默认选项。
- `initial`：减去 prepare 时初始值；判定复位、短暂读数失效均不重新取基准。
- `activation`：减去本条件激活时的值；顺序规则下一阶段激活时重新取值。

姿态的基准变化使用相对旋转，不对四元数直接相减。基准缺失时输出未知，不用后续任意读数冒充激活时刻的状态。

## 原子条件与三值逻辑

| 条件 kind | 配置要点 |
| --- | --- |
| `compare` | `measurement`、`operator: gt/gte/lt/lte`、`threshold`；标量比较 |
| `range` | `measurement`、`bounds: [下界, 上界]`；闭区间 |
| `region` | 位置向量测量；`bounds: [xmin,ymin,zmin,xmax,ymax,zmax]` |
| `near` | 标量或位置向量测量；`target`、`tolerance` |
| `orientation_near` | 姿态测量；XYZW `target`、rad `tolerance` |
| `rebound` | 标量测量；`peak_threshold`、`rebound_threshold`；记录峰值与回退 |
| `stable` | `measurement`、`tolerance`、`duration_s`、可选 `max_gap_s`；位置/角度/标量稳定性 |
| `metric` | `metric_id`；引用插件 config 的 `evaluation: mission-evaluation/2` 中有通过判据的指标 |
| `joint_position` | 兼容简写：entity_id、joint_id、unit、operator、threshold，可选 reference、direction |

不提供精确浮点相等判断；使用容差或区间。缺失对象、缺失基准、无效位姿、数值溢出都不能变成零值或 false。

组合条件允许递归嵌套：

- `and`、`or` 使用 `children`。
- `not` 使用 `condition`。
- AND 有 false 则 false，全部 true 才 true，其余 unknown。
- OR 有 true 则 true，全部 false 才 false，其余 unknown。
- NOT unknown 仍是 unknown。

所有子条件每个新 tick 都更新；不因短路求值漏掉有状态子条件。同一份快照重复读取不增加计数、不推进时序。

## 时间、事件与顺序

| kind | 语义 |
| --- | --- |
| `edge` | `condition`、`direction: rising/falling`；只在已知 false→true 或 true→false 时产生一个 tick 的事件 |
| `hold` | `condition`，可同时要求 `ticks`、`duration_s`；满足全部要求才 true |
| `hysteresis` | `enter` 与 `leave` 两个条件；进入后保持，达到退出条件才清除；二者同时成立输出 unknown |
| `latch` | `condition` 首次 true 后保留完成事实，直到显式复位 |
| `count` | `condition` 的独立上升沿在 `window_s` 内达到 `count` 次；持续 true 不反复计数 |
| `sequence` | `children` 按顺序激活；前一阶段 true 后，下一阶段最早在下一个仿真 tick 判断 |
| `guard` | `guard` 持续 true 时推进 `condition`；失效/未知会清除被监护条件的进度 |

每个条件可设置 `timeout_s`，使用仿真时间，表示本次激活的判定期限；顺序根与各阶段可分别配置。
超时不会自动跳过阶段。已完成的 latch/sequence 保留完成证据，不因完成后的时间推移变成超时。

sequence 在 A 完成的那个快照激活 B、建立 B 的 activation 基准，但不在同一 tick 判定 B。
B 是状态条件时，下一 tick 可以接受它当前满足；B 是 edge 时，必须观测到激活后的新变化。
A 默认成为历史事实，不自动要求 A 持续成立；需要持续要求时使用 guard。

hold 和规则 stable_ticks 使用连续、相邻的物理 tick；跳 tick、unknown 或显式 invalidate 都打断连续性。
插件按最新快照采样，默认允许相邻有效样本之间相隔不超过 `max_sample_gap_s: 0.25` 仿真秒。
例如 60 Hz 物理、30 Hz 状态采样时，仍能识别已观测到的松开→按下；按住不会凭空产生新边沿。
超过该间隔或读取到 unknown 时重新等待松开，不用缺失数据推断按压。
stable 的时间窗口还受其自身 `max_gap_s` 限制（默认 0.25s），不要求每个物理 tick 都被读到。
直接使用 ReactiveRuntime 而未传入 max_sample_gap_s 时，保留跳物理 tick 即失效的严格模式。
仿真暂停不会增加仿真持续时间。采样是读取最新快照，不保证捕捉两次读取之间的极短脉冲。

## 规则与重新武装

每条规则包含 `name`、`condition`、`action`；可选 `stable_ticks`、`execution`、`rearm`、`guard`。

- `execution.trigger: once` 为默认值：当前激活中首次满足只产生一个事件，执行额度为 1。
- `execution.trigger: rising`：先确认释放/不满足，再接受新的满足；持续满足不重复触发。
- rising 默认 `initial: wait_release`，初始就满足时不会立即调用；`initial: fire` 为显式允许。
- 默认看到根条件 false 后重新武装；unknown 不算释放，证据缺口会解除武装。
- 对 latch/sequence 等完成锁存条件，应显式配置 `rearm`。rearm 成立后重置判定树，并从后续新 tick 开始下一周期。
- 规则级 `guard` 不只监护判定，也监护执行：false/unknown 时取消本规则运行中及排队中的调用。

`reset_rule(name)` 清除条件进度和超时，可以重新判定；它不清除执行失败、不恢复已消费额度。
事件带 Run、generation、规则名、周期和触发快照，具有唯一 event_id。OR 多个分支同时成立仍只产生一个根事件。

## 执行次数、忙碌策略和资源

`execution.max_executions` 是整个插件 Run 生命周期内的最大尝试次数，不是成功次数。
once 必须为 1；rising 默认 null（不限次数）。多个规则可用相同 `quota_key` 共享额度，且必须声明相同上限。

排队请求预留额度；开始调用前消费额度。失败、取消、超时或不确定的物理结果不恢复已消费额度。
尚未开始的排队请求被取消后，释放其预留。失败不自动重试；执行故障的规则停止接受新工作。
这些计数是当前进程/Run 的状态，不是跨进程持久化事务；重启不得声称自动保证物理上的 exactly-once。

| busy 策略 | 语义 |
| --- | --- |
| `queue` | 默认；本规则串行，事件按顺序排队 |
| `reject` | 本规则或所需资源忙时明确拒绝新事件 |
| `coalesce` | 运行中至多保留一个本规则待执行请求；后续事件记录为合并 |
| `parallel` | 最多 `max_parallel` 个本规则调用；适配器必须明确支持并发 |
| `replace` | 取消本规则旧调用和待执行请求，等待旧调用清理后启动新调用 |

`queue_limit` 默认 32，限制每规则等待数量；满时明确拒绝。
资源由 action 适配器声明，不由任意 YAML 覆盖。一个调用原子占有所需资源集合；不同资源可并行，
相同资源互斥，重叠请求按到达顺序仲裁。声明 parallel 不会绕过资源锁。
清理无法确认资源释放时，将资源标记为 faulted，其他规则不能继续使用它。
资源/额度仲裁范围是一个插件实例；需要协调的规则必须放在同一实例内。

`execution.timeout_s` 是 action 的墙钟看门狗，与条件里的仿真时间 timeout 不同，默认不设置。
超时/替换/guard 失效均通过协作式取消和 close 清理；不声称能硬中断阻塞事件循环的同步设备代码。

## 通用 action 扩展接口

公开类型在 `fastsim_plugin_mission.reactive`：
`Action`、`ActionAdapter`、`TriggerEvent`、`ExecutionPolicy`、`Dispatcher`、`Reaction`、`ReactiveRuntime`。

- ActionAdapter 的 factory 为每次调用创建独立 Action；声明 resources、repeatable、concurrent。
- Action.execute 接收不可变仿真快照及触发事件；只有操作真正完成后才返回。
- Action.close 必须幂等，且在正常结束、失败、取消和插件关闭时释放归自己所有的资源。
- 长耗时操作必须异步等待，不能阻塞事件循环；不应申请机器人资源。
- 自定义 builder 通过 ReactiveEnvironmentPlugin 的 action_adapters 参数明确注册；YAML 不允许动态导入任意 Python。
- YAML 的 action.kind 选择已注册适配器；适配器负责自己的参数和公开服务权限验证。

内置 `event` 适配器需要 `topic`，可带 JSON `payload`，发布含 trigger 的事件用于通用集成和测试；
事件发布完成只表示调用已提交，不证明任何外部设备操作成功。实际设备应提供自己的完成和清理逻辑。
内置 `fluid_emission` 通过公开 fluid.emitters 服务为每次触发创建独立的有限发射器；
request 必须指定 duration_s、volume_ml 或 particle_count 之一，不允许指定 emitter_id、enabled、trigger。
resource_id 标识出水口；调用持续占用该资源直到原生发射器完成，取消时停止自己创建的发射器。
配合 rising、initial=wait_release、busy=reject 和滞回条件，可实现松开后重新武装、
按住不重复、忙碌时拒绝且不排队。示例阈值需要依据目标场景实际关节记录验证。

`action.delay_simulation_s` 是宿主提供的通用执行参数，适用于 event、fluid_emission 和自定义 action。
可省略或设为 0，保持原即时适配器和执行路径；非零时允许 `(0, 3600]` 仿真秒，包括 3.3。
正延迟在触发快照时间上计算截止时间；宿主继续读取同一公开 SceneQuery，不使用墙钟倒计时，
不暂停或推进物理，也不占用机器人控制资源。仿真暂停时等待不会结束。

任务获准后即占用额度与设备资源，延迟和实际执行均属于忙碌期；`busy: reject` 在两阶段均拒绝新按压，
不会排队重放。延迟到期前不创建底层动作或原生发射器；停止、超时、guard 取消或监测器故障时取消等待。
普通松开不会取消已接受的延迟或已开始的出水；咖啡机示例不配置 guard、timeout 或 replace。
通用 queue 策略仍从原触发时间计算期限，队列等待已超过期限时，在资源可用后执行。

只有新发布且通过时钟边界检查的有效证据能恢复读取中断后的等待；跨 run/generation、证据倒退或冲突
会失败并清理任务。等待期间的采样缺口不清空已经接受的动作，截止后遇到下一有效样本才放行，绝不回填执行。
`action_delay_waiting` 与 `action_delay_elapsed` 分别记录触发时间、3.3 秒截止时间以及实际放行样本的时间和 tick。
这些事件表示调度许可，不代表外部物理效果已经发生。

例如 `delay_simulation_s: 3.3` 表示至少等待 3.3 仿真秒后，通过官方 start/status/stop 接口启动出水。
官方接口没有未来物理 tick 预约参数；观测采样、动作提交和第一批粒子之间仍有正常调度间隔，
不承诺第一批粒子时间戳恰好等于触发时间加 3.3 秒。15 秒持续时间从原生发射开始计算，延迟不扣减出水时长。
[即时示例](../examples/reactive/coffee-machine.yaml) 保留，另提供
[3.3 秒延迟示例](../examples/reactive/coffee-machine-delayed-3p3.yaml)。

有限粒子池需按任务的重复次数配置；
粒子或储液提前耗尽会记为 action_failed，不能当作完成了完整持续时间。

保留上一版 `fluid` 的一次性兼容入口，但它不支持重复执行或运行监护，不属于本次通用设备扩展。

## 故障、边界与审计

默认每 0.005 墙钟秒采样，poll_s 范围 `(0, 0.1]`。短暂旧数据/原子发布竞争不触发工作，保留初始基准。
`max_snapshot_age_s` 控制允许的墙钟快照年龄，默认 0.25 秒，可配置范围 `(0, 60]`；
较慢的可视化场景可适当增大，但不会恢复遗漏的物理 tick 或绕过证据顺序检查。
`max_sample_gap_s` 是相邻样本的仿真时间预算，默认 0.25 秒、范围 `(0, 60]`，与墙钟快照年龄分别检查。
跨 Run/generation、证据倒退或冲突使执行器关闭并取消工作，不自动清空额度后继续。
整体新 Run 应创建新实例。普通 unknown 可以等待有效数据恢复；条件超时需显式 reset_rule。
监测器意外终止会发布 monitor_failed，将所属规则标为故障并关闭执行器，同时向官方插件宿主暴露失败。
故障是否停止整个 Run 由宿主策略决定；正常的条件监测和设备执行不占用机器人控制资源。
部署端应读取 reactive-status.json 或订阅故障事件判断设备任务是否健康，不能仅凭机器人仍在运行判断成功。

`reactive-events.jsonl` 记录条件变化、阶段完成证据、触发、接收/拒绝/合并、执行、取消和失败。
`reactive-status.json` 包含已使用额度、各类计数、排队/运行任务、资源和故障。
`action_completed` 记录执行结果，`action_settled` 在任务完成清理后发布，持久化最终的运行与资源状态。
默认仅记录条件状态变化；trace_samples=true 可记录逐样本结果。
event_limit 默认 100000，限制去重历史；达到上限后拒绝新事件，避免无限增长。
每个 Run 必须使用独立 output_directory；stop/close 不向已封闭的事件服务发布。

框架和配置可以在本地接入；发布与物理回归状态应以对应任务的验证报告为准。
