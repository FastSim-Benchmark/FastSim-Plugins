# Mission Blueprint 设计与验收规格

[English](blueprint.md) | [简体中文](blueprint.zh-CN.md)

- 状态：v1 与 v2 已实现，限制见下文。本文保留 v1 语法，统一节点、连线与汇合见
  [v2 契约](blueprint-evaluation-control.zh-CN.md)；物理证据仅覆盖实际运行用例。
- 范围：同一个 FastSim Run 中，单机器人多部位并发及多机器人协作。
- 所属：Mission 拥有编排和评测；FastSim 保持物理事实、生命周期和控制权限的权威。

## 1. 目标与现状

蓝图应当使图形操作、YAML 配置和实际执行具有同一套明确语义。用户可以在一个
Mission 中使用现有 Action 和独立 Motion，配置控制流、条件分支、重试、循环、
并行与汇合，并观察每次执行的节点状态、评测证据和最终分数。

既有 Mission 入口接纳有序 Action 列表，按固定 Motion 配方串行执行。此前通用
evaluation 只有配置与职责预留，旧运行入口返回 `MODE_NOT_IMPLEMENTED`；pose
evaluator 只计算位姿变换链。本次新增独立评测域和蓝图正式入口，原 Action 列表
仍可使用。编译器、评测、发布适配器、调度器、Mission 集成、控制 IPC、HTTP bridge
和离线 CLI 已有可执行测试。独立构建的图形编辑器已包含保留注释的文档层，并通过
二十四项浏览器验收，覆盖保留注释的编辑、评测持久化、子图管理、未应用节点输入保护、完整分页快照、
真实 HTTP/IPC 执行控制和本地历史报告。另已通过三组直接 JointMotion 的原生 GPU 验收：
同机器人不同部位、多机器人并行和单控制块多轨同步。
[证据与证明范围](blueprint-native-acceptance.zh-CN.md)不覆盖所有 Motion、恢复路径
或传感器指标。图 checkpoint 恢复仍暂缓；图恢复是目标契约，目前没有对应的配置
字段，单元测试与示意配置不能替代物理证据。

FastSim 将 `scenario.behavior` 和 `scenario.evaluation` 作为不透明数据冻结。
新的蓝图与评测 schema 由 Mission 接纳和校验；Core 的 `config validate` 不能代替
Mission 图结构、数据依赖与评测语义校验。反过来，Mission 离线编译也不验证完整
FastSim Run、物理身份、资产、能力、控制权限或碰撞安全。

## 2. 职责与依赖方向

| 部件 | 责任 | 不拥有的状态 |
| --- | --- | --- |
| Motion | 一个运动或效果及其提交、收敛、后处理 | 流程分支、最终任务评分 |
| Action | 现有固定 Motion 配方及参数 | 任意用户业务控制流 |
| Blueprint | 控制流、作用域、节点实例、资源调度、重试与取消 | 仿真器物理真值 |
| Evaluation | 原子指标、阈值、分数映射、执行评分报告 | 控制票据与运动规划缓存 |
| FastSim adapter | 将公开服务转换为 Mission 的类型化输入与执行结果 | 私有后端句柄 |
| Control endpoint | 有界查询与调度命令协议 | 第二份执行状态 |
| Editor | YAML/图形编辑、布局、运行状态呈现 | 自行推测的节点成功或模拟分数 |

编排与评测分别持有可变状态，可以共享不可变的、带事实版本的证据。
只有根 Mission 在全部节点和清理完成后请求 Run 结束；Action、Motion、子流程和
重试尝试不得独立结束整个 Run。

实现位于 `FastSim-Plugins` 的上层包。受保护的 FastSim、UniRoboSim 及其后端源码
保持只读；不使用私有工厂注入、运行时猴子补丁或复制底层实现。

## 3. 配置与图形的对应

执行定义继续随 Run 锁定：

```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/1
      name: empty-operation
      entry: done
      nodes:
        done: {kind: success}
```

以上是有效的 Blueprint 配置片段，不是完整 FastSim Run。可选的
`scenario.evaluation` 使用 `mission-evaluation/1` 文档。
旧 Action 列表保持可识别的旧入口；新 mapping 必须显式声明 schema。不得把解析
失败的蓝图静默解释成旧任务，也不得在执行时把分支或并行展平成串行列表。

- 节点 ID、作用域和端口具有稳定身份；显示标题与坐标不参与身份。
- 控制关系只有一份权威表示。容器成员与显式出口引用产生图形连线，不另存冲突的
  第二份连线集合。
- 数据绑定使用有类型的输入或节点输出引用。禁止 Python `eval`、自定义 YAML
  执行 tag、隐式变量查找及未知值自动转换。
- Action/Motion 保持现有配置语义。动态参数绑定须验证目标字段、类型、单位和
  数据可用性；不得动态扩大 robot、资源组、solver 或权限范围。
- 循环通过有界容器表达；裸控制回边、递归子流程和跨并行作用域的隐式汇合拒绝。
- 执行逻辑与布局分离。当前布局旁文件按图与节点 ID 保存坐标；分组、折叠和视口
  属于更完整的布局目标，首版前端持久化节点位置。布局不改变蓝图执行语义与摘要。
- 运行记录另行保存；不将当前状态、尝试计数或评分不断写回作者 YAML。

YAML 与图形编辑共用规范模型。已实现的前端文档层通过 YAML 语法树产生局部源码
补丁，保留未修改文本、无关字段与注释。条件保存拒绝覆盖外部修改，保留草稿供用户
明确合并。语义摘要从规范化数据计算，拒绝重复键、非有限数及不受支持的 YAML
特性。Python 规范化 codec 仍使用 `safe_dump`，作者编辑由独立前端文档层完成，
不使用该规范化输出。为避免浏览器与 Python 解释不同，图形层拒绝歧义数字写法和
YAML 1.1 directive；作者可在完整 YAML 视图修正，不会发生隐式图形重写。

### 3.1 当前 Blueprint 语法

根字段必填 `schema/name/entry/nodes`，可选 `inputs/outputs/subgraphs/limits`。
每图为 1–1024 个节点，最多 128 个子图定义。节点 ID 使用不超过 128 字符的
`[A-Za-z_][A-Za-z0-9_-]*`，显示标题与调用实例 ID 分开。默认预算也是允许的上限：

```yaml
limits:
  max_activations: 100000
  max_depth: 32
  max_parallel: 32
  timeout_s: 3600
```

作者可收紧预算。子图定义含 `entry/nodes`，可选 `inputs/outputs`，共享根图总预算。
所有节点可声明 `title/timeout_s`，非终止节点可声明 `on_success/on_failure`。

| kind | 必填字段 | 其他字段与语义 |
| --- | --- | --- |
| sequence | children | 顺序执行子作用域 |
| branch | condition、if_true、if_false | 条件为布尔值或有类型布尔引用 |
| parallel | branches、join | all、all_settled 或 any_success |
| retry | body、max_attempts、retry_on | 可选 recover，总尝试 1–100 次，错误码为显式大写标识符 |
| loop | body、condition、max_iterations | check 默认 before，也可 after；最多 10000 轮 |
| foreach | body、items、max_items | 有界顺序迭代，item_type 默认 object |
| subgraph | graph | 可选 inputs；输出由被调用定义显式导出 |
| evaluate | metric_id | 计算一次命名指标 |
| wait | metric_id、timeout_s | stable_ticks 默认 1，指标必须定义达标判据 |
| action | action | 完整既有 Action 配置，可选标量 bindings |
| motion | robot、motion | 既有 Motion 配置，可选标量 bindings；FluidMotion 另需 capture_group |
| coordinated_motion | motions、timeout_s | 每成员含 id、robot、motion；目前仅接纳无 solver 的 JointMotion |
| success | 无 | 当前作用域成功 |
| fail | code | 可选 message，显式错误码失败 |

独立 Motion 不使用伪造 Action 包装。FluidMotion 显式声明捕获上下文，因为它没有
可继承的 Action 运动上下文。Retry 当前没有延迟或退避字段，恢复通过子树表达，
重复执行不会自动撤销已有物理效果。

### 3.2 有类型的数据引用

```yaml
inputs:
  target_angle: {type: number, default: 0.25}
nodes:
  move:
    kind: motion
    robot: robot_a
    motion: {kind: joints, arm: left, joints: {joint1: 0.0}}
    bindings:
      - path: [joints, joint1]
        type: number
        value: {input: target_angle}
```

另有 `{from: {node: measured, output: passed}}` 与 `{local: item}`、`{local: index}`、
恢复作用域中的 `{local: error}`。形状类似引用的纯数据用 `{literal: ...}` 包裹。
类型包括 boolean、integer、number、string、object、array、null，整数可流向 number。
绑定路径只能替换现有标量叶，不能改变 robot、arm、solver_profile、Motion kind、
Action 配方、对象或资源选择器、外部 pose 来源。端口引用选择已声明输出，不支持
任意对象属性表达式。Evaluate 的 score/passed 仅在指标配置了对应映射/判据时可引用。
图 outputs 使用同一引用语法，值必须在成功出口可用。
`status/error/result` 是运行时保留输出名，根图与子图均不得覆盖。

## 4. Evaluator：原子指标与一次执行的评分

本节描述当前 v1 行为。平级 Action/Motion/Evaluation、多边并行、AND/OR 汇合及
可选报告，另见已实现的 [v2 Evaluation 与统一执行图契约](blueprint-evaluation-control.zh-CN.md)。
v1 保留本节行为，v2 通过 schema 版本显式选择。

Evaluator 的原子单位是评测指标。它读取必要事实，判断某项执行要求，返回误差、
是否达标或分数；多个指标按照明确规则构成一次执行的评分。事实读取是其计算所需
的内部依赖，不将 Evaluator 扩展成通用数据查询或控制服务。

### 4.1 指标与结果

首批可直接建立在公开场景事实上的指标包括：

| kind | kind 以外的必填字段 | 原始值与单位 |
| --- | --- | --- |
| position_error | entity_id、target: [x,y,z] | 世界位置欧氏误差，m；可选 link_id |
| orientation_error | entity_id、target: [x,y,z,w] | 最短四元数角误差，rad；可选 link_id |
| joint_error | entity_id、joint_id、数值 target、unit | 物理坐标绝对误差，m 或 rad，保留 winding |
| attachment | child entity_id、parent_entity_id、布尔 target | 实际关系是否存在，bool；可选 child link_id 和 parent_link_id |
| linear_speed | entity_id | 世界线速度大小，m/s；可选 link_id |

每次 `MetricResult` 分别记录：

- `value`：原始有限误差、速度或布尔关系值，不丢失物理含义；
- `unit` 与 `direction`：单位；当前数值指标为 lower，附着条件为 boolean；
- `passed`：按明确容差或附着目标判断，未配置判据时为 null；
- `score`：显式映射后的归一化分数，未配置映射时为 null；
- `validity`：valid、unavailable 或 invalid，另保留类型化 error；
- `evidence`：Run、generation、tick、仿真时间、sequence、单调采集时间、
  world/catalog/attachment revision 和 catalog digest。

例如误差为 `0.012 m`、通过阈值为 `0.010 m` 时，原始误差与 `passed=false`
都应保留。是否映射成 `0.4` 或其他分数必须由配置决定。
缺失或失效事实不得自动解释为不达标、零误差、零分或成功；
`value/score/passed` 均为 null，保留具体错误。

评测根必填 `schema/metrics/aggregate`，指标数为 1–1024。指标的 entity/link/joint ID
是权威场景身份；正式插件当前要求填写完整 ID，例如 `objects.payload`，不能把
`robot` 绑定别名当作自动展开的 `entity_id`。数值指标以 `value <= tolerance` 达标，
不声明 tolerance 时 passed 为空。容差必须非负。Pose 和速度指标固定使用 world
frame，配置没有 frame 字段，首版不做任意坐标系转换。评测四元数采用 xyzw，长度必须在 1e-4 容差内为 1，
q 与 -q 等价；这不改变既有 Motion 的四元数约定。离线验证不能确认场景身份存在。

```yaml
schema: mission-evaluation/1
metrics:
  placement:
    kind: position_error
    entity_id: objects.payload
    target: [0.5, 0.0, 0.2]
    tolerance: 0.02
    score: {kind: linear, full_at: 0.0, zero_at: 0.10}
aggregate:
  weights: {placement: 1.0}
  require_pass: [placement]
  missing: error
```

数值评分为 `clamp((zero_at - value) / (zero_at - full_at), 0, 1)`，配置要求
`0 <= full_at < zero_at`。Attachment 声明 child entity_id、parent_entity_id、
布尔 target，可选 child link_id 与 parent_link_id；评分显式使用
`{kind: pass_fail, pass_score: 1, fail_score: 0}`，依据实际关系是否符合 target，
包括显式 target=false 的情况；原始 value 仍表示实际关系是否存在。
Joint error 另需 joint_id、数值 target 和 m/rad unit，保留物理关节 winding。
位置/姿态误差需目标 xyz/xyzw；位置、姿态和速度可选 link_id。
只有完整场景已确认两个端点存在时，不存在的附着关系才是有效 false。
未实现的传感器或接触指标种类在接纳阶段明确拒绝。

### 4.2 采集与一致性

`scene.query` 的单次原子 `SceneStateSnapshot` 是上述场景指标的输入来源。
按需传感器指标未来通过显式授权的 `observations` 接入；不猜测不存在的传感器真值。
只读评测不创建控制 session，也不为了普通指标申请 planning capture。
entity 的资产根与 articulation 的 root link 必须明确区分，坐标系和单位必须匹配。

同一批评测使用一个快照，不能将多个时刻的 latest 值拼成原子证据。
不同指标可以计算同一份不可变事实，但评分样本和时间窗口状态不能共享行为缓存。
generation 改变或证据倒退时，旧结果失效；同 sequence 的矛盾证据与过期事实也拒绝。

SceneQueryEvaluationSource 使用公开 catalog/state 及一致性校验，默认最大事实年龄
为 0.25 秒，可由调用者配置。EvaluationService 不缓存成功尝试，report 对全部指标
只读一次快照；单次 evaluate 每次读取新快照。源绑定 Run/generation，reset 或 restore
后必须显式创建新源，不静默沿用旧 generation。
SceneQueryEvaluationPort 先订阅再检查当前状态，避免丢掉订阅前后的发布；所有
出口均关闭订阅。SceneDelta 只报告状态变化，静止场景可能没有 delta。
`stable_ticks > 1` 需要公开 observations 授权，它只提供 tick 通知，指标仍读取
完整 SceneQuery。最新快照可能跳过 tick，跳跃必须重置稳定计数；只累加相邻达标
tick。缺失/无效事实、丢帧、关闭、resync、generation 改变均显式报错。
等待不推进物理，也不以轮询 sleep 掩盖。

### 4.3 在线判断与最终评分

- `Evaluate` 节点计算命名指标，输出 `value/score/passed/evidence`。
- `Branch` 消费明确的布尔输出；分支本身不重新实现位置或姿态判断。
- `Wait` 在有界期限内按新事实重新计算指标，支持连续多个 tick 达标；不依赖任意
  时长的 sleep。
- `Retry` 的错误过滤与预算属于编排；如果恢复或下一次尝试依赖物理条件，仍调用
  同一指标实现。
- 最终 report 对配置的指标在明确边界评测，并记录聚合规则、权重、完整原始结果
  和证据。缺失指标不能悄悄缩小分母。
- 执行结果与评测结果分别记录：流程正常结束仍可能评测不达标。只有配置明确要求
  评测通过才能成功时，评测结果才决定 Mission 的最终成功出口。

aggregate 必填 `weights/require_pass/missing`，missing 只能为 error。权重必须为
正数，且只能引用显式配置 score 的指标；分母由配置固定。require_pass 中的指标
必须定义明确的通过判据。空 weights 产生 `score: null`，空 require_pass 产生
`passed: null`。两者都可为空：完整有效报告仍保留全部指标原始结果及已配置的
逐指标分数/判定，两个聚合字段为 null，含义是没有配置聚合规则，既不是零分也不是
默认通过。全部已定义指标仍需参与评测且有效，包括不在两份聚合选择中的指标。
指标缺失、重复、结果结构非法或混用事实基准均使报告无效，不得缩小分母继续评分。
有效报告可以是 `passed: false`；validity 表示证据可用性，不表示任务表现达标。

失败尝试中的指标可用于诊断，但不能被下一次尝试或最终评分误当作本次结果。
最终评分在声明边界重新读取一份一致快照。
状态键至少包含 execution、作用域调用、节点调用、循环轮次和尝试次数。

配置评测时，该边界是流程返回执行结果，包括显式失败和重试耗尽；随后在整次执行
剩余的总预算内重新采样最终报告。提前总超时、取消、致命代际变化或未知收尾状态
可能留下 `evaluation: null`。应结合终态与执行 `result` 值中的 `error.code`、
`error.message` 查看原因；插件最终清理失败还会体现在 `mission_outcome` 和
`terminal_error` 中。缺少报告既不是零分，也不是 `passed: false`，更不会将中断
执行变成成功。最终评分不会延长既有总预算、跨越事实代际或绕过收尾边界补造评测。

## 5. 控制流与执行状态

节点类型覆盖 Action、Motion、Evaluate、Branch、Wait、Sequence、Parallel、Retry、
Loop、ForEach、Subgraph、Success、Fail，以及显式同步运动组。
容器拥有其子执行实例，只有容器规则满足后才产生一个完成结果。

节点实例与蓝图节点定义分离。同一节点在循环或重试中有多个实例，每个实例具有
独立输入、结果、时间、证据和错误。迟到结果只能更新原来的实例，不能污染新尝试。

状态至少区分待派发、等待数据/资源、执行、取消中及成功/失败/取消终态。
超时包含明确来源：资源等待、评测等待、规划、控制、清理或全任务预算。
进度由权威状态产生，不以已发送命令或预计时长视为成功。

### 5.1 并行与资源

普通 Parallel 允许独立分支的真实执行时间重叠。
资源解析以公开 target descriptor 为依据，统一物理 entity、资源组与实际轴；另外
管理对象占用、求解器实例和需保持稳定的参考系等上层依赖。
一个节点需要的资源应整体获得，避免持有一半资源等待另一半的死锁。
冲突显式等待并受预算限制，不能依赖同 session 默认抢占来消除冲突。

直接运动前，Mission 将当前 SceneQuery 状态与其确切目录进行一致性校验。
控制轴名称通过各 entity 内唯一的 `JointDescriptor.authored_name` 映射到物理
`joint_id`，目录顺序可以与控制轴顺序不同。名称缺失、重名歧义或 SI 单位不一致
均在提交前拒绝。评测配置中的 `joint_id` 仍是显式物理 ID，不会隐式解释为
authored name 别名。

- `all`：所有分支成功才成功；遇到失败默认取消其他分支并等待清理。
- `all_settled`：等待全部终态，保留每个分支的结果；失败不能被统计丢失。
- `any_success`：首个成功触发其他分支取消，清理结束后才报告成功；全部失败则失败。

同 tick 完成的多个结果采用稳定顺序对账，保证调度与诊断可解释。
控制、规划及效果清理完成之前，容器不能沿成功或失败出口继续。

### 5.2 同步运动与规划边界

同步组以一个多轨道 `ControlChunk` 提交，轨道共享启动 tick 与时间轴；取消粒度为
整个组。当前编译器只接纳无 solver_profile 的直接 JointMotion，拒绝重复的
robot/group 组合；最多 16 个成员，配置的并行上限更小时取较小值。物理准备仍需
解析实际轴重叠、权限和控制器契约。
多个独立 solver 各自成功不等于机器人间互不碰撞。需要规划的同步组必须具备组合
轨迹的验证或协调求解能力，不能直接拼接静态规划结果并宣称安全。

当前 FastSim strict revalidation 比较完整规划世界。其他机器人持续运动可能令
独立规划分支返回 `CAPTURE_STALE`；该错误必须如实报告或在配置预算内重新捕获。
普通 Parallel 不能被静默变成串行或同步组，也不能忽略复验以追求表面并发。
若以后要求任意动态世界中的独立持续重规划，需要另行审计公共依赖证据能力；
发现必须改受保护底层时先报告最小改动并取得授权。

### 5.3 重试、取消、暂停与恢复

Retry 明确总尝试次数（包含首次）、可重试错误、恢复子流程和总预算。
新尝试前等待旧控制、效果与求解器结束，重新取得事实并检查前置条件。
已发生的抓取、attach、倒水等效果不会因重试而自动回滚。

取消沿作用域向子实例传播，随后排空底层操作并完成清理。传输断线不等于取消。
暂停派发属于 Mission；仿真 pause 属于 FastSim，界面与命令分别表达。
首版断点和单步采用节点边界，不承诺任意物理帧回退。

图 checkpoint 恢复已暂缓至后续阶段，尚未实现。目标契约要求在全图停止派发、活动操作收尾后的
全局静止边界创建 checkpoint。
续执行状态、事务步骤、现有公共 API 缺口及最小底层改动详见
[checkpoint 设计与底层必要性报告](blueprint-checkpoint.zh-CN.md)。完整能力需先获得
FastSim Core 公共接口变更授权，不能仅用现有节点快照和物理 `.fsc` 宣称恢复完成。
Mission 保存配套流程状态，并以 checkpoint identity、Plan/Blueprint digest 和
事实时间绑定物理快照。只有全部状态验证通过后才能恢复。
单个并行分支不得局部恢复整个物理世界；失败发布不能留下看似有效的半个 checkpoint。

## 6. 查询、调试与编辑器

Mission 通过版本化 `mission-control/1` 暴露自有上层 IPC，不访问 Core 私有对象。
默认使用权限受限的 Unix socket，Python 标准库即可实现。Server 或独立编辑服务
显式适配该协议，浏览器不直接持有仿真服务或私有对象。

所有请求携带 Run、插件实例、Plan digest、Blueprint digest 和 execution identity。
写命令还携带 command ID 与预期状态 revision；重放同一个命令不得产生第二次动作，
过期写入和身份不匹配明确拒绝。请求、连接、队列、返回值和等待时间均有上限。

协议覆盖分页节点快照、分页事件、由 revision/digest 固定的完整值分块、命令状态、
暂停/恢复派发、单步、取消作用域和
断点管理。命令超时必须区分未接纳与已接纳但尚未完成。
有界事件被淘汰后，客户端从同一 revision 的完整快照重建，不能仅根据末尾日志猜测。

插件关闭前持久化最终结果；关闭后不保留逃离 Host 生命周期的后台监听任务。
离线编辑器明确没有实时运行数据，不生成假的进度、分数或成功状态。

[已实现的编辑器](../../editor/README.zh-CN.md) 包含节点库、React Flow 控制连线
画布、节点/完整 YAML 属性编辑、同文件评测配置、校验诊断、独立布局，以及已有
执行的运行面板和本地历史报告查看。节点可以创建、删除、拖动和连接，文档修改
支持撤销/重做。子图可以创建、选择、调用与删除，仍被调用的定义不能删除。
容器成员可在属性面板调整顺序；类型化数据引用通过 YAML 编辑。专门的图形复制与容器折叠
交互尚不属于首版前端。运行事件与资源值可检查，但其单调事件时间不是物理控制 tick。

运行视图绑定实际执行身份，编辑草稿独立；画布断点要求摘要匹配且调用路径唯一。
命令响应表示接受，完成状态由 snapshot/events 确认。单步选择真实 ready invocation，
暂停阻止后续派发并等待活动操作收尾。离线编辑不伪造运行状态或评分。编辑器连接
已有 Run，不启动新 Run、不恢复 checkpoint，也不能保证在首个节点前接入。
浏览器验收范围见第 7 节。

历史视图通过本地文件选择器读取既有 `mission-execution/1`，不新增 HTTP 接口，
不根据事件路径自动打开文件。切入历史视图会断开实时轮询，返回后显式重新连接。
独立线程保留原始 JSON 字节，按需校验值摘要，分别展示执行状态、Mission 最终结果、
指标原始值和分数。可选发布事件核对整文件摘要、大小及完整身份；匹配不认证事件
来源。没有独立值摘要的文件片段单独标记，事件淘汰不被展示成完整时间线。
文件、值、元数据分页、待处理请求和超时的读取上限见编辑器文档。

### 6.1 本地编辑器桥接服务

不依赖前端即可启动已实现的桥接服务：

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.editor_server --workspace ./missions --runs ./run-artifacts
```

两个根目录必须存在。可选 `--assets ./editor-dist` 提供可信的已构建前端；没有 assets
时只显示服务已运行。默认在 127.0.0.1 选择临时端口，也可指定 `--port`。启动 URL
fragment 含随机 session token；前端读取并清除浏览器历史中的 fragment，在标签页
session storage 中保留以支持刷新，并在 API 请求发送 `Authorization: Bearer <token>`。
bridge 不将 token 写入文件、cookie、query 或访问日志。Host 必须为本次服务地址，
存在 Origin 时必须匹配；不启用 CORS。
桥接服务用于可信的本地前端资产，不用于公开网站托管。
从包目录启动时，通过 `--assets ./editor/dist` 提供构建文件。CSP 仅以
`style-src-attr 'unsafe-inline'` 放行元素级内联样式；脚本和样式文件仍只允许同源，
不启用内联脚本、`eval` 或内联 style 块。

API 使用严格、有大小/深度限制的 UTF-8 JSON 对象，拒绝重复键、非有限数与未知字段。
成功返回 `{ok: true, result: ...}`，传输或文件错误返回 `{ok: false, error: {code,
message, details}}`。配置校验失败是正常校验响应，其中 `result.valid: false` 并含
编译诊断。

| 端点 | 请求与结果 |
| --- | --- |
| GET /api/document?path=relative/task.yaml | 原文 text、相对 path、原始字节 SHA-256 etag 与 HTTP ETag |
| PUT /api/document?path=relative/task.yaml | `{text, expected_digest?}`，必须携带带引号 If-Match 或匹配 expected_digest；新文件要求 If-None-Match: * |
| GET/PUT /api/layout?path=relative/task.yaml | 同一契约，独立读取/保存 relative/task.yaml.layout.json，布局文本必须是严格 JSON 对象 |
| POST /api/validate | `{text, evaluation_text?}`，复用离线 CLI 的校验报告，不写临时文件、不解析外部资产 |
| POST /api/control | `{socket, identity, method, params, request_id}`，仅转发一次公开 MissionControlClient 请求 |

保存逐字节保留提交原文，不重新序列化 YAML；允许保存尚有错误的草稿后单独校验。
注释语法树编辑、撤销/重做和图形往返由前端负责。浏览器用例覆盖画布/源码保留、
校验与文件/布局往返。旧摘要返回 HTTP 409，缺少
保存前置条件返回 428。服务内保存串行化，遵守 advisory 文件锁，在替换前重新
检查内容与 inode，使用 fsync 的同目录临时文件和原子 rename；新建采用原子
create-if-absent。普通文件系统没有按内容摘要执行原子 CAS 的机制，不遵守文件锁
的外部写者仍可能在最后检查与 rename 之间竞争，因此不宣称分布式编辑无冲突。

文档/布局路径相对于固定的 workspace 根。作者文档必须以 `.yaml` 或 `.yml` 结尾，
布局路径追加 `.layout.json`。相对路径最多 4096 个 UTF-8 字节，拒绝绝对路径、上级
跳转、符号链接、硬链接文件和特殊文件；目录通过授权根的文件描述符逐级打开。
静态资产有独立的 assets 根，仅允许 `.html/.js/.css/.svg/.png/.jpg/.jpeg/.ico/.woff/.woff2`。
IPC socket 路径相对于已授权的 runs 根，必须属于当前用户、权限为 0600，且只有一个
目录项；连接前固定其 inode。安全 socket 代理要求 Linux `O_PATH` 和 `/proc/self/fd`；
已启动的服务若缺少这些能力，控制请求返回 `SOCKET_PLATFORM_UNSUPPORTED`。
桥接层不发现私有 plugin 对象，也不启动 Run。调用者提供全部五项控制身份，只允许
`snapshot/events/value/command/command_status` 方法。

command ID、预期 revision 和 request ID 原样透传，不自动重试写命令。IPC 响应丢失
时保留公开客户端的 `CONNECTION_LOST` 与 `outcome: unknown`，不取消已提交命令；
调用者通过原 command ID 查询 command_status，不另造命令 ID 重发。幂等、命令收尾、
过期 revision 拒绝和值分页由公开 Mission 控制运行时负责。
`REVISION_CONFLICT` 返回 HTTP 409，并保留原始类型化错误码。

| 边界 | 默认限制 |
| --- | --- |
| 活动 HTTP 连接 | 16 |
| 完整 HTTP header 块 | 16 KiB |
| HTTP 请求 body / 响应 body | 各 12 MiB，按编码后的 body 字节计算，包含 JSON 转义 |
| 作者文档 / 静态资产 | 每文件 8 MiB |
| 布局旁文件 | 1 MiB |
| HTTP JSON 嵌套 / 遍历条目 | 深度 32 / 100000 个条目，包含对象的键和值 |
| HTTP header 加 body 读取 / 响应发送等待 | 每阶段 5 秒 |
| HTTP 关闭前等待请求任务的宽限 | 15 秒，已提交文件操作仍需排空 |
| 公开 IPC frame / JSON 结构 | 256 KiB / 深度 32 / 10000 个节点 |
| 公开 IPC 连接 / 待完成命令 | 16 / 32 |
| 公开 IPC 读取 / 命令等待 | 各 5 秒 |

`EditorLimits` 支持显式 Python 配置：header 最大 64 KiB，请求/响应/文件上限各不超过
16 MiB，布局上限不大于文件上限，最多 64 个连接，正且有限的超时最多 60 秒。
HTTP JSON 结构预算固定。CLI 只暴露根目录、assets 和 port，不提供上限覆盖参数；
离线 YAML 验证仍独立限制为 8 MiB。超限请求或文件在写入前拒绝，保存确认响应过大
也在替换前拒绝。关闭时停止接纳新连接，并在关闭根描述符之前排空已提交的文件工作；
卡住的操作系统 I/O 不能视为已取消，活动物理命令继续由 Mission 运行时拥有。

## 7. 离线 CLI 与验收

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/single-robot-parts.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/multiple-robots.yaml --json
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate task.yaml --evaluation metrics.yaml --json
```

输入可以是独立蓝图、Scenario 正文，或者含 scenario.behavior.task 的 Run/配置片段。
内嵌评测与 `--evaluation` 互斥，引用但未提供指标定义是错误。严格 YAML loader
拒绝重复键、anchor/alias、显式 tag、非 UTF-8 和超过 8 MiB 的文件。验证不加载
外部 pose、不打开求解器或物理服务，也不替代完整 FastSim Run 的配置验证。
退出码为：0 表示离线编译有效，1 表示配置无效，2 表示命令用法错误。
`--json` 输出 mission-blueprint-validation/1，包含 code/path/message/source 诊断、
蓝图摘要、可选评测摘要、包含评测策略的 Mission 总摘要和验证范围；
physical_validation 始终为 false。阈值改变会改变总摘要，即使图摘要没有变化。
两份示例覆盖单机器人不同部位和多机器人并发、指标分支、重试/恢复与评分；
示例身份和关节目标仅供编写参考，未经物理标定或运行验收。

十九项浏览器验收已通过。十一项作者用例走真实 HTTP bridge，覆盖注释与文件往返、
外部写入冲突、节点连线及布局、未保存草稿、同文件评测持久化和子图管理，以及按
作用域保留未应用节点参数、源节点冲突与删除、打开失败保留及草稿总预算。四项运行
用例走公开 Unix IPC 和真实 Mission 派发器，覆盖单步、取消、恢复、收据、摘要
不匹配、131 实例完整快照、事件淘汰重建，以及切入历史时断开而不发送命令。
四项历史用例读取真实 Runtime 导出和 EvaluationService 计算结果，覆盖 Worker、
分页、原始数值、发布事件匹配、篡改与过大元数据拒绝，以及取消后没有评测时保留
原因且不显示分数，均不发 API 请求。
实时测试 fixture 预先暂停派发器，不等于为 Run 启动器增加了启动即暂停选项。
原十九项及新增五项 v2 测试均不启动物理仿真器。v2 用例覆盖多边与注释往返、独立
评测、逻辑截止配置、真实运行时 OR 取消及冻结 v2 图的历史查看。
全部 24 项浏览器测试、130 项前端模型/传输测试、类型检查与构建通过。

当前并发测试证明的是编排及注入的公开接口契约：独立分支在任一分支结束前完成提交，
使用唯一 invocation/chunk/track 身份，并在释放资源前完成取消收尾。同步运动测试
检查一个 chunk 内具有匹配的多轨时间轴。这些测试使用受控服务替身，其中的 tick
值不是仿真器验收证据。独立的[三组原生 GPU 验收](blueprint-native-acceptance.zh-CN.md)
已验证同机器人不同部位、双机器人并行及单 chunk 双轨同步。前两组使用两个实际
chunk 在相同物理 tick 的 apply 帧证明重叠，第三组每个实际帧同时含两条轨道。
本次采集没有取得 `accepted_tick/started_tick/finished_tick`，不能将首末 apply
tick 冒充这些字段。通过范围限于直接 JointMotion 和指定关节误差评分，其他 Motion、
恢复路径与传感器指标仍需要各自的物理证据。

| 要求 | 完成证据 |
| --- | --- |
| 完整设计 | 本文及同等内容英文版，实际 schema/CLI/API 与实现一致 |
| YAML 与图形双向对应 | 真实编辑器往返用例，注释/外部修改/布局摘要测试 |
| 所有已有 Action 配方与 Motion | [139 项兼容性用例](../../tests/blueprint/test_recipe_compatibility.py) 覆盖全部 24 种 Action 配方和 7 种 Motion 的编译与接纳，保持配方顺序、参数与既有拒绝语义；属于契约验证，不代表每种配方均通过物理验收 |
| 分支、循环、子流程 | 成功、拒绝、边界与数据作用域测试 |
| 重试恢复 | 次数/总预算、非重试错误、清理失败和迟到结果回归测试 |
| 两类并发 | 同机器人不同资源、不同机器人在实际 control tick 重叠的证据 |
| 资源冲突 | 不抢占、不死锁、等待原因与预算测试 |
| 原子指标 | 已知事实的误差/阈值/分数、无效事实、单位与坐标系测试 |
| 一次执行评分 | 同基准报告、权重、缺失指标、失败尝试隔离与终态测试 |
| 节点调试与重连 | 真实 IPC/HTTP、版本冲突、幂等、断连和快照恢复测试 |
| 生命周期 | prepare/start/stop/close 及取消/超时后无资源与任务残留 |
| 安装与质量 | 受影响包 pytest/Ruff/mypy/构建检查，全部在 isaac6 中运行 |
| 真实场景 | 可用环境中的运行证据；未运行项明确记录，不能用纯单元测试替代 |

按这些要求逐项核验后才能宣称完整蓝图已经实现。浏览器验收只证明实际覆盖的编辑器
能力，不能替代暂缓的 checkpoint 工作或物理验收，也不能证明未测试的编辑器、
adapter 或评分路径。
