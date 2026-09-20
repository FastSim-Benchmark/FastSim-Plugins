# Mission Blueprint 编辑器

[English](README.md) | [简体中文](README.zh-CN.md)

此前端通过包内的本地 HTTP bridge 编辑 Mission Blueprint YAML，支持离线编写，
并通过公开 `mission-control/1` 协议连接已有的 Mission 执行。它不创建或启动新的
FastSim Run，不恢复 checkpoint，也不修改正在执行的冻结 Blueprint。

编辑器包括节点库、控制连线画布、节点/YAML 属性编辑、校验诊断、独立布局和运行
面板，以及本地历史报告查看。配置与运行时的权威契约见 [Blueprint 设计](../docs/design/blueprint.zh-CN.md)。

画布采用石墨灰与青绿色主题，连线为三次贝塞尔曲线。已连接运行的节点通过边框显示
状态；“定位执行节点”以可读比例定位活动节点，没有已连接的活动节点时禁用。
断开后保留过期状态标签，移除实时边框。左侧物理节点只提供 Action；关节、位姿、
导航、附着和流体必须按已注册的 Action 配方在 `action.motions` 内配置。
校验以 `ACTION_REQUIRED` 拒绝直接 `motion`、`coordinated_motion` 节点，
编辑器也不提供创建入口。`revolute_door` 放在 `move` Action 内，支持可选的另一只手 EE 目标。启动仿真器
仍通过终端中的 Run 公开启动入口完成，编辑桥接服务连接其发布的控制 socket。

## 构建与启动

在本 `editor` 目录执行。Node/npm 与 Python 都使用工作区的 `isaac6` 环境，
该环境应已能导入 Mission 包。前端要求 Node.js 22.12 或更高版本。

```bash
conda run -n isaac6 npm ci
conda run -n isaac6 npm run build
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.editor_server --workspace /path/to/missions --runs /path/to/run-artifacts --assets ./dist
```

将两个示例路径替换为已经存在、且允许本次会话访问的目录。`--workspace` 限定作者
文件及其布局文件的范围，`--runs` 限定已有执行的控制 socket 范围；离线编辑时也需
提供这两个目录。`--assets ./dist` 提供构建后的前端。可选 `--port` 指定端口，
省略时 bridge 自动选择空闲的回环端口。

打开 bridge 输出的启动 URL。URL fragment 中包含本次会话的新 token；前端会从
浏览器历史中移除该 fragment，并用 Bearer 授权 header 发送 token。该 URL 只供
本机使用，不应放入文档、截图、issue 或聊天。重启 bridge 会生成新的 token。

使用同一 `127.0.0.1` origin 提供的前端。独立开发服务器或直接在浏览器打开静态
文件不能替代已授权页面，bridge 不启用 CORS。CSP 允许画布所需的元素级内联样式，
脚本与样式文件仍只允许同源加载，不启用内联脚本、`eval` 或内联 `<style>` 块。
请使用支持 CSP `style-src-attr` 的现代浏览器。

## 编写与校验

1. 输入 workspace 内相对路径后点击“打开”，或将初始草稿保存在新路径。改变路径
   会切换为新建/另存目标。
2. 从节点库添加节点，选中后修改显示名称、应用节点 YAML、设为入口，或在处理
   必需引用后删除节点。
3. 从具名输出端口拖向目标节点的输入端口，修改控制关系；选中边后删除可移除该
   关系。列表边标签显示执行顺序，属性面板的上下按钮可调整容器成员顺序；调整
   并行分支的顺序不会将其改为串行。数据引用使用既有的类型化 YAML 语法。
4. 拖动节点或点击“整理布局”。“＋ 子图”创建定义，作用域标签切换主图和子图。
   “子图调用”节点通过属性下拉框选择定义。“删除子图”会拒绝仍被任意节点调用的
   定义，包括尚未接通的草稿节点；创建与删除都可撤销。名为 `root` 的子图与主图
   保持区分。子图的类型化输入和输出在 YAML 中声明。
5. “YAML”编辑完整作者文件，撤销/重做作用于文档修改。“评测配置”编辑同一文件
   中的指标与评分规则，先“应用评测配置”，再校验和保存。独立蓝图首次添加评测
   时会包装成含 `behavior.task` 与 `evaluation` 的 Scenario，可撤销恢复。
   切换视图会保留未应用输入；未应用时不能直接校验或保存。已有 Run/Scenario 的
   评测按字段局部更新，保留未修改内容的注释。
6. 点击“校验”，查看诊断路径后“保存 YAML”。校验不会保存草稿。发生外部写入
   冲突时，比较服务器文本与保留草稿，明确选择合并内容后再次保存。

未应用的节点 YAML 按作用域和节点 ID 保留，切换节点不会丢弃输入；相同节点的
快捷属性暂时禁用。保存、校验与离开页面都会检查这些输入。完整 YAML 或撤销操作
改变了原节点时，界面保留草稿并要求明确比较、重新载入；节点被删除后也可在
“未应用的节点参数”清单中查看原文，撤销恢复或明确放弃。只有成功打开新文件后，
才清空已确认替换的草稿。全部节点草稿及其比较基线合计限 8 MiB，超限拒绝新输入，
保留先前内容。

作者文件可以是独立的 `mission-blueprint/3`、Scenario，或在
`scenario.behavior.task` 中含 Blueprint 的完整 Run。可选指标定义放在
`scenario.evaluation`。Action 节点内部保持既有的 `name/type/robot/motions`
配置契约。

图形操作修改 YAML 本身。容器成员和具名后继字段决定控制边，布局不决定执行语义。
前端文档层应在局部修改时保留无关文本与注释。源文件、当前草稿、已保存文本和所连接
执行的冻结 digest 是不同状态。

图形编辑器拒绝 YAML alias、anchor、自定义 tag，以及可能在 Python 和浏览器
产生不同含义的标量写法。数字使用普通十进制，日期或看起来像数字的文本 ID 应加
引号。不支持的源文本仍可在 YAML 视图检查；解析失败时不会进行图形重写。

校验通过 `POST /api/validate` 调用 Python 编译器，错误应同时查看诊断 code 与
文档路径。校验通过只说明 Blueprint 和指标语义成立，不代表完整 FastSim Run 已
验证，也不会解析机器人或关节身份、准入物理能力、加载外部 pose 资源，或证明碰撞
安全和执行成功。

文件使用 workspace 内相对 `.yaml` 或 `.yml` 路径，父目录需已存在。读取返回作者
原文与 ETag，保存以该 ETag 为前置条件；无效草稿也可保存。`DOCUMENT_CHANGED`
冲突不会覆盖外部文件，应保留草稿并重新读取、比较后决定保存内容，不应自动换用
新 ETag 重试。

布局单独保存在 `<document>.layout.json`，使用自己的 ETag。YAML 与布局分别保存，
其中一个成功时另一个仍可能冲突。bridge 当前不提供文件树发现、目录创建、重命名
或删除接口。

## 连接已有执行

通过既有公开启动器启动 Run，并配置
`plugins.mission.config.blueprint.control_enabled: true`。Mission 会发布含
`identity` 与 `socket_path` 的 `mission.blueprint.control` 事件。identity 中的
`run_id/plugin_instance/plan_digest/blueprint_digest/execution_id` 必须来自
同一次执行。

打开“运行调试”，粘贴控制事件、填写相对 socket 路径，并确认两者指向同一
endpoint。连接后可以选择真实节点 invocation，检查输入、实际参数、资源等待和
输出。大值按需分片读取，校验 SHA-256 后才显示。面板保留有界的事件与命令列表，
断开后会把最后收到的快照标明为旧状态。

节点快照按同一 revision 完整读取，面板每页显示 100 个实例，画布使用完整结果。
读取期间版本变化最多重新开始两次，总预算为 30 秒、10 万实例、累计 128 MiB。
无法完成时保留上一份完整快照，不显示混合版本。运行持续变化时，可用最新读取的
版本请求暂停或取消，再刷新。事件被淘汰后，完整重建成功才推进游标并清空不连续
时间线。共享子图无法唯一确定运行作用域时，不猜测画布断点位置。

HTTP bridge 接收相对于其 `--runs` 目录的 socket 路径，事件中的绝对
`socket_path` 不能原样提交。连接需显式提供信息，bridge 不自动发现执行，也不从
作者 YAML 推测身份。Unix socket 代理要求 Linux `O_PATH` 与 `/proc/self/fd`；
socket 必须归当前用户所有，权限为 `0600`。

暂停派发阻止新节点启动，活动操作会继续收尾至稳定边界。恢复允许后续派发。单步
选择当前真实的 ready invocation，且要求派发器已暂停并空闲。取消可以针对整次执行
或一个活动作用域。断点操作替换完整的作用域节点 key 集合。这些操作均不重写作者
YAML，也不会回退物理帧。

控制 endpoint 在运行前一刻发布，浏览器接入不能保证在首个节点前暂停。当前
Blueprint settings 没有初始断点或启动即暂停选项。

命令响应表示已经接受。当前 `command_status` 返回原始收据，暂停、单步或取消何时
生效仍需观察 snapshot 和 events。如果响应丢失，应保留原 command ID 并查询状态，
结果未知时不要生成新 ID 重发。revision 冲突要求先刷新状态，再进行新的用户决策。

运行显示必须来自已有证据：指标原始 value、归一化 score、passed 与 validity
分别呈现，未知信息不能变成零或 false。Mission 事件时间表示调度与 invocation
生命周期，不是权威物理控制 tick。修改后的草稿不能冒充当前执行的定义。执行
endpoint 关闭后，可用“历史报告”读取既有 Run 生命周期产生的最终 `execution.json`。

## 查看历史报告

1. 切换到“历史报告”，通过文件选择器选择 Mission 写出的原始 `execution.json`，
   保留其原始字节，不使用重新格式化的副本。切换时会
   断开实时轮询；返回画布后需要重新连接。它不会向 Mission 发送暂停或取消命令。
2. 可先粘贴同次执行的 `mission.blueprint.report` 发布事件。读取器核对完整身份、
   文件字节数与 SHA-256；修改事件后，点击“按当前发布事件重新读取”重新核对。
   未提供事件时会明确标记为本地文件身份声明。匹配提供的事件不等于认证事件来源。
3. 查看执行状态、Mission 最终结果与最终评测；它们分别显示，缺少评测不显示为零分。
   节点实例和保留事件每页显示 100 条。早期事件被淘汰时，界面明确标出保留区间。
4. 按需读取实际输入、节点输出、冻结定义和作者输入。带独立值摘要的内容在校验成功
   后才显示，保留原始 JSON 数字与文本；只有文件片段证据的内容会单独标记。
   “关闭历史报告”释放文件及解析线程。

配置评测时，流程返回执行结果后会在剩余总预算内重新采样最终报告，包括显式失败
和重试耗尽。提前总超时、取消、致命代际变化或未知收尾状态可能留下
`evaluation: null`。应查看终态和执行结果的 `error.code`、`error.message`；插件
最终清理失败还会记录在 `mission_outcome` 与 `terminal_error` 中。缺少评测表示
没有最终报告，不能解释为零分或不达标。评分不会延长执行预算、跨越代际或绕过收尾
边界补造结果。

文件只在浏览器的独立线程中读取，不上传到 bridge，不按发布事件路径自动读取文件，
也不提供历史执行控制或 checkpoint 恢复。历史记录不能用来判定仍未知的实时命令
收据。报告只读视图隐藏作者属性和运行控制，保留作者草稿。

读取器接受现有 `mission-execution/1` 产物，限制文件 128 MiB、单值及值目录总量
64 MiB、节点 10 万个、保留事件 1 万条、JSON 深度 128、发布事件 64 KiB。
冻结定义等文件片段另计，总量最多 128 MiB，单片段仍限 64 MiB。
标题元数据或单页节点/事件返回内容最多 1 MiB。每次读取请求总预算为 30 秒，最多
32 个待处理请求；值读取串行处理，关闭文件或请求超时会终止解析线程。超过上限会
明确拒绝，原始 Run 产物不受影响。

## 传输上限

bridge 默认允许最大 8 MiB 作者/静态文件、1 MiB 布局文件和 12 MiB 编码后 HTTP
body。运行查询有界分页：节点和事件每页最多 200 条，值每页最多包含 32 KiB
规范 JSON 字节，以 base64 编码。事件已超出保留范围时，需重新读取 revision
一致的 snapshot。编辑器与其他 bridge 客户端受相同上限约束。

## 前端检查

```bash
conda run -n isaac6 npm run check
conda run -n isaac6 npm test
conda run -n isaac6 npm run build
conda run -n isaac6 npm run test:e2e
```

浏览器测试要求可用的 Playwright 浏览器。如已安装 Chrome，可直接使用而无需
下载另一个浏览器：

```bash
conda run -n isaac6 env PLAYWRIGHT_CHANNEL=chrome npm run test:e2e
```

其 fixture 使用真实 HTTP bridge、Unix 控制传输与 Mission 派发器，在临时目录中
运行仅含控制节点的图；历史报告案例通过实际 Runtime 导出及 EvaluationService
计算生成文件。这些测试验证作者编辑、报告读取与接口行为，不启动物理仿真器，也
不验收真实机器人运动。

## 具名出口与汇合

打开 `mission-blueprint/3` 文件，或在节点库选择 **新建蓝图**。新草稿支持撤销；
旧格式明确拒绝，请先离线转换。平铺图支持独立文件和嵌入 Scenario/Run，并沿用独立布局和文件冲突保护。

Action、Evaluation 提供成功和失败出口，Switch 提供具名条件、默认和失败出口。
拖线会在源节点 `next` 的出口列表中追加目标，触发出口时所有目标并发激活。属性面板的连接控件执行相同操作，
并支持按稳定 ID 删除单条边。原有容器的成员、body 等结构连线仍可单独编辑；结果出口
与这些结构关系分开。Python 编译器检查出口是否可达、归属是否合法和控制流是否有界。

Join 为每个分支完成槽显示独立输入手柄。在属性中设置 AND 或 OR、选择分叉来源出口、
添加或删除输入槽。直接成功与互斥恢复路径可以进入同一个槽，真正并行的两路不能合用。
对于分支节点尚未接出后继的简单扇出，**添加 AND 汇合** 或 **添加 OR 汇合** 会自动
创建 Join、推导 fork/inputs 并写入汇合连线。已有恢复链时需明确连接各路的完成节点。
画布直接显示当前汇合模式。OR 取消与收尾由实际运行时负责；已取消实例也保留显示。

Evaluation 与 Action 平级，Motion 只允许定义在 Action 配方内部。模式控件可选 `measure`、`check`、`await`、`maintain`，
指标 ID 引用独立的 `scenario.evaluation` 目录。切换为 `await` 时，若未声明截止关系，
会提供可编辑的初始 `stable_ticks: 1`、`timeout_s: 5`。`maintain` 必须明确选择完成边界。
生命周期属性编辑 `stop_when: {node, event: settled, boundary: logical_completion}`
与 `ready_after`；画布以虚线展示它们，和成功/失败控制线区分。通过属性修改这些关系。
它们不改变普通 AND 的含义，也不保证最后一个物理 tick 的评测；不支持的物理截止
策略会明确校验失败。

`mission-evaluation/2` 可只定义指标目录，不强制最终评分。省略 `report` 时不生成最终
分数；显式报告配置包含 `boundary: execution_end`、非空 `metrics` 选择和 `aggregate`
规则。评测编辑器保留两种指标目录格式及未改变的注释。`measure` 读取测量值，
即使未达标也返回测量成功；需要用通过条件决定执行成败时选 `check`。旧节点类型拒绝。

实时面板与历史报告通过已有控制与文件契约读取 的实际节点实例、评测输出、汇合
赢家及已取消分支。实例详情显示返回的 `domain_id`，用于区分 fork/attempt 激活。
冻结 定义与连线从原始 artifact 读取。只有指标目录的执行不会被自动解释为已有评分。

## 检查点节点与回边编辑

节点面板支持 `checkpoint`，属性面板可选择保存或恢复。只有恢复操作显示
`max_restores`（默认 3）和 `exhausted` 出口。出口可以连回自己或前面的节点；
删除 `retry`、`loop` 类型，由服务端校验分支、容器边界和激活预算。
这些操作编辑 YAML，不发送即时 checkpoint 恢复命令。
参见[配置契约](../docs/design/blueprint.zh-CN.md)。

蓝图节点可以声明可选的 `after` 完成依赖。普通节点完成后直接转发；候选入口节点通过 `feedback: true` 声明反馈职责，成功完成后确认所属 `choice` 分叉。属性面板支持编辑节点反馈标记，完成依赖显示为虚线；创建或切换 choice 汇合时同步更新候选入口标记。连线仍写在节点内的 `next`，不再提供事件选择项。参见[流程契约](../docs/design/blueprint.zh-CN.md)。
