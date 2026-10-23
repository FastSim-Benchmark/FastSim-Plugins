# YAML 原子任务在线评测、实时画面和批次交付

本功能在 `fastsim_plugin_mission.evaluation` 内实现，通过已有的只读
`plugin://fastsim/mission-evaluation@0.1.32` 接入。模型继续由 `plugins.model` 控制。
评测器只读取公开 `scene.query` 和配置的 `observations`，不运行专家动作，不创建控制会话。

## 安装与启动

使用具备对应 FastSim Core、场景后端、Model Adapter、Transport 和模型服务的 Python 环境。
批次启动器使用与发布版本锁一致的 FastSim Core 公开接口。安装本仓库 Mission 包及媒体依赖：

```bash
python -m pip install './packages/fastsim-plugin-mission[evaluation-video,evaluation-dashboard]'
```

需要直接下载S3/OSS输入文件时，再加上 `evaluation-oss`。
页面结果图使用本机Chrome/Chromium；没有安装时执行 `python -m playwright install chromium`。

视频导出需要系统可执行文件 `ffmpeg`、`ffprobe`。中文结果图和视频推荐安装 Noto CJK 字体。
模型、检查点、归一化配置、机器人资产及模型服务地址保留在原模型运行配置中。
评测配置不会转换模型的动作语义，也不会下载模型权重。

默认一条命令启动评测和实时页面：

```bash
fastsim-mission-evaluate run ./evaluation-batch.yaml
```

也可用 `python -m fastsim_plugin_mission.evaluation.batch_cli` 代替命令入口。
页面默认 `http://127.0.0.1:8766/`，每0.5秒读取最新状态和三视角等配置相机画面。
启动器打印 `LIVE_DASHBOARD` 地址；页面进程在批次结束后继续运行，下次批次自动切换到新结果。
已有正在运行的批次时拒绝抢占其页面；端口被其他服务占用时明确报错，可用 `run ... --port 8767`。
查看历史批次可独立执行 `fastsim-mission-evaluate serve ./old-results --port 8767`。

每条轨迹结束自动生成该条的 `episode-NNN/dashboard.png` 和 `dashboard.html`；批次结束保存根目录
同名文件。图片与实时网页共用同一个HTML模板，包含相机、逐原子评分、判定、累计成功率和逐条结果。
离线页面内嵌当时的JSON、源YAML、解析配置和相机JPEG，打开时不会继续拉取实时接口。
页面的“产物”列可打开各条图片、离线页面和视频。旧的 `summary.png` 简版汇总图同时保留。

`dashboard.enabled`、`dashboard.export_image` 默认都是true，`dashboard.port` 默认8766。
`dashboard.browser_executable` 可指定浏览器路径，`dashboard.browser_sandbox` 默认true。
内核不支持浏览器BPF沙箱的受限容器可显式设为false；该设置只用于临时离线图片渲染进程，
渲染器阻断HTTP/HTTPS资源请求。启动前会检查真实浏览器是否能生成PNG，避免推理结束后才发现缺少渲染依赖。

## 路径配置

示例见 `examples/evaluation-batch.example.yaml`。所有相对路径相对于批次配置文件。

| 字段 | 读取用途 |
| --- | --- |
| `project` | 现有 FastSim 项目、资源索引和可信资源根目录 |
| `output_directory` | 本批全部结果；首次运行不能复用已有批次 |
| `episodes` | 按顺序推理的数据；条数取列表长度，不固定为20 |
| `episodes[].id` | 样本身份，批次内必须唯一 |
| `episodes[].run_yaml` | 已接通模型服务的完整仿真配置；保留模型、相机和动作设置 |
| `episodes[].source_yaml` | 定义评测原子任务或源 Mission 行为图的 YAML |
| `episodes[].robot_manifests` | 机器人组件 YAML，用来把虚拟夹爪帧解析到真实 owner link |
| `episodes[].duration_s` | 本条仿真时间预算，实际截止时间为此值与300秒中的较小者；与墙钟推理时间分开 |
| `episodes[].initial_snapshot` | 可选，FSR第0帧导出的完整初态JSON；当前提供UniRoboSim初始化恢复 |
| `episodes[].static_entities` | 初态JSON中由运行YAML设置位姿的静态物体；不得有非零初始速度 |
| `episodes[].fsr` | 可选，原始FSR的URI、缓存路径及SHA256，用于输入身份和完整性审计 |
| `cameras` | 显示名称到公开RGB观测通道的映射；数量和通道可配置 |
| `dashboard` | 自动页面、端口、完整页面结果图和浏览器渲染设置 |
| `physics_hz`、`capture_hz` | 与运行配置匹配的物理频率和采集频率；默认示例60/30Hz |
| `scoring.grasp_overrides` | 显式覆盖所有抓取原子的稳定性参数；未填写时采用原有默认值 |

文件字段支持本地路径，也支持 `{uri, local, sha256}`：已有缓存用 `local`，仍保留远程URI。
没有本地缓存的 `s3://` 文件使用 boto3 读取，凭据来自环境的标准凭据链；不把密钥写入配置或代码。
可选 `s3_endpoint` 指定兼容S3端点。配置中提供SHA256时必须逐文件匹配。
FSR不是完整任务YAML的替代品。若数据发布者提供FSR与源配置的关联清单，先按URI和SHA256
确定相应源YAML，再填写 `source_yaml`。不得从专家后续动作生成模型控制命令。

`initial_snapshot`只在世界构建时恢复一次，早于模型观测；初始化和评测是不同职责。
其他后端可直接在 `run_yaml` 中提供初态。机器人、资产索引和模型运行配置由调用工程提供。

## 原子任务如何确定

优先读取源YAML中的 `evaluation.atomic_tasks`。可声明任意数量的以下类型：

- `grasp`：物体相对真实夹爪link的运动稳定性。
- `place`：物体根位置到世界坐标目标的三维距离；当前通用规则不以朝向、开爪或稳定等待作为达标条件。
- `metrics`：组合已有Mission物理指标，包括位置、朝向、关节、附件和速度等。

`examples/atomic-tasks.example.yaml` 给出显式声明。原子ID必须唯一，`after` 只能引用前面已声明的原子。
未知类型、缺少目标、歧义绑定、无效四元数、未绑定的关节/link在启动前或准入时拒绝。

对于已有的线性 `mission-blueprint/3` 自定义动作图，兼容解析结构：
闭爪与其后明确的物体attach定义确定抓取对象，物体目标位姿与开爪确定放置目标。
重复保持开/闭状态不会新增原子。attach仅用于目标关联，不被当作物理抓取成功证据。
分支、环或歧义图要求显式声明原子，不能静默猜测。图中规划、移动等中间节点不自动成为评分原子。

## 判定和中断计分

原子首次完整达标后锁存完成时刻、得分和成功状态；之后的物理指标放在 `current_metrics`，
不会把已完成任务退回“进行中”。抓取与放置仍调用Mission原有物理判据。

抓取默认相对位置变化容差为0.05米（5厘米）、相对转角容差为30度、连续稳定0.75秒；移动触发距离仍为5毫米、过渡时间仍为1秒。批配置中的 `scoring.grasp_overrides` 使用 `position_tolerance_m: 0.05`、`rotation_tolerance_rad: 0.5235987755982988`、`stability_duration_s: 0.75` 显式声明同一标准。这些评分参数不放宽模型控制器或IK的可执行性门槛。

当前新编译的通用放置声明 `placement_policy: root_distance_only/2`，只检查物体根位置到目标的三维距离，误差不超过10厘米即达标，不检查物体朝向、夹爪是否张开或额外稳定等待。位置误差≤5/≤8/≤10厘米分别给100/80/60分，超过10厘米给0分。因此9厘米放置可得60分且成功。源目标四元数仍用于坐标变换与来源解释，源开合声明仍可用于确定配对任务，它们不构成当前位置判定的附加条件。

同一Run中，同物体配对的放置成功后，对应尚未成功的抓取（包括已失败的独立抓取检测）补为成功、100分，报告通过 `success_basis: placement_confirmation` 标明来源为放置，`confirmed_by_place_id` 指向对应放置原子，`placement_confirmation` 保存配对、距离及时间证据，`independent_grasp_metrics` 保留独立抓取的原始检测状态与误差。关联按物体、机器人、末端、尝试序号和源任务匹配，并写入 `placement_grasp_binding`；缺少匹配不补分，歧义明确拒绝。不能把该补记写成独立观测到稳定夹持；也不能由另一物体的放置或历史轨迹标签触发。水果和翻箱仍用专用规则。历史冻结规格缺少新 `placement_policy` 时保留原位置/姿态及松爪/稳定判据和原结果，不静默重评分。

单条总分是本条全部原子分数的平均。整条成功要求全部原子成功且没有控制器执行失败。
每条长任务仿真最多5分钟（300秒），这个硬上限不能通过配置放宽。
配置的 `duration_s` 小于300秒时沿用较短预算；大于300秒时在300秒停止。
达到300秒仍未完成全部原子任务，记为 `time_limit_exceeded: true`，整条失败并计入均分和成功率。
原子任务在300秒这一帧达标仍有效，300秒之后的达标不再计入；如果全部原子在上限内已达标，
正常收尾时仍按成功结算。推理期间的墙钟等待不消耗暂停中的仿真时间。
超时保留已完成原子的分数和成功状态，尚未完成项结算失败，合法部分分保留，无得分项计0。
例如3项已完成得100分，最后1项到300秒仍未完成且无得分，单条总分75、整条失败；前3项各自仍成功。
实时页面、结果报告、CSV和视频均标明仿真超时；它与系统/证据故障、控制器失败分别记录。

公开运行状态明确报告控制生产者失败时，整条失败：已经完成的原子保留得分和成功，
尚未完成的原子结算失败，已形成的合法部分分保留、没有得分计0。该结果进入总分和批次统计。
例如100、80分后剩余两项因控制失败未完成，单条得分为45、整条失败；前两项的原子成功仍保留。

启动错误、评测器错误、缺少物理证据或异常采样间隔属于系统/证据异常，保留未知并暂停诊断，
不把它们伪造成模型0分。每个原子都显示自己的有效分母和未知数。全部合法结算后，最终批次指标的分母
是配置中的完整条数；过程中只统计已结算条目，成功率不由原子成功率相乘得到。

## 产物

| 路径 | 含义 |
| --- | --- |
| `manifest.json` | 有序输入、任务配置、输入SHA256、评测源码指纹及模型显示身份 |
| `runner-status.json` | 当前数据、目录、完成/诊断状态 |
| `summary.json` | 整体均分/成功率、逐原子均分/成功率、逐条结果 |
| `episodes.csv` | 每条总分、整条结论和控制器失败标记 |
| `atomic-results.csv` | 每条每个原子任务的得分、成功及完成时刻 |
| `atomic-summary.csv` | 每个原子的累计均分、成功率及分母 |
| `report.md`、`summary.png` | 可读报告和可保存的结果图片 |
| `dashboard.png`、`dashboard.html`、`dashboard-image.json` | 与实时页相同模板的最终完整页面图片、离线页面、图片和HTML哈希 |
| `dashboard-service.json`、`dashboard-server.log` | 实时页面URL、进程身份及服务日志；页面在评测进程退出后仍可查看 |
| `official/NNN.json` | 不覆盖的最终单条结果 |
| `episode-NNN/admission/` | 实际消费的源YAML副本、解析spec及输入配置 |
| `episode-NNN/scoring-live.json` | 当前原子分数、判定、完成时刻和物理指标 |
| `episode-NNN/scoring-final.json` | 本条最后的全部原子与整体结果 |
| `episode-NNN/dashboard.png`、`dashboard.html`、`dashboard-image.json` | 此条结束时冻结的完整页面图片、离线页面和导出审计 |
| `episode-NNN/state-snapshots.jsonl`、`scene-catalog.json` | 同Run原始物理证据，支持排查 |
| `episode-NNN/scoring-timeline.jsonl` | 以仿真时钟对齐的实时评分序列 |
| `episode-NNN/rgb/<camera>/<tick>.jpg` | 公开观测接口得到的原始RGB画面 |
| `episode-NNN/rgb-timestamps.jsonl` | 相机、Run、generation、tick、时间和图像路径 |
| `episode-NNN/evaluation.mp4`及同名JSON | 本条实际执行全程视频、帧数、时长和SHA256审计 |
| `all-episodes.mp4`、`video-delivery.json` | 整批合并视频与完整解码校验 |

实时页面读取当前条目的图像目录，不从全局“最近图片”取图，所以换样本时不会误显示上一条。
相机在推理冻结期间可能显示同一物理tick，这是物理暂停，不是回放。
视频按仿真时间输出，不补造控制失败后的未执行时段。输出检查起止覆盖、相机一致性、重复帧、采样间隔、
编码帧数和时长，并完整解码验证。相机数量、任务数量变化时布局相应调整。

## 批次复现与代码边界

新批次默认全部新推理。`--resume`仅在明确恢复同一输出、配置和源码均未改变时使用；不按分数重试挑选结果。
出现没有入账的既有运行时先保留诊断，避免把旧运行误当作新推理。

业务代码都在本包的 `src/fastsim_plugin_mission/evaluation/`。
同包 `plugin.py` 只加入新模式的生命周期委托；组件catalog、版本号和命令入口作必要注册。
没有新增发行包，没有修改robot-policy-lab、模型算法或FastSim Core的控制实现。
