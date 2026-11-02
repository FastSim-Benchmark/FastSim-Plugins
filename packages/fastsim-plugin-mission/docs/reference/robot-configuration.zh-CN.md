# 机器人配置资产

导航根据 URDF 拓扑识别连续的平移、平移、旋转底盘关节链，允许第一个可动关节之前存在固定祖先关节。
机器人模型映射的键顺序和 URDF 关节声明顺序不决定底盘；有歧义的分支和不连续的关节链会被拒绝。

公开 cuRobo solver 资产可在 `attachments` 中声明所有规划负载锚点，包括非当前手。
多锚点生成稳定独立的 `attached_object_<锚点>` 槽。也可使用
`solver.kinematics.extra_links` 与 `extra_collision_spheres`，但仅接受父节点和容量
已验证的单位固定负载槽。这些声明不创建物理 attach，详见[公开 YAML 示例](planning-payloads.zh-CN.md)。

[English](robot-configuration.md) | [简体中文](robot-configuration.zh-CN.md)

## Mission 使用一个完整机器人模型

Mission 在 `robots.<alias>` 声明一次完整模型，求解配置只包含 `{robot, solver, motion}`。
所有工具 frame 和独立关节常驻模型；motion 只更新数值锁定与限制，目标自己选择 EE。
详见[配置](configuration.md)及[固定模型](../interfaces/fixed-model.zh-CN.md)。
下文资产编译 API 继续供独立调用和离线工具使用，其 layout profile 不再作为
Mission `config.solvers` 的配置格式。

## 组合配置与每种后端单实例（v3）

三层分别负责机器人事实和公共关节偏好、求解器适配，以及运行时选择。
`fastsim-solve-profiles/3` 在**同一份文件**中分开定义 `layouts` 和 `speed_modes`。
命名 profile 只包含 `layout`、`speed_mode`，以及可选的导航 `stationary_tolerance`，
不能覆盖权重或关节列表。下面是只有三个独立坐标的机器人示例：

```yaml
schema: fastsim-solve-profiles/3
layouts:
  arm: {joints: [shoulder, elbow], lock_joints: [base_x], base_link: base, ee: tool}
  mobile: {joints: [base_x, shoulder, elbow], lock_joints: [], base_link: root, ee: tool}
speed_modes:
  precise:
    velocity: {base_x: 0.1, shoulder: 0.2, elbow: 0.2}
    acceleration: {base_x: 0.2, shoulder: 0.4, elbow: 0.4}
    jerk: {base_x: 0.8, shoulder: 1.6, elbow: 1.6}
  fast:
    velocity: {base_x: 0.2, shoulder: 0.4, elbow: 0.4}
    acceleration: {base_x: 0.4, shoulder: 0.8, elbow: 0.8}
    jerk: {base_x: 1.6, shoulder: 3.2, elbow: 3.2}
profiles:
  right_precise: {layout: arm, speed_mode: precise}
  right_fast: {layout: arm, speed_mode: fast}
  mobile_precise: {layout: mobile, speed_mode: precise}
```

通过 `profiles.yaml#right_precise` 选择组合。速度表可以覆盖其他已知机器人关节，
编译时选出活动关节，并检查所需限制完整。未知关节、遗漏限制或求解器能力不匹配
都会报错。QP 模式只包含速度；要求加速度或 jerk 硬限制的组合明确拒绝。
继续支持读取 `/1`、`/2`；加载或准备会话不会改写已有 SVN 文件。

同一个 Task 会话中，`(robot_key, backend_id)` 只拥有一个后端和一个常驻原生规划器。
`robot_key` 来自机器人 ID 和经过验证的 URDF 摘要，同一身份在会话中应只代表一台机器人。
没有身份的旧式声明共用该后端的一个匿名机器人作用域。不同机器人、不同求解器后端
分别拥有实例。这是会话的资源所有权，不是整个进程的全局单例。

部署时需配套使用本次求解器库修改：cuRobo fork 的 `update_joint_limits`、
Kinematics 的 `configure(..., weights=...)`，以及 WholeBodyQP 的
`configure_motion` / `fixed_workspace`。缺少这些接口的旧版本无法提供此生命周期，
也不会回退到多实例池。

cuRobo 一次性分配已声明关节和工具的并集模型，以共同祖先为根；每个选择仍发布自己的
活动关节列表和捕获的锁值。原生位置上下界相等实现硬锁定，输出核验后投影到请求的
运动链。速度更新同步原生限制、代价副本、采样器和优化器缓冲。IK 使用规划器已有的
IK 组件。共用的碰撞几何与附着拓扑必须一致；设备、构造算法参数变化，以及多模式
MPC 暂不支持，都会明确拒绝。碰撞容量在分配前统一确定，不为不兼容组合另建规划器。

cuRobo v2 世界同步要求配套 fork 的公开
`SceneCollision.update_obstacle_poses(names, poses, env_idx=0)` 接口。Mission 将变化
障碍的位姿按顺序组成一个 `Pose` batch，保留未变化的几何、实际加载场景读回校验，
并在真正更新后重置一次 roadmap。缺少批量能力会在增量世界写入前抛出
`ConfigurationError`；执行错误会释放失败的规划器，不回退到逐项重试。旧 MotionGen
保留既有独立世界更新路径。原生批量接口与标量接口一样更新实时碰撞存储；CPU
`scene_model` 仍是几何参考，不作为实时位姿读回来源。

实际加载场景校验为每个 backend 的原生运动规划器持有独立读回缓存。每次读取仍将
设备上全部当前网格顶点与索引同独立冻结副本逐值精确比较；内容完全一致才复用已校验
的 CPU 几何。位姿、尺寸、启用标志、名称、槽位和网格身份每次重新校验，原地网格编辑
仍可检测。该优化增加设备和 CPU 内存占用，减少几何下载与转换；释放、替换或拒绝
运动规划器时清空缓存。

`CuroboConfig.trajopt_optimizer_configs` 可选地指定非空的 cuRobo 优化器 YAML 名称或
路径序列，例如 `["trajopt/lbfgs_bspline_trajopt.yml"]`。每项必须是无首尾空白的
`.yml`/`.yaml` 字符串，不接受字典或原生类型化配置对象。Mission 冻结序列，并复制为
独立列表传给现有公开 `MotionPlannerCfg.create` 参数。相对名称在 cuRobo 的 task
配置目录下解析，绝对路径选择外部 YAML；YAML 加载、继承和优化器内容校验仍由原生
接口负责。默认 `null`/`None` 完全不传该参数，保留原生默认值。显式配置在不支持该
参数的原生工厂或旧 MotionGen 上抛出 `ConfigurationError`；无效原生 YAML 不会
回退默认配置。调整优化器迭代次数可能改变规划成功率，需验证实际任务；它不会关闭
轨迹、碰撞或执行检查。

启用预热时，Mission 为每个 cuRobo v2 规划器执行一轮原生预热，覆盖配置的完整 goalset
容量，避免重复求解合成目标，不缩减 goalset 或碰撞容量。保留图规划器预热开关；
另行启用 CUDA Graph 捕获时，其内部预热流程仍然执行。旧版 cuRobo 保持原有预热参数。
预热显式返回失败或抛出异常时，仍拒绝准备并释放失败的规划器；真实请求仍执行原有
规划和校验。其他请求形状仍可能延迟初始化，因此评估收益时同时比较首次请求与准备耗时。

`CuroboConfig.trajopt_finetune_attempts` 可选地设置常驻 cuRobo v2 规划器的轨迹精调
尝试预算。默认 `null`/`None` 不传该参数，保留各规划入口的原生默认值；显式非负整数
（包括 `0`）只在 `MotionPlannerCfg.create` 时传入一次。`0` 关闭额外精调尝试，仍保留
初始轨迹优化及其可行性、有效性检查。这是质量与延迟的取舍，不改变物理限制或碰撞
检查。布尔值、负数和非整数会被拒绝。显式配置要求对应的原生公开接口；旧 v2 API 或
旧 MotionGen 抛出 `ConfigurationError`，不会忽略配置。该字段填写在 cuRobo 求解器
资产的 `config` 中。

Lula 保留一个已解析的运动学模型和一个覆盖关节并集的原生轨迹生成器。捕获 IK 只选择
活动列；其余轨迹坐标保持固定，投影前验证。Mission 中的 QP 保留一个完整机器人模型和
固定容量 OSQP 实例。导航保留规划器，每次请求传入算法参数；速度时间参数化由 Mission 负责。

关节权重仅在机器人清单中定义一次，权重大表示更少使用该关节。捕获 Lula IK 与 QP 的
偏好不依赖速度档位；QP 不再用当前速度上限的平方除权重，因此已有 QP 参数需要结合
任务重新评估。公共偏好一致，不代表不同算法会生成相同轨迹。

## 显式关节配置与快、稳两档（v2）

当前 G2 SwiftPicker 使用 `fastsim-robot/2` 与 `fastsim-solve-profiles/2`。
`robot.yaml` 完整列出 35 个独立可动关节、12 个固定关节和 10 个 mimic 从动关节；
独立关节明确填写默认种子和权重，固定关节、mimic 方程按 URDF 逐名核对。
不再使用 `chains`。每个 profile 的 `joints` 是有序活动关节名列表，`lock_joints`
只包含名字；两者必须恰好覆盖所有独立关节，不能遗漏、重复或交叉。

`limits.velocity`、`limits.acceleration`、`limits.jerk` 必须逐关节填写，禁止运动链
或组名缩写。QP 仍只支持速度硬限制。`profiles.yaml` 为稳档，`profiles-fast.yaml`
为快档；两份配置使用相同的明确关节列表。快档底盘每个平移轴上限 5 m/s、yaw
上限 3 rad/s，手臂速度取原 URDF 上限；加速度/jerk 的物理验收需结合具体机器人、
载荷与路径，不能仅凭数值认定稳定。

快档底盘限制（SI 单位）：

| 关节 | 速度 | 加速度 | Jerk |
| --- | ---: | ---: | ---: |
| `joint_mobile_forward` | 5 | 2 | 8 |
| `joint_mobile_side` | 5 | 2 | 8 |
| `joint_mobile_yaw` | 3 | 4 | 16 |

G2 空地测试采用 120 Hz 物理、60 Hz 控制，30 米直线达到约 5 m/s，半圈旋转
达到约 2.996 rad/s。这些是独立调参动作，持杯 1e 任务仍然选择稳档。

锁值的权威来源是本次规划开始的 Mission capture，资产默认值仅用于模型构造和
规划种子，不是锁定目标。cuRobo 应用当前固定关节值，QP 保留首次控制状态。
Lula 路径使用独立 `fastsim-kinematics` 包提供的动态 FK/IK，再调用常驻 Lula
关节时间参数化；相同值复用，变化值更新，不重新加载模型。需要安装 Mission
`kinematics` extra。该数值库不负责碰撞检测。

底盘内部的局部重定位坐标可能为零，这表示当前捕获的底盘根，而不是命令物理底盘
回到零位。固定坐标可超出局部规划窗口；活动求解坐标仍受对应规划位置边界约束。
下面的 `/1` 章节仅描述仍支持的旧版本契约；新的 SVN 配置必须使用上述 `/2` 契约。


Mission 0.1.21 的每个求解器选择只需三个输入：

```yaml
solvers:
  right:
    robot: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/robot.yaml
    solver: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/solvers/curobo.yaml
    profile: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/profiles.yaml#mobile_manipulation_right
  button:
    robot: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/robot.yaml
    solver: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/solvers/lula.yaml#button
    profile: /path/to/svn-working-copy/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/profiles.yaml#right_arm_button
```

Motion 用 `solver_profile: right` 或 `button` 选择配置。Mission 在插件准备阶段通过
自己的求解器解码器读取本地文件，`fastsim run` 不需要 Demo 预处理。顶层引用须为
本地绝对路径，请替换示例中的工作副本根目录。机器人文件中的 URDF 路径可相对该文件，
不受启动目录影响。solver 和 profile 的片段分别选择变体和命名配置。

文件和内联对象使用同一套解码器。解码完成的选择不受随后 YAML 编辑影响，但新的准备
过程会重新读取文件；Core Plan 锁不会冻结这些外部 YAML 内容。需要复现时应保存资产
快照。解码器校验 `urdf_sha256`，不下载资产、不修改 URDF，并拒绝未解析的 `svn://`
和 `demo://` 引用。需要内联快照的调用方可使用
`fastsim_plugin_mission.robot_configuration` 中公开的 `load_solver_assets()` 和
`compile_solver_assets()`。

## 三层职责

* `fastsim-robot/1`：`id`、`urdf`、`urdf_sha256`、`joints`、`chains`。
  URDF 是拓扑、SI 单位、位置和速度物理边界的权威来源。`joints` 恰好列出全部独立
  可动关节，每项只有 `default`（默认 0）和 `weight`（默认 1）；mimic 由 URDF 推导。
  `chains` 将运动链名称映射到有序关节名列表，可以组合底盘、躯干和手臂。
  这四个规划适配器不要求另行配置力矩、惯量、刚度或摩擦等动力学参数。
* `fastsim-solver/1`：`backend` 和可选原生 `config`。cuRobo 额外接受
  `kinematics`，维护碰撞球、缓冲量和自碰撞排除；`attachments` 按 EE 列出附着物
  可以接触的链接，选 EE 时推导固定附着链接和对应自碰撞排除。
  求解器文件可以包含 `variants`，用 `#name` 选择原生 `config` 的浅覆盖，
  为任务碰撞排除或算法参数提供少量变体，避免重复几何。该层拒绝机器人路径、
  EE/base、锁定关节、关节权重和运动限制，防止出现多个权威来源。
* `fastsim-solve-profile/1`：`chain`、`base_link`、`ee`，可选 `lock_joints`、`limits`。
  运动链以外的坐标按公共默认值锁定；显式锁定可覆盖这些值，也可从所选链中移除自由度。
  EE 和活动关节必须在 base 的子树内，链接必须存在。多个配置可集中在
  `fastsim-solve-profiles/1` 的 `profiles` 映射中，通过 `#name` 选择。

配置库中的一个条目：

```yaml
chain: right_arm
base_link: mobile_base_link
ee: right_gripper_center
lock_joints: {idx13_head_joint3: 0.417308224}
limits:
  velocity: {right_arm: 0.08}
  acceleration: {right_arm: 0.16}
  jerk: {right_arm: 0.64}
```

限制按关节名或运动链名填写。选择器不得重叠，也不得包含未知或非活动关节。
速度未填写时取 URDF 上限，填写时只能收紧；cuRobo、Lula 和导航要求每个活动坐标
都有明确加速度和 jerk 上限。所有数值须为有限正数，采用 SI 单位：m/rad 及其时间导数。
默认姿态和锁定值须满足 URDF 位置边界。未知名称、跨层重复字段、摘要不一致等
在创建原生求解器前报错，不做隐式递归合并，也不切换到其他求解器掩盖错误。

## 后端行为

| 后端 | 公共关节权重 | 运动限制 | 坐标系与锁定 |
| --- | --- | --- | --- |
| cuRobo | 同时生成距离和 null-space 权重 | 在 URDF 边界内设置逐关节绝对速度、加速度、jerk | 以 base 为根裁剪模型，选择 EE 和相关固定关节；碰撞链接必须在该子树内 |
| Lula | 捕获 FK/IK 配置使用公共权重 | 逐关节速度、加速度、jerk | 自动生成描述，固定非活动关节及其 mimic 从动关节；将观测 base 位姿换算为原生 URDF 根位姿 |
| FastSim Navigation | 没有关节代价接口 | SE(2) 搜索后由 Mission/Ruckig 执行所选限制 | 要求 x/y/yaw 坐标；世界位姿仍由现有公开导航/控制投影负责 |
| WholeBody QP | 逐关节运动权重 | 速度硬限制；明确拒绝加速度/jerk 配置 | 保留完整 URDF，选择 EE、观测参考链接和固定坐标；连续关节保留原生角度表示 |

共享权重是同一份作者数据，不代表不同算法的目标函数数值等价。
导航配置自动生成 Mission 的轨迹限制，因此不能再为同名选择填写 `trajectory_limits`。
导航可选 `stationary_tolerance`，默认 0.001，必须位于零与每个活动关节速度上限之间。
原有 `backend`/`role`/`config` 显式声明仍可单独使用，不能与三个资产输入混用。

## 切换与预热

导航继承速度、加速度和 jerk 限制，但不继承虚拟底盘 URDF 的局部位置搜索窗口。
导航坐标表示展开后的世界行程；Mission 下发前检查 capture 中的真实关节边界，
包括展开后的 yaw，超限路径明确拒绝。

内联资产支持运行时递归冻结的映射和元组，加载时创建独立数据，不修改执行 Plan。
每个机器人/后端只在空世界预热一次，再加载并核验任务世界。profile 只保存配置数据。
参数切换会撤销共享实例的旧上下文；切回原 profile 也必须重新捕获。求解期间以及 QP
执行期间禁止切换。准备和关闭按实例去重，只执行一次。已准备的 v2 规划器遇到容量
溢出时明确拒绝。显存预算覆盖一个并集模型和该机器人/后端的一套求解缓冲。

Mission 在受管理工作线程中创建和准备求解器，取消初始化时先等待线程退出再关闭资源。
没有使用的求解器不分配。共享几何、障碍物局部更新、导航格子对应关系和容量上限见
[缓存生命周期](cache-lifecycle.zh-CN.md)。

仅捕获的锁定关节数值变化时，v2 motion 规划器通过公开
`Kinematics.update_kinematics_config` 原位更新。更新前检查该规划器自己的工具帧和
碰撞球布局，保留固定变换的内存地址及障碍物分配；清除依赖机器人几何的 graph 缓冲
和附着物核验结果，规划前重新安装捕获的附着物。独立 IK/MPC 实例和旧式 motion
绑定在锁定值变化时仍会重建。锁定值不变时不更新模型。

cuRobo 使用公开 `KinematicsCfg` 的绝对速度边界，并保持原生缩放因子为 1。
这样避免当前原生加载器和配置 clone 重复缩放速度；URDF 保持不变。

规划移动底盘的 C0 捕获仍须满足 0.02 SI/s 静止阈值。G2 放杯静止诊断中，
速度读数约 0.00232 SI/s，而底盘位置在 2.2 秒内波动不到 0.00000048 SI。
该阈值容纳此速度残差；独立的 C0/C1 位置和几何复核仍拒绝真实漂移。控制器返回终态后，

残余收敛可能需要再次读取实测状态。Mission 释放仍在运动的 C0 捕获，在既有
16 次捕获重试预算内，通过 `scene.query` 等待实际仿真时间推进 50 ms 后重新采样，
避免高速缓存读取在同一个物理 tick 耗尽预算。等待有超时限制，完成、超时或取消均
关闭订阅，Run/generation 改变即拒绝。静止前不绑定锁定模型、不规划。每次重试发布
`mission.curobo.carrier.settling`。无效状态、释放失败或预算耗尽仍会终止任务，
C1 下发前复核仍在运动时，也丢弃轨迹、关闭两份捕获后等待并重新规划。
C0/C1 使用相同静止阈值，不通过额外提交动作强行满足检查。

配置导航与配置机械臂、直接动作一样遵守 `postprocess.accept_controller_settle_timeout`。
该显式选项仅允许控制器收敛超时，仍要求终态观测及随后按任务容差验收实测位置。
其他控制错误仍然终止任务；默认仍要求控制器严格收敛。

规划底盘阈值依据 60 Hz 接触求解残差校准：静止 G2 的 yaw 速度读数为
0.00120–0.00129 rad/s，但三秒内位置波动小于 1.4e-6 rad。新门槛对应单步
残余位移不超过 3.4e-5 SI，证据仍保存原始实测速度；C0/C1 位置及几何
复核继续独立执行。不改变导航 `stationary_tolerance` 或轨迹速度、加速度上限。

机器人资产可通过 `effectors` 为 Mission 的[几何开门切换](revolute-door-motion.zh-CN.md#基于几何的拉门到推门切换)声明尖端预设。
每个预设包含 `frame`、局部 `point`（默认为零）、`contact_frames` 和可选 `open_joints`。
两种机器人 schema 均通过 profile 编译保留到 `WholeBodyQPConfig.effectors`；不允许把
这些字段放进三层配置的 `solver.config`。Motion 引用预设名称，门板相对标注继续使用
已有 Pose 信息通道。


物理 wholebody QP 执行要求在机器人资产（v1 或 v2）中声明 `reference_link`。Mission 保留该公共信息，用于 capture/模型坐标对齐和 1 m 障碍筛选；它与 profile 的求解链基座职责不同，不传入 QP 后端配置。缺失或未知 link 会被拒绝。


cuRobo 同样通过 Mission 读取可选的 `robot.reference_link`。Mission 解析该物理 link
的实测位姿，只向规划上下文传递数值 `world_filter_root`；`CuroboConfig` 和
`ArmPlanningContext` 均不接收物理 link 名称。旧的 `solver.config.world_filter_link`
应移到机器人资产的 `reference_link`。数值筛选半径和未声明参考 link 时以求解器根为
中心的既有行为保持不变。已声明的参考 link 缺少实测物理位姿时拒绝执行，不能用重建的
虚拟根替代。

### 捕获的附着锚点

当 solver 声明多个命名负载碰撞槽位时，未填写 `link` 的附着 Motion 使用机器人
模型 `tool_frames` 中唯一声明的工具帧，且该帧必须有已声明的负载槽位。机器人声明
多个工具帧或唯一工具帧没有负载槽位时，必须显式填写 `link`；不会按槽位顺序选手。
原有单槽位默认锚点保持不变。

附着 EE 可以是物理 link，也可以是已声明的机器人 TCP 坐标系。Mission 使用同一次规划快照中的锚点世界位姿，转换负载几何和校验求解器对齐时保留 TCP 的偏移与朝向。缺失或有歧义的坐标系、属于其他实体的 link，以及缺失世界变换的情况均被拒绝。物理附着与 cuRobo 负载选择仍是两个独立操作。

`from_object: mug, to_link: right_gripper_center` 这样的目标变换链同样包含捕获的“物理父 link 到 TCP”变换。物理附着关系本身只描述刚体父节点，不能直接当作带偏移的 TCP。

## 捕获静止底盘并保持

frozen 底盘保持捕获时的物理 x/y/yaw，在重定位后的求解坐标系中表示为零。
实测速度允许不超过 0.02 SI/s，与 planned 底盘使用相同静止门槛；下发前
复核拒绝相对该捕获超过 0.001 SI 的底盘位置漂移。其他锁定关节包络及碰撞
检查不变，也不会为满足检查额外提交底盘运动。

## 可选轨迹时间步长上限

`CuroboConfig.maximum_trajectory_dt` 可选地设置 cuRobo v2 轨迹优化器的时间步长上限，
单位为秒。默认 `null`/`None` 保留原生配置和缓冲区容量。显式值必须是排除布尔值的
有限正数，且不小于原生 `minimum_trajectory_dt`。Mission 在构造 `MotionPlanner`
之前替换公开的嵌套 `TrajOptSolverCfg`，不修改已运行的求解器，也不把该值写入优化器
YAML。显式使用要求原生公开 dataclass 配置；旧 MotionGen 或不支持的原生 API 明确拒绝。

Mission 根据实际原生 rollout 的 horizon、所需时间上限及既有插值间隔推导稠密插值
容量，保留至少原有容量，并拒绝超过 10000 个路径点的需求。这可能增加 GPU 内存，
不会降低插值密度。同一个常驻求解器的所有 profile 必须使用相同的构造设置。在 cuRobo
求解器资产的 `config` 中统一配置，例如 `maximum_trajectory_dt: 0.4`。

更大的上限允许更长的轨迹，但不强制某个时长，也不保证求解成功。关节位置、速度、加速度、
jerk、端点、朝向、自碰撞、场景碰撞及稠密验证均保持原样。位置越界不能靠拉长时间修复。
必须在所需速度限制下重新求解，并抽样验证完整任务。


cuRobo 使用捕获时的底盘局部坐标时，显式的物理 X/Y 速度、加速度和 jerk 上限仍按
原物理关节轴解释。Mission 根据实际捕获旋转推导保守的 binary32 局部上限，并在恢复
物理坐标后、提交控制前检查返回的导数。重定位轨迹缺少已有上限的导数时明确拒绝。
其他轴、位置、yaw 保持、碰撞规则和时间步长设置不变。原始 profile 保持不可变；每次
新捕获先恢复其原始配置，再推导本次局部上限。没有重定位或没有上限的导数字段保留
既有可选语义。

关节过渡的统一时间缩放保留原位置与时间规则。已有返回速度、加速度和 jerk 数组分别
按时间比例的一、二、三阶解析缩放；原本缺失的数组仍保持缺失。这些是返回导数的时间
缩放结果，不是从位置估计得到的导数。
