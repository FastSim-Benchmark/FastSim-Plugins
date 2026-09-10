# 机器人配置资产

[English](robot-configuration.md) | [简体中文](robot-configuration.zh-CN.md)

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


Mission 0.1.18 的每个求解器选择只需三个输入：

```yaml
solvers:
  right:
    robot: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/robot.yaml
    solver: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/solvers/curobo.yaml
    profile: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/profiles.yaml#mobile_manipulation_right
  button:
    robot: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/robot.yaml
    solver: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/solvers/lula.yaml#button
    profile: svn://10.249.7.192/benchmark/trunk/data/robots/G2/g2_crsb_swiftpicker/configs/profiles.yaml#right_arm_button
```

Motion 用 `solver_profile: right` 或 `button` 选择配置。文件和内联对象使用同一套解码器。
Demo 启动器解析 `demo://` 和授权 SVN URI，把三层 YAML 内容冻结进物化 Run，
并将这些内容计入 Run 文件名摘要；随后修改资产不会改变已经编译的选择。
Python 调用方可使用 `fastsim_plugin_mission.robot_configuration` 中的
`load_solver_assets()` 和 `compile_solver_assets()`。顶层本地文件引用须为绝对路径；
机器人文件中的 URDF 路径可相对该文件。其他启动器负责 URI 解析并在编译前冻结内容。
解码器不下载资产、不修改 URDF。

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
| Lula | 当前适配器没有关节代价接口 | 逐关节速度、加速度、jerk | 自动生成描述，固定非活动关节及其 mimic 从动关节；将观测 base 位姿换算为原生 URDF 根位姿 |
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
每个配置只在空世界成功完成一次合成目标预热，再加载并核验真实任务世界。
所有选中的配置都在 Mission 就绪前完成准备并保持常驻。切换时使用已有原生实例，
调用共用同一机器人的互斥锁；活动 MPC 阻止切换。各配置保留独立的捕获上下文。
已准备的 v2 规划器遇到碰撞容量溢出时明确拒绝，不重新分配或预热。
显存预算需要容纳全部选中的配置，以及各自的 seeds 和碰撞容量。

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

规划移动底盘的 C0 捕获仍须满足0.002 SI/s 静止阈值。控制器返回终态后，
残余收敛可能需要再次读取实测状态。Mission 释放仍在运动的 C0 捕获，在既有
16 次捕获重试预算内，通过 `scene.query` 等待实际仿真时间推进 50 ms 后重新采样，
避免高速缓存读取在同一个物理 tick 耗尽预算。等待有超时限制，完成、超时或取消均
关闭订阅，Run/generation 改变即拒绝。静止前不绑定锁定模型、不规划。每次重试发布
`mission.curobo.carrier.settling`。无效状态、释放失败或预算耗尽仍会终止任务，
C1 下发前复核仍在运动时，也丢弃轨迹、关闭两份捕获后等待并重新规划。
C0/C1 均保留原静止阈值，不通过额外提交动作强行满足检查。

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
