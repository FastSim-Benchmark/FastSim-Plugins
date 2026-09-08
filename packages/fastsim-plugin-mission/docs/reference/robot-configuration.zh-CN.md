# 机器人配置资产

[English](robot-configuration.md) | [简体中文](robot-configuration.zh-CN.md)

Mission 0.1.18 的每个求解器选择只需三个输入：

```yaml
solvers:
  right:
    robot: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/robot.yaml
    solver: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/solvers/curobo.yaml
    profile: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/profiles.yaml#mobile_manipulation_right
  button:
    robot: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/robot.yaml
    solver: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/solvers/lula.yaml#button
    profile: svn://10.249.7.192/benchmark/trunk/data/robots/G2/configs/profiles.yaml#right_arm_button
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

Mission 在受管理工作线程中创建和预热求解器，等待完成后进入可用状态；取消初始化时
等待线程退出并关闭资源。任务没有实际使用求解器时，不分配或预热求解器。
三层配置中具有相同机器人 ID 和 URDF 摘要的 cuRobo 选择共享一个原生资源槽位。
初始化只预热首个所选配置，其他配置保留 CPU 描述。原生调用共用互斥锁。
切换时释放上个配置的原生资源，回收原生回调形成的循环引用，再创建和预热新配置。
活动 MPC 会阻止切换。规划前仍然加载和核验真实捕获世界及附着物几何；
每个配置的捕获上下文独立保存。

这里实现的是**常驻规划器数量有界**，尚未实现任意 EE、锁定集合、base 或限制布局的
毫秒级原生热更新。切换及切回旧配置都可能耗时数秒；重复使用当前配置会复用规划器。
显存取决于活动自由度、seeds、碰撞容量和场景 mesh，PyTorch 缓存可能保留曾经的最大
分配。配置数量不会使同时预热的规划器数量倍增。旧式声明不参与此共享资产生命周期。

cuRobo 使用公开 `KinematicsCfg` 的绝对速度边界，并保持原生缩放因子为 1。
这样避免当前原生加载器和配置 clone 重复缩放速度；URDF 保持不变。
