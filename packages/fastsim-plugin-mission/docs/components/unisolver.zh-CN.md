# UniSolver

Pose 与 joint 规划请求支持[每次运动的轴向保持参数](../reference/axis-hold.zh-CN.md)，与运动使用同一次快照解析。

UniSolver 是嵌入 Task 产品、与仿真器无关的求解器子系统。内置 backend 包括
用于手臂求解的 cuRobo，以及用于 SE(2) Hybrid A* 全局导航的
`fastsim_navigation`。capability 和 registry 为后续求解器保留内部扩展边界。

FastSim 部署调用方只使用 `scenario.ScenarioPlugin`，不会独立构造
UniSolver。内部一次 Task 执行持有一个 `UniSolverSession`，session 持有其
backend instance 直到 Task 进入终态。本仓库记录子系统契约是为了服务内部
backend 实现者与维护者，而不是提供面向应用的 composition root 或独立受支持
扩展 API。

详细内部契约见 [UniSolver 接口](../interfaces/unisolver.zh-CN.md)，导航路径
规划契约见 [navigation 接口](../interfaces/navigation.zh-CN.md)。文档定义了：

- 内嵌 package 布局以及内部多 backend 发现方式；
- typed pose、joint state、world、手臂求解、导航和 MPC 数据；
- 显式 `build/rebuild/update_*` 生命周期；
- collision policy 和 robot-root 转换；
- Task/Plugin 推入的导航 context 与上游 Geometry projection；以及
- 上下游责任、错误、版本和验收要求。

已经实现的分层碰撞模型、只更新 pose 的 object/link 接口，以及 cuRobo
机器人原点转换见 [collision-world 接口](../interfaces/collision-world.zh-CN.md)。
`CollisionWorld`、`RobotRootState` 与 `RobotAttachmentState` 是中心环境、机器人根与
payload 事实；原有扁平 scene API 已删除。

求解器只在收到明确的 `build`、`rebuild`、`update_*` 或 collision
mutation 操作后改变持久状态。solve 与 MPC step 不读取仿真场景，也不隐式更新
world。

### 固定模型的数值保持

`CuroboBackend.from_model()` 在整个生命周期内保留完整的公共关节布局、FK 模型、
tool frame 和碰撞几何。`configure_motion()` 按该完整模型验证限位与捕获的保持值。
私有 MotionPlanner 将保持坐标编译为固定变换，只优化其余坐标；返回的关节状态和
轨迹恢复完整公共布局，保持坐标的位置恒定且各阶导数为零。

模型及捕获保持值精确相同时复用该数值求解器；仅改变速度或位置限位不会替换它。
保持值改变时释放原数值求解器，并使其已加载世界、payload 球与读回认证失效。
下次规划使用替换求解器前，必须重新加载并校验规划上下文。公共 FK 始终使用完整的
驻留模型。这是内部生命周期规则，不新增公开配置项；`from_profiles()` 的结构配置
选择保留现有生命周期。

Posture 请求若把所有剩余数值坐标声明为终点自由、但完整公共目标仍约束捕获的
保持坐标，则显式选择原完整数值参数化，继续使用原 SDK posture 流程、限位与
碰撞检查；此分支按请求语义选择，不由求解失败触发。所有公共坐标都终点自由
的请求仍然无效。所有公共坐标均物理保持时，沿用原完整规划器和恒定位置限位。
后续普通请求重新选择简化规划器，并重新加载世界与 payload。

## Task 持有的 session 边界

`UniSolverSession` 只接受 Task 推入的、冻结且带 revision 的 value，不接收
Simulator port、callback、USD handle 或 scene query object。arm 规划前，Task
原子应用一个包含 collision world、solver-root observation、attachment
observation 与可选 native-filter-root observation 的 `ArmPlanningContext`，然后才调用
`plan_to_pose` 或 `plan_to_joints`。可选 root 只用于 cuRobo 固定地板 maximum-Z 判断；
其他 backend 与通用 projection 路径可以省略它。

session 生命周期为 `created -> prepared -> closed`。`create` 创建 backend 并
校验契约；`prepare` 构建 navigation backend 并预热 cuRobo motion planner；`close` 按配置逆序释放全部所持有
backend，并且幂等。预期 backend 失败和边界异常统一转成
`SolverSessionError`。

Mission 在受管理的工作线程中创建和准备求解器，完成后才进入 prepared 状态。
取消初始化时会等待该线程结束，并关闭其返回的 session。cuRobo 首次预热使用空世界；
规划前仍需加载并核验真实捕获的世界。世界容量增加或 mesh 替换可能要求重建并再次预热。
运行时 cuRobo 的 yaw 限位和底盘导数约束配置也使用受管理的工作线程：锁定关节发生变化
可能销毁旧 planner，后续配置调用便可能再次预热。此时控制与规划心跳仍可调度；取消时
先等待工作线程结束再清理。准备阶段超时与心跳期限仍是独立预算。

cuRobo 在 MotionPlanner 路径声明 `world.attachment_control`，并从精确的 Task-owned
attachment context 接受至多一个 payload。它通过 cuRobo 公共 API 拟合并同步 payload
collision sphere；attachment active 时 IK 与 MPC 仍 fail closed，因为它们不共享这条
native synchronization 边界。已安装的 FastSim Plugin 会通过该 Task-owned session
路由 Navigation、Joint 或 Pose Motion 的 `solver_profile`。带 profile 的导航会推入由
capture 动态生成的 navigation context，
并把返回的 `NavigationPath` 保留为多帧 `ControlTrack`；不带 profile 的导航仍走独立的
direct embedded-base 路径。带 profile 的 cuRobo Joint/Pose Motion 仅通过 FastSim sealed
planning submission contract 提交非静止结果。
带 profile 的 Lula Pose Motion 则使用一次 coherent static capture，通过
`LulaTaskSpaceTrajectoryGenerator` 生成带时间参数的任务空间直线路径，并经公共 capture
revalidation 提交均匀采样的 joint path。该路径明确不做碰撞检查，也不接受 JointMotion。

## cuRobo FastSim 验收边界

cuRobo profile 在 `plugins.mission.config.solvers` 下声明，使用 `backend: curobo`、
`role: arm`、精确的 `world_filter_radius: 3.0` 与
`publish_model_descriptor: true`。`JointMotion` 或 `PoseMotion` 通过 `solver_profile` key 选择该声明；
solver 配置绝不会嵌入 `scenario.behavior.task`。所选 FastSim resource group 必须与 model
descriptor 的有序 cspace 精确一致。PoseMotion `target` 的根 candidate 在 admission 时
冻结；公共 adapter 从同一次 coherent capture 解析根 frame 与所有 attachment-backed
`trans`，target evaluator 产出最终 pose 后才调用 cuRobo v2 `plan_to_pose`。

G2 矩阵精确包含 `split_left.yml`、`split_right.yml`、`whole_body_left.yml` 与
`whole_body_right.yml`。split model 有八个规划轴；whole-body model 应用 lock overlay
后得到最终有效的原生十二轴 upper-body layout（五个 body 加七个 arm）。source YAML
中的 raw cspace list 长度不构成受接纳的规划 layout。两个 whole-body model 都通过
`CuroboConfig.locked_joints` 把 mobile x/y/yaw 三轴与所选 gripper leader 声明为 locked。
overlay 会覆盖 robot YAML 内同名的 `lock_joints` 项。cspace 外的 overlay 名称仅在
resolved URDF 能证明它是从 configured `base_link` 可达、非 fixed、无 mimic 的独立可动
关节时才接纳；fixed、mimic、不可达、拼写错误或无法解析的名称都会 fail closed。file 与
overlay 数值只是启动/回退值，其解析后的名称集合在 session 内不可变。运行时可以替换
数值，但不能增加或删除名称。最终 whole-body descriptor 精确包含十二个规划轴。

在解析 geometry resource 或 materialize collision world 之前，每次规划尝试都始于同一次
包含完整 articulation 状态的 coherent simulator capture（`C1`）。Mission 会消费 resolved
cuRobo model 声明的每根 axis：`C1` 中的 active axis 构成 planner start state；通过
`UniSolverSession`，每个非 carrier locked joint 的数值替换为同一 `C1` 的位置。随后重建
cuRobo fixed transform、原生 robot model 与 solver cache。这个内存内 adapter 更新使用
未经修改的第三方 cuRobo。刻意从该 model 排除的 simulator 独立关节只保留在 capture 中；
当前 G2 profile 的八个车轮转向/滚动关节即属此类，其碰撞几何由固定在
`mobile_base_link` 上的球代理表示。每个声明的 locked 名称都
必须通过 captured catalog 与物理状态闭合，位置单位必须是 SI `m`/`rad`。mobile carrier
axis 必须按 x/y/yaw 完整包含三轴。frozen profile 将求解值重定位为零，并保持捕获的物理位置；
位置复核允许 0.001 SI 漂移，实测速度须在 0.02 SI/s 以内；显式启用的 planned profile 保持三轴 active，读取 live captured
value，并以 `0.02` SI unit/s 静止门限检查初始 capture 与 sealed revalidation 的速度。
其他 captured locked-joint velocity 只作为有限诊断证据。成功后会发布
`mission.curobo.locked_state.verified`，携带 capture identity、有效 locked-joint ID/digest
以及 frozen/planned carrier identity。sealed capture 不会刷新 model；它在固定 `5e-4` SI
包络内校验 locked position，并再次校验 active carrier 的静止门槛。这是有界 sealed
handoff 校验，不是整段 trajectory 的物理 hold 证明。planned trajectory 会把包括 carrier
前缀在内的全部原生 model axis 放进一个原子 control track。

split model 使用 captured `mobile_base_link` 作为 root；whole-body model 使用 captured
`base_link`。非零 world root pose 仍是 frame fact，而 whole-body embedded carrier 保持
精确零。四个验收 profile 都使用 frozen carrier，且不下发任何物理 base control。
frozen 路径保持当前捕获的底盘位置；planned 路径可以接纳静止的 live carrier，
但拒绝未经认证的 periodic branch 跨越与完整转圈，也不会调用通用 periodic
projection/restoration 路径。因此 `-pi`/`+pi` 附近的单测不代表 Mission runtime
已具备通用周期转向能力。

另外三份 G2 V2 文件——`base_navigation.yml` 与左右 `mobile_manipulation` profile——会测试
active carrier axis。当 backend 的 effective joint model 与 target 精确一致，并把完整 SI
`(x, y, yaw)` carrier 作为有序前缀时，Mission 就把它们作为 arm-role profile 接纳；不存在
额外的 carrier-motion 开关。cuRobo 在 captured 底盘位置以 `(0, 0, 0)` 求解，Mission 恢复
SE(2) 输出后将 carrier 与其余 model axis 由同一个原子 control track 提交。
cuRobo 也允许只优化 X/Y、把 yaw 放入 motion profile 的 `lock_joints`：yaw 不参与优化，
在本次捕获的局部求解坐标系中为零。捕获、SE(2) 还原和原子控制仍使用完整有序的
`(x, y, yaw)` 状态，保留捕获到的物理 yaw；返回轨迹的每个路点都校验配置的关节锁定。
这不会增加末端轴约束，也不限制单独的导航动作。其他部分 carrier 选择、缺失或乱序的状态、
跨 periodic branch 或完整转圈的 carrier trajectory 均 fail closed。

一次 collision-aware planning capture 提供经 collision filter 与 robot/attached-payload
exclusion 后，FastSim 公开 composed-Stage collision capture 中完整的合格 `COLLISION`
集合；这不是 legacy `UsdHelper` Stage 扫描。capture adapter 特意不做 3 m 空间预筛选。
只有 collider 的 conservative shape bound 与以 coherent simulation capture 中配置的
`robot.reference_link` world 位姿（未配置时为 solver root）为球心、半径 3 m 的闭合三维球相交时，cuRobo world
materializer 才接纳它；该 link 位姿变化会重建选中的障碍物集合。
随后，固定支撑地板规则只在 collider 相对 captured native robot-entity root 的已验证
最高 Z 小于等于 `+0.15 m` 时整项排除；跨过该平面的 geometry 会完整保留，且该
阈值不可配置。只有这项 maximum-Z 判断使用 native root；obstacle pose、运动学和 goal
仍以 solver root 为参考，只有半径接纳判断可以使用配置的 link。
`admitted_obstacle_ids` 与 `excluded_obstacle_ids` 必须互斥并精确闭合 captured expected
ID；admitted ID 还必须与 materialized mesh fact 精确一致。

cuRobo v2 不会在这条 Scene 路径中加载 analytic primitive bucket。cuboid 保持
原生；sphere、cylinder 与 capsule 会 materialize 为确定性保守外包三角 mesh，
而不是会缩小几何的内接近似。按 `collision_id` 记录的 native-mesh signature
会在 shape 内容、scale 或 source 变化时强制重建 solver/Warp cache，只改 pose 则复用
mesh。alignment 会先同步并 attest native materialization，再由 Mission 私有、版本锁定的
checker-data adapter 冻结同一 solver 的 active slot 与 Warp BVH，并立即转换成 Mission
自有 projection。cuRobo snapshot 类型不会越过 backend，`CollisionWorld` 中心结构保持不变。

robot config 声明 fixed `attached_object` extra link 时，
`attached_object_sphere_budget` 会覆盖其 native sphere 容量，默认值为 16。Mission 以该
显式预算调用本 fork 的公开拟合器，`attached_object_sphere_fit_type` 可选 `fast`
（默认）、`bounded` 或 `rim`。`attached_object_sphere_fit_overrides` 是从精确 payload
object ID 到这些模式的不可变映射。未命中的 ID 使用默认模式，不按子串或物品名称
推断。所选公开 API 缺失、返回其他算法或发生 fallback 均拒绝。
MORPHIT/SURFACE 选择及 `attached_object_sphere_radius` 入口已删除。
拟合后及精度转换后硬性限制每个球最低局部 Z 不低于原 mesh 最低局部 Z
减 `attached_object_max_bottom_protrusion_m`（默认 0.002 m）。该参数只能是
[0, 0.015] m 内的有限数值，默认值仍为 0.002 m。profile 可以收紧默认界限，
也可以显式允许更大的物体局部底部突出量。设为零可避免主动增加的拟合突出量
耗尽支撑接触的穿透余量。修改该参数不改变接触容差或碰撞检查。对于 `bounded`，
各方向外扩的有效上界取本参数与 `attached_object_max_protrusion_m` 的较小值；
两者都必须大于 `1e-5` m，完整体积覆盖证明仍然必需。应检查生成结果的覆盖率
和表面间隙指标，必要时增加显式球预算。这是物体局部底面约束，不保证任意旋转后的世界坐标间隙。
实际球数可少于预算，裁剪后重新计算指标，并通过 link-local readback、公共 FK 与
digest 校验有限正球集合。coverage、surface gap、
protrusion 与 volume metric 只作为证据，不构成全覆盖 acceptance gate。实际数量超过
容量时 fail closed，绝不截断。

例如 solver 的 `config` 可写：

```yaml
attached_object_sphere_budget: 50
attached_object_sphere_fit_type: fast
attached_object_sphere_fit_overrides:
  objects.plate: rim
  objects.cup: fast
```

`rim` 要求预算在 [4, 50] 内。它覆盖外凸投影轮廓沿高度的带状边缘，包括原始边界
顶点；凹口由外凸轮廓跨接。它不覆盖盘子中心，也不证明整个物体体积被覆盖。
Mission 要求公开 `curobo-rim-fit/1` 证书，并在裁剪、物体到附着坐标系的 float32
转换及 native 世界 FK 回读后，分别重新检查每个球负责的轮廓段角点和全部边界顶点。
球的凸性保证这些角点之间的连续轮廓段被覆盖；任何覆盖损失均拒绝。
alignment 报告 `rim_contour_covered`、`rim_verified_margin_m` 和
`full_volume_covered: false`；原有整 mesh 质量指标仍只作为证据。
`bounded` 要求 `attached_object_max_protrusion_m`，且外扩和底部界限均大于 1e-5 m，
保留其全体积覆盖与外扩证书。默认模式或任一 override 包含 `bounded` 时必须提供
该外扩设置，仅对实际选择 `bounded` 的物体传递。拟合缓存绑定实际模式、预算、seed、
裁剪平面及突出量策略。碰撞检查、附着 link 碰撞策略和 native 容量一致性检查仍生效。

Payload 拟合在应用既有 scale 和变换后，按每个部件在物体局部坐标系中的精确顶点和
面内容排序；capture link 与 collision ID 不决定顺序。部件内部拓扑和重复部件均保留。
单部件拟合保留原有输入与摘要；多部件拟合可能改变，必须重新生成球体证据并验证。
现有 `capture_arm_alignment_facts` 返回原生拟合附着球与拟合网格摘要，可用于生成前
检查；生成器应复用这条运行时路径，不应复制私有网格组装实现。

每次调用 `plan_cspace` 前，Mission 都会比较 captured world 与原生 cuRobo fact。
model/layout identity 与有序 joint-state digest 必须精确相等。固定且不可配置的阈值如下：

| Fact | position/center/vertex | orientation/radius |
| --- | ---: | ---: |
| robot root | 1 µm | 1 µrad |
| FK link | 2 mm | 0.5 度 |
| 154 个 G2 基础 collision sphere 加实际 attached 集合 | 2 mm | radius 1 µm |
| admitted obstacle mesh | 1 mm 对称 nearest surface | ID/source-asset digest 精确相等；loaded local surface 按每坐标 1 µm attest；pose 平移按逐 object float32 ULP 上界、姿态角按 1 µrad attest |

oriented triangle-surface identity 先按 float32 语义将坐标量化到 1 µm，仅对每个三角形
的循环 vertex rotation 归一化，再排序三角形集合；它忽略 vertex ID、face 顺序、同向重复面和
collision-degenerate 面。反向 winding 仍不同，因为 collision sign 可能依赖它。cuRobo
`process=True` 可在固定的 local 每坐标 1 µm attestation 边界内合并重复顶点或重建 face
index；更大的 surface 变化会 fail closed。loaded world `content_sha256` 保留为 actual-checker
证据；它与 source-world digest 不等以及 raw indexed-topology 差异只是 diagnostics，对称 1 mm
world-space nearest-surface gate 仍是 blocking。

每个 loaded obstacle 的 pose 平移 gate 使用 L∞ 距离，上界为
`32 * float32_ulp(max(1 m, max(abs(expected_position))))`；完整 position vector 共用同一个
scale，接近零的轴也不例外。姿态角仍限制为 1 µrad。每条 alignment event 都保留逐 sample
的平移误差 p50/p95/p99/max、各轴/L2/角度最大值、阈值范围，以及最差 object 的 delta、
scale、float32 ULP、multiplier 与最终阈值。

缺失任何 fact 或超过任一阈值，都会在规划前拒绝 Motion。每个 sample 都会发布为
`mission.curobo.alignment.sample`，并通过公共 visualization 服务把实际 loaded collision
checker 中 admitted 的碰撞体、机器人 collision sphere 与 attached-payload sphere 渲染成
实体；不再绘制 mesh/球线框、root 坐标轴或 link-error segment。同时写入
`mission.curobo.alignment` metric series。仅在状态转换时触发的 alarm 会在首次拒绝时
立即报告，并仅在连续三个 sample 被接纳后报告恢复。

私有 adapter 将 loaded-checker fact 冻结为 Mission 内存中的 projection，供 alignment
和实时可视化使用。Mission 不再写出离线碰撞 PLY、object/range manifest 或填充 surface
PNG 预览，也不再发布 `mission.curobo.alignment.artifact`。observer 使用保留的 alignment
sample、content digest、metric、alarm 和实时实体 overlay；规划不再等待碰撞产物的
序列化或磁盘写入。

FastSim 公开 composed-Stage collision capture 几何与送入 cuRobo 的 world 都是完整的
索引三角 surface，不是线 mesh。最终几何证据从实际 loaded collision checker 回读，
不是用 materializer 输入重建。公共 debug 传输使用 resource-backed mesh instances：
碰撞体按实际 world-space triangle surface 显示，碰撞球使用共享 unit-sphere resource 加
位置和半径实例化。`world_filter_radius` 的保守 bound 与闭区间相交即保留对象；完全位于
bound 外的对象不进入 loaded checker、数值 surface gate 或实体 overlay。数值验收仍在
内存中完成，并在规划前核验实际加载的几何。

通过 gate 的同状态 Joint/Pose Motion 仍会真实调用 cuRobo v2 planner；返回的每个
waypoint 都必须保持 captured state。随后 Mission 在不提交 control chunk 的情况下记录
验收成功。非同状态结果会执行 strict revalidation，转换成精确多帧手臂
`ControlChunk`，并用 one-shot 公共 planning handle 通过 scoped control session 提交。
必须达到 controller convergence；frozen carrier joint 绝不会下发。

当前 checkout 中的第三方 cuRobo 已改用 Warp 1.13 的公共
`wp.device_from_torch` API，替换旧的 `wp.torch.device_from_torch` 调用。CPU 与真实
CUDA mesh-cache 回归均已通过，因此当前 checkout 中这个具体的依赖边界已修复。
这不等于声称 G2 八个验收 case 已全部端到端通过。把 mesh 转成 OBB、关闭
mesh collision 或静默丢弃 mesh 仍会削弱已验收的碰撞合同，不受支持。

## 导航 backend

普通安装或 editable 安装 Mission 及原生导航求解器：

```bash
python -m pip install 'fastsim-plugin-mission[navigation]==0.1.17'
python -m pip install -e '.[navigation]'
```

registry id 为 `fastsim_navigation`，声明 `navigation.path_planning` 能力。
[navigation 接口](../interfaces/navigation.zh-CN.md)提供完整的 Result-based 示例。

## 真实 cuRobo 验收入口

受支持的 installed-path 验收入口是配套 FastSim-Demo 中的
`task/scenario_type_1/1b/run-curobo-alignment.yaml`，由
`curobo_alignment_observer.py` 驱动；同目录 `CUROBO-ALIGNMENT.md` 提供精确的
`isaac6` 命令、依赖兼容边界与证据状态。该路径通过公共 planning capture、Mission
固定 alignment gate、公共 visualization 与真实 v2 cspace planner 产生 Run 级证据。

直接构造 `examples/real_user_smoke.py` 只是内部 backend 开发 probe，不能作为 installed
Plugin 的 sealed 手臂 control admission 或 G2 world-alignment 验收证据。

cuRobo MotionPlanner 按独立预声明碰撞槽同步同一机器人的所有规划负载，单臂运动不丢弃
对侧持物。配置与校验见[规划负载](../reference/planning-payloads.zh-CN.md)。
