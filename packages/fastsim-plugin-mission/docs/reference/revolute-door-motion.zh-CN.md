# 门交互 Motion

[English](revolute-door-motion.md) | [简体中文](revolute-door-motion.zh-CN.md)

`kind: revolute_door` 用于 `custom` Action 的 `move` 槽，在完成物理抓取后执行。
它使用 `backend: wholebody_qp`、`role: wholebody`。独立的 FastSim-WholeBodyQP
仓库负责 Pinocchio、Coal、Pink 和 OSQP；Mission 负责场景捕获、资源租约、物理
绑定、控制提交和取消，不需要修改 FastSim 或 UniRoboSim 的底层实现。

简单版本保留单手开门；**只增加可选的 `secondary_ee`**，就给同一个 QP 增加另一只手的
位置目标。省略该字段就是单手版。两种模式都会对完整模型执行自碰撞、机器人与门、
机器人与环境的避障约束，覆盖双臂和启用的底盘。增大底盘关节的正权重只降低其使用
倾向，不会关闭这些自由度。

```yaml
move:
  kind: revolute_door
  robot: g2
  ee: right_gripper_center
  solver_profile: door_qp
  door:
    object: door
    joint: hinge
    target_angle_rad: -0.872664626
  contact:
    geometry: door_recess_lip
    robot_frames: [gripper_r_left_support_link, gripper_r_right_support_link]
  secondary_ee:
    ee: left_gripper_center
    target:
      name: world_to_left_gripper_center
      pose:
        source: inline
        frame: world
        data:
          - name: assist
            position: [0.95, 0.1, 1.2]
            quaternion: [1, 0, 0, 0]
      trans: []
```

`door` 描述门对象、旋转关节和目标角度；`contact` 只描述碰撞许可，两组均必填。
单手时删除 `secondary_ee`。所有组都拒绝未知字段，可选组不能写 `null`。
不再提供 `grasp`、`tool`、`tracking` 或手填轴；显式填写会被拒绝。

主 EE 由 Motion 的 `ee` 选择，使用该帧的原点。原来的 `tool.point` 表示
相对 EE 原点的接触点偏移；直接使用 EE 后不再需要这组偏移。`tool_frame` 仍是
机器人模型中的 EE 帧选择，与已删除的 Motion `tool` 组不同。

`door.joint` 在 `door.object` 上按唯一 authored name 解析，门板参考帧自动使用该关节的
子 link。首次重新校验的捕获读取当前 EE 位置 `p0` 和门板姿态 `T_d0`，冻结
`p_local = T_d0^-1 p0`；后续参考位置为 `T_d(t) p_local`，再绕实测门轴前进一个自动步幅。
无需重复标注门侧 link、抓取点或工具侧点，碰撞 geometry 不决定运动学位置参考。
只在 Motion 开始时捕获一次，逐步重新捕获会掩盖滑移；每个新 Motion 都建立自己的参考。

这以物理抓取已经建立为前提。初始误差为零是捕获方式的结果，不能证明接触或抓取成立。
进度中的 `grasp_error_m` 表示 EE 与冻结门侧参考的几何偏差，用于检测后续位置漂移，
不代表接触力。首次捕获时，不同声明接触帧上的相向接触法线可以建立几何接触证据，
对应碰撞体配对随后冻结。拉门期间至少一组原始配对必须保持沿当前两指几何中心连线
可区分的两侧表面接触点，且带符号间隙的绝对值不超过模型位置容差（同时限制穿透）。网格穿透法线
可能在三角面接缝处跳变，因此只用它建立初始配对，不逐帧重新定义配对。这允许柔顺或滚动接触，避免把 TCP
当作焊接的材料点，但不证明力闭合。接触持续成立时，圆弧从当前实测抓持位置推进，
避免允许滚动后又把工具拉回最初的焊接点。首次没有双侧接触证据时，继续跟踪捕获
参考并使用原有 TCP 漂移检查；用于诊断的门侧参考始终不重置。

### 单侧推门板

`contact.mode` 可选 `grasp`（默认）或 `push`。已经接触门板的单手使用 `push`：
要求声明的手指碰撞体处于位置容差内，压向门板的法线对目标开关方向具有有效力臂，
并持续位于初始接触侧。缺失几何、过深穿透、法向脱离或需要拉力的接触都会拒绝；
允许沿门面切向滑动。QP 使用实测手指表面接触点的位置任务，不强制冻结 TCP 与门板
的相对变换，也不要求相向抓握。`diagnostics.push_contact` 报告选中的手指、间隙和
表面点。这是几何证据，不是接触力观测。双手 `handoff` 的初始接触仍须为 `grasp`。

门轴从所选物理旋转关节读取。首次捕获时，把门轴变换到 EE 局部坐标并冻结为
`u0 = R_ee(0)^T a_h(0)`，后续约束 `R_ee(t) u0 ≈ a_h(t)`。这保持 EE 整体相对门轴
的初始倾斜，只放开绕门轴的转动；不要求 EE 的某根预设轴与门轴平行。
数值允许带复用 solver 的 `alignment_tolerance_rad`。缺少双侧接触证据时，超出该带的
实测倾斜漂移会失败；双侧接触仍成立时，QP 继续用同一锥约束修正倾斜，由实测接触
有效性决定是否允许继续。

`contact.geometry` 是捕获目录中标注的那个独立碰撞体的精确 ID（原 `handle_geometry`）。
`contact.robot_frames` 是获准接触它的机器人帧名（原 `contact_frames`），通常是指尖或
夹爪接触面。QP **只对这些帧与这一个碰撞体组成的碰撞对**免除避障距离约束；同一 link
上的其他碰撞体、其他机器人部位和环境碰撞仍受约束。列表须非空，名称须非空、唯一。
这不会建立抓取、修改仿真器碰撞开关或控制接触力。

碰撞 geometry 可以位于门板 link 或其固定后代；运行时检查它与所选旋转关节的刚性
归属，不允许用另一扇门或有额外活动关节的几何扩大许可。其 link 从碰撞目录读取，
无需用户再标注。运动学参考始终来自该门关节的子 link 和初始 EE。

无把手的门可将凹槽受力唇边手工拆成独立 mesh，并在物理资产中将其声明为**独立碰撞体**，
再由 `contact.geometry` 选择它。无需额外填写抓取 link 或点，也不要求名字包含 handle。
仅拆视觉网格不够；若物理捕获中仍与整块门板共用一个碰撞体，无法只豁免凹槽。
适配器保留捕获的三角网格，声明的凸体组件分别处理；避免上游先用整体凸包填平空腔。

`secondary_ee.target` 直接复用现有 **PoseTarget 的 `name / pose / trans`**，不再定义单独的
`tool_frame / position / weight` 配置。最终关系（`target.result`）中的目标帧就是第二工具帧，
必须存在于机器人模型中且不同于主工具帧。支持 inline、local、remote 来源；候选数据在
准入时校验并冻结。支持 world、robot、object、object_link、ee 坐标和常量、采样、查找
变换链，四元数采用 WXYZ；`trans` 必填，可为空数组。`robot` 使用对齐后的模型根，
`ee` 使用第二工具的当前姿态。

在第一次重新校验的捕获上解析完整 Pose 变换链，按生成位置与第二末端的世界距离选择
最近候选（同距按生成顺序），随后固定该世界目标；进度事件记录 `secondary_goal_index`。
这是一种确定的局部目标选择，不是全局可达性搜索。第二手仍只跟踪最终位置，朝向自由；
输入四元数会参与链式位移计算，不能在展开前丢掉。位置任务的内部权重保持 2.0。
第二手误差会输出，但不作为门运动完成的额外条件。

完成条件只读取**物理关节实测角度**，沿用内部 `RevoluteMotion` 检测器的默认容差；
不再提供 `angle_tolerance_rad`，显式填写会被拒绝。在目标方向进入内部容差或越过目标
才记录成功；预测角度、EE 误差和指令数都不能宣告成功。

`door.target_angle_rad` 必须为有限数，并受物理关节限位约束。

跟踪参数在内部推导。每周期根据捕获 EE 参考点到门轴的垂直距离 `r`、控制周期 `dt`
和模型关节速度计算前瞻角：`min(alignment_tolerance_rad, v_tan * dt / r, 剩余角度)`。
位置对齐精度用于接触和测量检查，不再额外限制指令圆弧的弦长。
其中 `v_tan` 是切向点 Jacobian 与可动关节速度界给出的参考速度上界；保持关节不贡献
速度，速度界同时受模型限速与 solver 的 joint motion 偏好约束。它用于选择参考步幅，
实际可行速度仍由 QP 的约束决定。在角分辨率限制生效时，小半径门的线性步幅按比例减小。
若半径无法在模型位置精度内分辨，或模型没有切向运动能力，则拒绝执行。

接触间隙与备用 EE/门板位置检查复用 `alignment_tolerance_m`。solver 默认位置/角度对齐精度
为 0.002 m / 0.01 rad；这些是共享模型配置，不再为每个门 Motion 增加跟踪旋钮。命令预算为
`ceil(motion_timeout_s / dt)`；用尽预算后仍允许最后一次实测完成检查，但不能再发命令。
外层 Motion 墙钟超时仍然有效。预算和超时只能判失败，不能代替实测完成条件。

旧平铺字段直接拒绝。原 `handle_geometry/contact_frames` 移入
`contact.geometry/robot_frames`。删除 `grasp`、`tool`、`tracking`、所有手填轴以及
`angle_tolerance_rad`；第二手目标使用上述 PoseTarget。重新编译 Plan，旧 checkpoint
不应跨新 Plan 复用。

Blueprint 参数绑定允许修改已有数值叶节点，包括 inline 第二手候选坐标；对象、关节、
接触 geometry、机器人帧、Pose 名称和外部来源身份在准入时冻结，不允许绑定替换。

执行前必须已建立物理抓取，本 Motion 不创建焊接、门电机或接触力控制器。
后续观测由上述接触证据或备用位置检查验证。`contact.geometry` 不接受 compound。
主手保持相对门轴的初始倾斜而允许绕门轴自由旋转；双方共用全身 QP 速度变量和硬约束，
第二手使用加权目标而非严格任务优先级。运动几何和物体速度每次从重新校验后的实测状态读取，没有
人为的门角度等待阈值或绕行中间点。步数和 Mission timeout 耗尽均属于失败。

## 安装与控制契约

在 Python 3.12 的 `isaac6` 中安装独立求解器仓库和 Mission 的可选 `wholebody` extra。
不使用该后端时，Mission 不导入 QP 原生依赖。物理执行使用三层声明：

```yaml
door_qp:
  robot: /assets/robot.yaml
  solver: /assets/qp.yaml
  profile: /assets/profiles.yaml#door
```

在机器人资产中设置 `reference_link: mobile_base_link`（与 `schema`、`urdf` 同级）。
它属于 Mission 机器人公共映射，同时用于坐标对齐和 1 m 筛选，不进入求解器配置。
`profile.base_link` 定义求解链范围，与物理参考 link 可以不同。
以下为仅构造数值后端的配置示例；直接声明缺少机器人映射，不能用于物理开门：

```yaml
door_qp:
  backend: wholebody_qp
  role: wholebody
  config:
    urdf_path: robot.urdf
    tool_frame: right_gripper_center
    geometry_backend: cuda
    dt: 0.02
    safe_distance: 0.02
    activation_distance: 0.12
    max_iterations: 10000
    joint_motion:
      joint_mobile_forward: {speed_limit: 0.12, weight: 0.6}
      joint_mobile_side: {speed_limit: 0.12, weight: 0.6}
      joint_mobile_yaw: {speed_limit: 0.25, weight: 0.6}
    held_joints: [idx71_gripper_r_inner_joint1, idx31_gripper_l_inner_joint1]
    held_joint_targets: {idx71_gripper_r_inner_joint1: -0.78, idx31_gripper_l_inner_joint1: 0.0}
    excluded_frame_pairs: []
    allowed_static_contacts: {}
```

必须按实际机构提供经核对的自碰撞排除列表，通用默认值不排除任何几何对。轮地接触可用
明确的静态接触豁免，但该配置不能豁免动态物体或任何门几何。物理组件必须一次授权包含
**所有独立求解关节**的 joint-position 控制组。G2 的 mimic 约化模型有 35 个独立速度
坐标，不应独立指令 mimic 从关节。`dt` 必须符合授权的最大指令频率；机器人和门都必须
出现在插件编译后的绑定集合中。

每次指令通过公开的 collision-aware planning capture 和一次性重新校验提交凭证执行。
QP 直接使用重新校验后的实测状态，包含门角度和运动几何。所有机器人关节以
`ALL_FRAMES_APPLIED` 原子提交，之后重新观测；角度已达标时不再提交新运动段。
场景重置、重复时间戳、几何布局变化、模型帧不一致、QP 拒绝、缺少提交凭证或控制失败
都会拒绝执行并释放资源。取消沿用已有提交取消及等待结算流程。

支持基本几何、声明的凸网格及原始三角网格，不支持的资源表示及非均匀缩放曲面会明确拒绝。
适配器会对照捕获的物理帧检查所有有碰撞几何的 URDF 帧；这不能证明两个不同网格资产
完全相同。

这是局部微分控制器，可能停在局部极小值，不能保证任意第二 EE 目标都能在门达标前到达。
离散、线性化的硬约束不构成任意跟踪误差、时延或接触动力学下连续物理无碰撞的证明；
QP 拒绝也不是经过认证的急停。单元及契约测试与完整 G2 场景验收、端到端控制频率测试
分别报告。

`PosePathMotion`、`pose_path`、其路径展开和 MPC session helper 已删除，旧配置会在
严格解码时失败。导航共用的轨迹工具和独立 cuRobo MPC 后端接口保留。

位置参考从上一条指令持续积分，运动学和碰撞约束始终使用实测状态。非保持关节的指令
跟踪误差超过 `max_tracking_error_si`（默认 0.05，单位为关节 SI 单位）会拒绝执行。
锁定坐标在当前实测位置具有零 QP 速度，未受本次指令控制的夹爪不能提供虚构的避碰运动。
驱动参考独立保留上一条完整应用的指令，包括已完成的物理关节保持；被动坐标跟随新测量。

被动闭环关节的实测值轻微超出 URDF 限位时，仅在既有位置/角度模型精度范围内
取边界值。数值状态与保持约束使用同一数值，保持模型零速度；原始观测不变，
`passive_limit_adjustments` 显式记录实测值和模型值。更大的偏差仍拒绝，主动关节
限位不放宽。
所有标量关节在建立数值状态和保持约束前，会修正 float32 精度内的限位舍入偏差
（上限为 `32 * float32.eps * max(1, abs(bound))`，单位为关节 SI 单位；与几何对齐
一致，为多次位姿/关节转换留出数值误差预算）。
`joint_limit_roundoff_adjustments` 显式记录这些修正，原始观测和 URDF 限位不变；
更大的主动关节保持越限仍拒绝执行。
`held_joint_targets` 仍检查锁定成员和标量限位，但不覆盖实测锁定位置或重新建立物理抓握。
没有已应用参考时以实测位置初始化。这保留已有位置驱动预载，不估计接触力。

## 基于几何的拉门到推门切换

本节为上述单手/辅助位置模式的扩展：协作模式使用预设的局部尖端偏移，
并以推门阶段的实测角度进展作为完成条件之一。

在 custom Action 的 `revolute_door` Motion 中添加 `handoff`，启用 Mission 的
`pull → release → push` 阶段决策。只添加 `secondary_ee` 仍保留原来的固定世界坐标
位置目标，不会释放拉门手。

```yaml
# custom Action 的 move Motion 内字段；contact.robot_frames 必须匹配 right_tip。
handoff:
  pull_effector: right_tip
  push_effector: left_tip
  push_geometry: door_inner_panel
secondary_ee:
  target:
    name: world_to_left_gripper_center
    pose:
      source: inline
      frame: object_link
      object: door
      link: panel
      data:
        - name: inside_push
          position: [0.35, 0.0, 1.1]
          quaternion: [1, 0, 0, 0]
    trans: []
```

`handoff.order` 默认 `support_then_release`，保留先支撑再释放的行为。
`release_then_enter` 要求上游已将辅助手准备在门外等待姿态；释放前不再挪动辅助手。
它先验证进入扫掠路径，保持拉门姿态，等待实测门板角速度持续
至少 `max(0.2, 2*dt)` 秒低于模型角度精度，再逐步松爪并完成物理退出，之后才允许
右手进入。释放／退让期间保持辅助手臂驱动；进入前再次要求门停稳，进入过程中每次
捕获都重新检查扫掠路径。释放后门运动或进入路径失效会明确失败；只有门内接触建立
后才开始推动。这要求门自身能够被动保持稳定，不会创建刹车、焊接、支撑接触或隐藏
门驱动。遥测阶段依次为 `pull`、`wait_still`、`release`、`withdraw`、
`enter`、`establish_contact`、`push`。

以上坐标仅作示例，**必须针对资产标注**。选择门内允许推动的表面点，避开储物夹、
搁架、把手和物品。标注的 +Z 轴指向允许进入的门内侧空间，四元数顺序为 WXYZ；
它描述表面朝向，不约束 EE 姿态。`link` 必须是所选门轴的子 link 或其固定后代。
`push_geometry` 必须是这扇运动门拥有的独立、非 compound 碰撞几何。
门框、储物夹和物品应作为独立障碍进入 capture，不能把包含门板和储物夹的整体凸包
一起豁免。标注点不能弥补缺失的障碍几何。

在机器人资产中声明尖端预设，`fastsim-robot/1` 和 `fastsim-robot/2` 均支持 `effectors`：

```yaml
effectors:
  right_tip:
    frame: right_gripper_center
    point: [0.0, 0.0, 0.0]
    contact_frames: [gripper_r_left_support_link, gripper_r_right_support_link]
    open_joints: {right_finger_joint: 0.04}
  left_tip:
    frame: left_gripper_center
    point: [0.0, 0.0, 0.0]
    contact_frames: [gripper_l_left_support_link, gripper_l_right_support_link]
```

link、关节名和张开目标须按实际资产填写。`point` 是以米表示的 link 局部尖端偏移；
它用于区域搜索的起始参考。推门任务从所有允许接触的 link 表面选择实测接触点，
再换算到已注册 EE 坐标系，不要求 TCP 贴入门板。两指的指身与指垫均可声明，
手掌和手腕继续避障。拉门预设的 `frame` 必须等于
profile 的 EE/tool frame，第二只手的结果 frame 必须匹配推门预设。拉门接触列表必须
等于 `contact.robot_frames`，两手接触列表不能重叠。张开关节必须是 URDF 的独立标量
关节，在拉门阶段由 profile 保持，目标值不得越限。普通自由坐标通过 QP 积分张开。
树规划契约锁定的闭环夹爪则需要单独准入的物理关节组：释放步骤通过 QP 可行性检查后，
Mission 关闭捕获、执行有界物理关节动作，再重新捕获变化后的几何，不会解锁树模型。
每次从实测位置张开不超过对应关节模型线位移或角度容差的四分之一（2 mm 线位移
容差对应 0.5 mm）。每小步请求一个 QP 周期，物理速度限制和收敛检查仍然有效。
小步之间允许全身 QP 调整夹爪位姿，已完成的调整成为下一步保持参考；其他障碍
净空不足时暂停继续张开。全部声明手指当前及向外退出路径与实测把手均满足避障距离后结束释放，
退让时保持实测的部分张开位置。预设张开目标是最大行程，不要求全开。
没有把手几何的纯数值调用则仍要求达到预设位置的模型容差范围。
这些离散检查不构成连续张爪扫掠无碰撞的证明。
退出检查使用有界的保守距离推进；当前位置有间隙但路径中途被把手挡住，不能视为
已经释放。距离界仅覆盖当前把手姿态下的纯平移，不证明后续门运动或所有场景障碍
均安全。`release_path_clear` 记录该结果；未能确认退出净空时继续逐步释放，
夹爪达到行程上限也不能跳过检查。
手指接近其他障碍时，主手位姿参考先恢复“避障距离加一个模型容差”的工作净空，
再继续张爪。该平移幅度还受当前把手净空限制，`release_pose_offset_m` 记录调整量。
仅在最小避障距离边缘保持实测位姿，不能为下一步张爪腾出空间。
释放和推动分别重新开始进展计时，不把辅助手准备耗时计入物理释放完成后的阶段。

Mission 一次性准入并解析 Pose 来源和变换链，将候选冻结在已准入门板 link 的局部
坐标系。随后每个 revalidated capture 都重新计算
`T_world_link(t) * T_link_candidate`，选定的候选索引保持不变。同一份 capture 提供
机器人位置、实测门轴状态、门板姿态和障碍几何；锚点身份变化会失败。每步不重新读取
文件或网络数据，也不重新采样。

交接模式下，标注的 +Z 指定内侧接近方向，位置仅为区域标记，不是唯一接触目标。
Mission 将实测辅助手接触表面投影到向内的三角 mesh 或盒子表面，要求法向推力产生正向
开门力矩，并按模型精度裁去铰链死区。沿内侧方向的可见性检查排除多层门板中被遮挡的
背面；最近投影不可用时继续检查其他表面候选。每步从实测几何重新选择表面参考，
保留网格空洞。这是局部投影，不证明全局可达；
QP 碰撞与关节限位仍控制指令准入。其他几何表示显式拒绝。未配置 `handoff` 时，
`secondary_ee` 仍保留点目标语义。

切换依据**实测手指表面接触点**：距选定可见内侧表面与实际门板碰撞几何均不超过模型位置容差，
且位于允许侧；仅靠近到厘米级距离不能松手。每根手指分别准入，一根在门内不代表
另一根位于错误侧时也获得豁免。距离探针半径为 1 mm。完整机器人几何还必须与所有
未豁免场景碰撞对保持净空。进入门内接近区域时，只给声明的推门 link 与指定门板
碰撞体配对放行，其他机器人部件、门框和物品继续避障。每次提交仍须通过 QP 可行性
检查。拉门手离开把手达到净空后，恢复其把手避障；丢失允许推动区域会失败。

辅助手起点较远时，拉门手先保持捕获姿态，辅助手先接近内侧区域对应的门外准备点。
准备点按门板最外侧范围、完整工具分支沿表面法向的突出范围、安全间距和模型容差
计算，选定后固定其门板局部参考，工具中心到位误差须小于模型位置容差；不把包围球
直径作为移动距离或完成容差。已在允许内侧区域的手跳过准备。默认顺序的阶段仍为 `pull`，不会重新抓握，
也没有固定开门角度门限。
默认 `support_then_release` 顺序在松手前还必须让声明的两指几何进入门内半空间。
`release_then_enter` 顺序将该步骤放在左手退出之后。进入参考由工具中心在区域上的投影、
实测指形向外突出范围、安全间距和模型位置容差计算，避免终点恰好落在避障边界上。
伸入前，末端分支上的全部碰撞几何（包括不允许接触的掌部和腕部）到进入参考的
平移扫掠路径必须避开所有未豁免障碍，
包括门板。路径被挡住时，辅助手速度保持为零，拉门手继续打开门缝。门控依据实测
几何，不设置固定开门角度或资产专属目标点，QP 避障继续有效。
`assisting_inside_path_clear` 记录此几何检查。中心须投影到区域内，指形包围范围须在
模型精度内进入内侧。完整进入路径通畅后，主手立即保持当时的实测姿态，让辅助手
进入并贴住门板；拉门、进入贴合、松爪退让、推动依次进行。进入过程中仍保持手指与
门板避障。若新的辅助手姿态使路径再次被阻挡，辅助手停止，主手恢复拉门直至路径
重新通畅；先前一次通过检查不能永久放行。进入过程中保持几何检查，
防止仅碰到门边就误认为已经伸入。此时恢复用实际手指表面接触点推动。
等待通道和进入期间，辅助手使用已有的第二末端 SE3 任务保持准备时的姿态，平移目标
按受限速度和控制周期小步推进；仅约束一个点不能保证实际运动满足仅平移的扫掠检查。
声明的手指全部进入门内后恢复表面接触点任务。
末端分支由工具帧的父关节确定，其完整几何也用于门外准备范围。主手保持并等待
辅助手进入时，仅辅助手独立臂分支可动，共同承载部分和拉门分支保持已有驱动参考。
独立臂分支截止于两个工具的共同运动学祖先，不依赖关节名称。创建门缝和后续推动
阶段恢复全身控制。
辅助手跟踪包含门板实测刚体速度，避免门匀速运动时必须保持位置落后才能跟上。
退让完成后的推动参考会去掉与目标开门切向相反的速度前馈分量，避免门回摆时单侧
推手也主动退让；已有速度、加速度限制继续有效。

拉门参考在一秒内渐变启动。推动尖端从零速度开始，接近阶段以 0.08 m/s² 渐变，
请求速度上限为 0.06 m/s。释放和退让阶段的辅助手请求速度上限为 0.005 m/s，
加速度请求为 0.005 m/s²。两只手进入同一个 QP。
实测夹爪张开后，拉门手沿向外 0.15 m 的参考，以十二秒五次曲线退让，
退让期间辅助手跟随实测门内表面，不提前推进门板。仅在退让参考已完成且主手实测
位置进入模型精度范围后，推动点才开始沿实测门轴推进；时间到达本身不能证明退让完成。
完成判定也要求已完成实测退让，并在此后产生开门进展。`primary_retreat_complete`
和 `primary_retreat_error_m` 记录该条件。实际退让距离改善可刷新无进展计时。
确认退出后恢复正常推动：角度前视步长不缩放，请求速度上限 0.02 m/s、加速度
0.08 m/s²；保留切换前的速度继续渐变，不重置或跳变参考速度。
这些是局部任务参考，不是末端速度硬约束，
也不代表已经证明整条退让路径可行；
遇到阻挡或不可达路线仍可能失败。避障约束也可能改变实际速度。需要更密集控制时降低
`solver.config.dt`，步数预算由已有 timeout 推导，仿真器也需要支持对应控制节拍。

拉门和切换均不请求、不订阅、不检查力反馈。尖端足够近即可满足接近条件，不代表已
确认施力。不需要标注切换角或力门限。无进展时限在拉门阶段为五秒，释放/推动阶段
为二十秒，为较慢的释放和退让留出时间。进展要求至少 0.005 rad 的实测开门，或以下
阶段对应的证据。拉门期间，辅助手实测接近距离减少超过模型位置容差也算进展，
包括门外准备和随后进入门内的过程。
推动阶段每次实测门角推进后，重新建立辅助手距离基准；向移动后的门面重新接近、
距离减少超过模型位置容差也算进展。仅距离变大不能重置计时或基准；释放期间，
实测夹爪向张开上限移动也算进展。丢失允许区域的检查继续有效。
完成还要求实测门角达到目标，并且推门阶段已有实测角度进展。

阶段决策由 Mission 的 `task/motions/door_execution.py` 负责。数值后端改为 `start()`，
只接收模型坐标系下的 `WholeBodyProblem(q, target, obstacles, point_tasks, joint_targets)`，
负责 reset 和求解，不接收 Motion、门目标或标注来源，也不调用 FastSim。
这替代了原 `start(motion)` 适配器契约。Mission 复用 FastSim 的公开 planning capture
和 sealed control 通道，不需要力服务或受保护底层改动。进度事件增加 `handoff_phase`
（`pull`、`release`、`push`）。诊断包括捕获与积分周期、门坐标系下的 TCP 漂移和驱动
参考偏差、模型坐标系下的主手速度、双侧接触间隙与辅助手准备状态。释放诊断还包括
每步张开目标、实测释放位置、手指到把手及其他障碍的最小净空。交接模式的
`secondary_error_m` 是手指表面到选定区域参考的距离，`push_region_point_world_m`
记录该参考，`push_contact_frame` 标识所选手指几何所属 frame，
区分实测、几何及指令跟踪证据。

`secondary_ee` 存在时必须包含 `target`。旧平铺结构
`secondary_ee: {name, pose, trans}` 会被拒绝；迁移时把这三个字段放入 `target`，
Blueprint 数值绑定路径也相应增加 `target` 层。

### GPU 几何选项

上述 profile 使用 `geometry_backend: cuda`；省略或设为 `cpu` 则纯 CPU 执行。
在 `isaac6` 中安装 Mission 的 `wholebody-gpu` extra 和独立 QP 的 `gpu` extra
（Warp 1.13）。必须有 CUDA，不会静默回退 CPU。GPU 初始化和内核编译在后端准备时
完成；流和缓冲区跨 Motion 复用，关闭后端时释放。

Mission 仍是捕获几何、位姿、速度和碰撞豁免的唯一来源，通过 `WholeBodyProblem`
把这些数值传给后端。GPU 计算保守碰撞下界与相对雅可比行，CPU Coal 查询捕获的凸体或三角网格
距离，CPU OSQP 求解动态精简后的 QP。`TRIANGLE_MESH` 保留原三角网格，
`CONVEX_MESH` 保持声明的凸体模型，不需要修改底层接口。
小场景可能因传输与启动开销而更慢，应依据实际工作量选择。

`config.geometry_device: cuda:1` 可指定当前进程可见的设备；省略时采用 Warp 当前
CUDA 设备。字段经 Mission → 数值配置 → GPU 资源所有者传递，控制内存、流及内核
启动，没有固定显卡型号或设备 0。`cpu` 模式须省略此字段。GPU 加速仅支持 NVIDIA
CUDA，尚未实现 AMD/Metal GPU 后端；兼容范围见[Warp 1.13 官方矩阵](https://nvidia.github.io/warp/v1.13/user_guide/compatibility.html)。
硬件实测目前仅覆盖当前 Linux、Python 3.12、RTX 5090 环境。

适配器不再把三角 mesh 统一转换成单个凸包，从而保留原网格空腔。几何 ID、变换、
缩放和碰撞豁免不变。如果捕获结果本身已是凸包或盒子，无法恢复上游丢失的凹部。
三角表面不提供非封闭资产的全局内外占据证明，碰撞法向不明确时拒绝数值求解，
不能据此保证物理开门成功。只读 `benchmarks/fridge_cavity.py` 使用源 USD 的三角数据
构造资源样本，经过真实 Mission 适配器检查；不替代实际 capture 集成测试。

### 物理底盘周围的障碍窗口

Mission 将**当前实测物理底盘 link 周围 1 m 闭球范围**内的保守候选，以及 Motion 声明
的接触与推门几何传给数值 QP。伸臂时仍保留这些任务依赖，没有硬编码具体资产 ID。
`robot.reference_link` 指定该物理 link 的 authored name，同时用于模型坐标对齐和障碍窗口中心。中心取重新验证 capture 中该 link 的世界位姿，再换算到求解器
模型坐标系。缺少物理 link 状态时拒绝执行，不回退到 USD 实体 root 或重建的模型 root。
范围是三维半径，不按机器人全身或 EE 扩张。

与 cuRobo 的半径规则一样，筛选考虑障碍物尺寸：中心超过 1 m 的大型碰撞体，如果
保守包围范围与球相交仍可能保留；半空间按到表面/实体侧的带符号距离判断。
包围体仅筛选障碍，不代替真实碰撞几何，不会填平 mesh 空腔。
每步随底盘和障碍的实测运动重算，碰撞豁免不变。机器人自碰撞仍在数值模型中处理。
障碍数量容量针对筛选后的列表，超限时报错，不截断遗漏。

保留完整几何目录与缓存，但适配器在转换普通远场障碍前筛选，策略在构造
`WholeBodyProblem` 前再次筛选。必需的接触与推门几何绕过两个窗口。任何部分可能
与球相交的 mesh 都整体保留，不仅按质心筛选。
数值结果不再包含远场障碍的最小距离诊断。固定 1 m 是此次指定策略，不保证覆盖任意
臂展或控制更新间高速接近的障碍。
