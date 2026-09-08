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
  arm: whole_body
  solver_profile: door_qp
  door:
    object: door
    joint: hinge
    target_angle_rad: -0.872664626
  contact:
    geometry: door_recess_lip
    robot_frames: [gripper_r_left_support_link, gripper_r_right_support_link]
  secondary_ee:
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

主 EE 由 solver 的 `tool_frame` 选择，使用该帧的原点。原来的 `tool.point` 表示
相对 EE 原点的接触点偏移；直接使用 EE 后不再需要这组偏移。`tool_frame` 仍是
机器人模型中的 EE 帧选择，与已删除的 Motion `tool` 组不同。

`door.joint` 在 `door.object` 上按唯一 authored name 解析，门板参考帧自动使用该关节的
子 link。首次重新校验的捕获读取当前 EE 位置 `p0` 和门板姿态 `T_d0`，冻结
`p_local = T_d0^-1 p0`；后续参考位置为 `T_d(t) p_local`，再绕实测门轴前进一个自动步幅。
无需重复标注门侧 link、抓取点或工具侧点，碰撞 geometry 不决定运动学位置参考。
只在 Motion 开始时捕获一次，逐步重新捕获会掩盖滑移；每个新 Motion 都建立自己的参考。

这以物理抓取已经建立为前提。初始误差为零是捕获方式的结果，不能证明接触或抓取成立。
进度中的 `grasp_error_m` 表示 EE 与冻结门侧参考的几何偏差，用于检测后续位置漂移，
不代表接触力或独立的抓取判定。

门轴从所选物理旋转关节读取。首次捕获时，把门轴变换到 EE 局部坐标并冻结为
`u0 = R_ee(0)^T a_h(0)`，后续约束 `R_ee(t) u0 ≈ a_h(t)`。这保持 EE 整体相对门轴
的初始倾斜，只放开绕门轴的转动；不要求 EE 的某根预设轴与门轴平行。
数值允许带复用 solver 的 `alignment_tolerance_rad`，超出该带的实测倾斜漂移会失败。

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
当前每个网格碰撞体会建立凸包；应适当分解凹槽周边几何，避免凸包填平空腔。

`secondary_ee` 直接复用现有 **PoseTarget 的 `name / pose / trans`**，不再定义单独的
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
其中 `v_tan` 是切向点 Jacobian 与可动关节速度界给出的参考速度上界；保持关节不贡献
速度，速度界同时受模型限速与 solver 的 joint motion 偏好约束。它用于选择参考步幅，
实际可行速度仍由 QP 的约束决定。在角分辨率限制生效时，小半径门的线性步幅按比例减小。
若半径无法在模型位置精度内分辨，或模型没有切向运动能力，则拒绝执行。

EE 相对门板参考的位置误差复用 `alignment_tolerance_m`。solver 默认位置/角度对齐精度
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
模型位置对齐精度用于拒绝捕获之后的 EE/门板位置漂移。`contact.geometry` 不接受 compound。
主手保持相对门轴的初始倾斜而允许绕门轴自由旋转；双方共用全身 QP 速度变量和硬约束，
第二手使用加权目标而非严格任务优先级。运动几何和物体速度每次从重新校验后的实测状态读取，没有
人为的门角度等待阈值或绕行中间点。步数和 Mission timeout 耗尽均属于失败。

## 安装与控制契约

在 Python 3.12 的 `isaac6` 中安装独立求解器仓库和 Mission 的可选 `wholebody` extra。
不使用该后端时，Mission 不导入 QP 原生依赖。示例 profile：

```yaml
door_qp:
  backend: wholebody_qp
  role: wholebody
  config:
    urdf_path: robot.urdf
    tool_frame: right_gripper_center
    reference_link: mobile_base_link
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

支持基本几何和每个碰撞体独立的网格凸包，不支持的资源表示及非均匀缩放曲面会明确拒绝。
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
`held_joint_targets` 保留接触下经过标定的夹爪闭合设定点，必须属于 `held_joints`
且处于标量 URDF 限位内；未明确给出目标的保持关节维持其初始实测位置。
该配置保持已有位置驱动预载，不估计接触力，也不替代物理抓取建立。
