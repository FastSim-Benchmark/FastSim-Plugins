# 显式 QP 接触退离

自定义 `kind: pose` Motion 可选配置 `contact_exit`，预先规划从指定场景碰撞体离开的短距离平移，
再由后续普通手臂 Motion 接续。不配置时保持原 PoseMotion 行为。必须显式使用已准入的
`wholebody_qp` 求解器，并提供完整的机器人构造限速及动作限速。

```yaml
kind: pose
name: leave-button
robot: g2
ee: left_gripper_center
solver_profile: contact_qp
target:
  name: retreat-target
  pose:
    source: inline
    frame: world
    data:
      - name: outward
        position: [0.50, 0.25, 0.90]
        quaternion: [1.0, 0.0, 0.0, 0.0]
contact_exit:
  object: microwave
  geometry: captured-collision-geometry-id
  robot_frames: [finger_collision_link]
  additional_contacts: # 可选，默认 []
    - geometry: captured-second-geometry-id
      robot_frames: [second_finger_collision_link]
```

示例坐标、几何 ID 和连杆名仅作说明。应从公开场景目录取得准确的碰撞几何 ID 及所属对象，
并指定机器人模型中具有碰撞几何的连杆。整个对象、复合碰撞体、未建模连杆或持物附件都不构成
隐含接触许可。`geometry` 和 `robot_frames` 保留原单碰撞体行为；可选 `additional_contacts`
逐项声明同一 `object` 所属的其他精确非复合几何。每项分别指定自己的 `geometry` 和
`robot_frames`，不同项之间不作笛卡尔积。重复几何、其他对象和未建模碰撞连杆均拒绝。
省略或空列表保留原编码及行为。按钮靠近壳体时应逐项声明实测近接触对，声明按钮不会允许
接触壳体或把手。其他环境及自碰撞仍执行原检查；每个声明都必须解析成功，所选几何上
未声明的手指仍受普通安全间隙检查。

准入目标必须恰好包含一个位姿。从实测工具到目标的平移必须非零且不超过 100mm，方向姿态在
配置的对齐容差内保持不变。世界、机器人、实时对象/连杆及 EE 参考系沿用普通目标变换链，
包括世界偏移。任务可沿接触面的外法向指定约 20mm 的平移；执行器不推断法向，也不改变目标。

每个声明的真实几何接触对在初始及执行中都必须满足固定的 2mm 穿入上限，分离不能倒退；
脱离后不能重新进入接触。碰撞体身份缺失、新附件、运行或计划身份改变、其他碰撞、关节限位
或保持约束违反、预算耗尽均拒绝执行。本功能不改变碰撞球、网格、物理驱动或接触参数。
其他规划器报告的球代理重叠不等于这里使用的真实几何穿入量。

Mission 先规划完整的采样关节路径，再进行时间参数化并检查实际播放线段，不执行失败路径前缀。
速度上限来自已准入动作，加速度和 jerk 上限来自机器人构造，时间参数化所需上限必须齐全。
规划后以及每次密封控制提交前都需要新的重验证捕获。执行器跟踪已应用控制引用；仅明确证明
零帧应用的拒绝允许有界地重新捕获并重试。部分应用、应用情况未知、取消及已确认引用被改写
都会终止该 Motion。

成功需要后续实测捕获确认工具到达目标且所有声明接触均已脱离，仅播放完参考路径不足以成功。
后续普通 cuRobo Motion 必须独立重新捕获和规划；QP 退离成功不证明 cuRobo 接续成功。
采样几何检查及运动学时间参数化不证明连续接触力或完整任务成功。

接触退离不能与抓取声明、静止放置、withdrawal、轴保持或边界碰撞许可组合。应使用独立的
显式自定义 Motion。任务规划器及其他求解器后端不得将其静默当作普通位姿规划处理。
