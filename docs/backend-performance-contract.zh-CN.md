# Mission 与 Record 所需的后端集成契约

Mission 0.1.21 和 Record 0.3.13 保留新公共后端契约。Core/UniRoboSim/Isaac Lab
参考实现正交接给职责方；本次插件变更是源码集成工作，不表示已发布的 Core distribution
已经提供全部接口。依赖版本下限本身不足以证明支持，部署需要等待后端实现和联合验证。

Mission 从 `fastsim.api.scene` 导入 `ScenePoseSnapshot`、`ScenePoseQueryService`。
运行时服务必须实现 `pose_state(query: SceneQuery | None = None) -> ScenePoseSnapshot`，
返回授权范围内完整、新鲜的实体/物理连杆 pose 和 twist，包括同 tick 状态写入。
快照携带 run/generation/tick/time/capture time 与目录身份。Core 保留授权、撤权及身份检查。
UniRoboSim 对应扩展为 `PlanningScenePoseWorld.planning_scene_pose_state(environment_index=0)`，
返回 `PlanningScenePoseState`；不支持的 World 明确拒绝。

Record 几何录制在原 render-state 订阅参数之外传入 `geometry_ids`、`geometry_rate_hz`。
帧中的 `geometry_states` 包含 `GeometryRenderState`：几何 ID、米制世界位置和 xyzw 朝向。
几何应按独立频率与状态帧共享同一次权威采集。每次采集/发布事务要冻结订阅选择；
原生读取期间新增或关闭订阅不能使该帧失效。

后端关节目录需要以 SI 单位提供实际原生速度/力限制，Mission 不猜测缺失值。
可选 IsaacLab 位置/速度目标版本提交必须保留每步的力、执行器计算和 wrench，
原生部分提交失败后使提交缓存失效。

接口可用之外仍有已知验收事项：Mission 的稀疏位姿采样会混叠周期运动，更强的窗口
证据需要 Mission/后端协作；选择运动状态读取应按请求连杆批处理，不能对稀疏查询
无条件下载整个 articulation。不得以放宽容差或减少规划迭代掩盖这些问题。

部署前需针对交付版本验证导入、授权/generation、同 tick 写入、动态订阅、完整 3D 录制、
取消、reset 和关闭。使用 FastSim 自带入口、正常规划预算和相同录制内容完成集成验证。
本次没有引入旧快照回退或模拟器私有 API 绕行。
