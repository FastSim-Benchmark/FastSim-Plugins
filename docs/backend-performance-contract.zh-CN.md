# Mission 与 Record 所需的后端集成契约

Mission 使用已有公共接口 `SceneQueryService.state(SceneQuery)` 及其
`SceneStateSnapshot` 判断静止状态，不再导入当前 Core 尚未提供的提议接口
`ScenePoseQueryService` 或 `ScenePoseSnapshot`。查询保持范围限制和状态新鲜度，
遵守 Core 的授权、撤权与 generation 检查，不回退到缓存位姿。

Record 0.3.13 仍需要下述几何订阅扩展。依赖版本下限本身不足以证明支持；
录制部署需要后端实现和联合集成验证。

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
