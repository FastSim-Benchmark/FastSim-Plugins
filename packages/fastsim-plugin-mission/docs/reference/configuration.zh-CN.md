
## 导航实际 yaw 限位

带求解器的导航会把捕获的平面 yaw 原始关节限位映射到本次请求的世界朝向分支，
通过 `NavigationPlanRequest.yaw_bounds` 传入原生 `PlanRequest.yaw_bounds`。
映射偏移为 `world_start_yaw - current_raw_yaw`；目标朝向仍允许整圈等价。
单侧限位使用一个无限端点，无限位关节不传区间。连续轨迹必须从捕获的原始关节
位置出发，并始终处于实际区间内，不能通过逐点取模代替此要求。执行阶段独立的
物理限位检查继续保留。

需要重新构建带 `yaw_bounds` 的 FastSim-Navigation 绑定；旧绑定会明确拒绝带限位
的请求。不需要新增 Action 配置字段，不改变机器人构造限位或碰撞检查。
带限位的路径保留解析直线、圆弧和旋转段，不进行可选的 Bezier 平滑，因为其内部
朝向极值尚未获得验证。
