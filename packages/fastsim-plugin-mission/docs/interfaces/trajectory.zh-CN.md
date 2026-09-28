# 关节轨迹时间参数化

`fastsim_plugin_mission.trajectory` 将已有折线或解析 SE(2) 曲线路径转换为起止静止、满足显式
关节速度、加速度和加加速度上限的参考轨迹。它负责时间安排，几何规划和反馈控制由各自
模块负责。目前 Mission 接入带 `solver_profile` 的 `NavigationMotion`；直接导航和
cuRobo 机械臂继续使用各自现有执行流程。使用本模块需要安装包的 `[navigation]` extra。

## 机器人集成方传入的配置

以下映射放在 Mission 插件的 `config` 内。profile 名必须与 Motion 的 `solver_profile`
相同，关节键必须与公共控制目标的 joint IDs 完全一致。数值仅为示例测试数据，不是任何
机器人的推荐参数；请根据实际执行器、机构、负载和控制器替换。

```yaml
trajectory_limits:
  navigation:
    max_samples: 4096
    joints:
      base_x:
        position_unit: m
        max_velocity: 0.4
        max_acceleration: 0.8
        max_jerk: 2.0
        stationary_velocity_tolerance: 0.001
      base_y:
        position_unit: m
        max_velocity: 0.4
        max_acceleration: 0.8
        max_jerk: 2.0
        stationary_velocity_tolerance: 0.001
      base_yaw:
        position_unit: rad
        max_velocity: 0.5
        max_acceleration: 1.0
        max_jerk: 3.0
        stationary_velocity_tolerance: 0.001
```

位置单位只能为 `m` 或 `rad`；相应导数单位分别是 `m/s`、`m/s²`、`m/s³` 或
`rad/s`、`rad/s²`、`rad/s³`。导数上限必须为有限正数，表示正反方向对称幅值。
这些是逐轴上限，不是向量合速度上限。可选 `min_position`、`max_position` 使用位置
单位，省略表示对应一侧无界。角度使用连续、已展开的关节位置。Mission 将导航 yaw
转换到实测关节的角度分支；转换后超出位置区间则拒绝。

`stationary_velocity_tolerance` 必填，必须有限且位于零到该关节 `max_velocity` 之间。
最终封存观测必须包含各关节匹配单位的有限速度。速度超出容差时有界重新规划；缺失或
无效数据直接失败。参考轨迹假定起点速度和加速度均为零。容差用于接纳测量噪声，不证明
物理状态严格静止，也不代表已测得起点加速度。

Mission 在捕获带规划器的导航之前要求约束完整。字段缺失、未知字段、单位错误或关节
不匹配均失败，不使用固定默认速度。`max_samples` 默认 4096，可设为 2..4096，包含
端点。`motion_duration_s` 是最短执行时间；`motion_timeout_s` 限制捕获、规划、轨迹
生成、交接和控制器收敛的整个过程。仅执行时长小于超时，不代表整个过程的剩余时间足够。

## 折线 Python 接口

独立模块不需要仿真器、capture 或 Mission 实例：

```python
from fastsim_plugin_mission.trajectory import (
    JointLimits, TrajectoryRequest, parameterize_polyline,
)

trajectory = parameterize_polyline(TrajectoryRequest(
    waypoints=((0.0, 0.0), (0.5, 0.0), (0.5, 0.3)),
    limits=(
        JointLimits("slide", "m", 0.4, 0.8, 2.0, min_position=-1, max_position=1),
        JointLimits("turn", "rad", 0.5, 1.0, 3.0),
    ),
    sample_period_s=0.01,
    max_duration_s=20.0,
    minimum_duration_s=0.0,
    max_samples=4096,
))
print(trajectory.duration_s, trajectory.positions[-1])
```

有序 `JointLimits` 必须与每个路径点的轴顺序一致。请求支持 1..128 个关节、1..4096 个
路径点、2..65536 个输出样本，Mission 将输出上限收紧至 4096。
不可变 `TimedTrajectory` 返回 `joint_ids`、`position_units`、`times_s`、`positions`、
`velocities`、`accelerations`、`stop_indices` 和 `backend`。首个样本时间为零，间隔为
`sample_period_s`。停点索引包含起终点和折角，其参考速度、加速度均为零。
无位移路径仍输出至少一个采样周期的保持指令。

每段直线用 `q = start + delta * s` 表示。标量导数上限等于所有运动轴的对应关节上限
除以 `abs(delta)` 后的最小值。Ruckig 仅在本地计算单自由度 `s: 0 → 1` 的起止静止
运动。严格同向共线段可以合并，真实折角和反向处停稳。不做样条拟合，不调用 cloud
waypoint 接口，保留原路径几何。因此包含大量细小折角的路径可能执行较慢。
每段时长向上取整到采样网格，只减速，不提高导数。沿原线段运动也保留输入的位置边界。

`TrajectoryError.code` 区分 `INVALID_INPUT`、`POSITION_LIMIT`、`BACKEND_UNAVAILABLE`、
`BACKEND_FAILED` 和 `BUDGET_EXCEEDED`。时长或样本数超限时在分配输出之前拒绝，
不静默降级或放宽约束。

## Mission 使用的解析 SE(2) 接口

Mission 使用 `SE2TrajectoryRequest` 和 `parameterize_se2`。Navigation 0.1.5 导出真实
CUDA 直线、Dubins 圆弧和旋转段；Mission 通过 `NavigationPath.segments` 保留这些段，
将起点转换到 embedded joint 坐标系并展开 yaw。规划完成后不重新拟合圆弧。
输入采样点必须符合解析段，每个区间都必须有对应段；证据缺失或不一致直接失败。

```python
import math
from fastsim_plugin_mission.trajectory import (
    JointLimits, SE2Segment, SE2TrajectoryRequest, parameterize_se2,
)

arc = SE2Segment((0.0, 0.0, 0.0), math.pi / 2, 1.0, 0.0, 60)
trajectory = parameterize_se2(SE2TrajectoryRequest(
    waypoints=tuple(arc.position(i / 60) for i in range(61)),
    limits=(JointLimits("x", "m", 0.5, 0.8, 2),
            JointLimits("y", "m", 0.5, 0.8, 2),
            JointLimits("yaw", "rad", 0.8, 1.2, 3)),
    sample_period_s=0.01, max_duration_s=30.0, segments=(arc,),
))
print(trajectory.duration_s, trajectory.stop_indices)
```

此独立示例仅定义几何及示例约束，没有碰撞地图。在 Mission 中，段的 `start`、有符号
`length`、`curvature`、`rotation` 和 `sample_count` 来自已接纳的原生规划结果，
不能任意改写样本数。同一段内的所有点共享一个标量时间律；同曲率、同运动方向的段可以
保守合并。剩余曲率突变、反向和旋转切换处仍将速度、加速度降至零。圆弧与直线的连接并不
自动具有连续曲率，只有规划器已提供合规平滑过渡时才连续通过。

对 `q(s)`，时间参数化会同时约束三个链式求导式：

```text
速度     = q' * s_dot
加速度   = q' * s_ddot + q'' * s_dot²
加加速度 = q' * s_jerk + 3*q'' * s_dot*s_ddot + q''' * s_dot³
```

使用每轴保守导数界确定 Ruckig 的标量约束，包含向心加速度和曲率相关 jerk；还会解析
检查原采样点之间的圆弧位置极值。每帧进度最多跨越一个原生验证区间
（`1/sample_count`）；规划器预留完整扫掠步长的碰撞余量，覆盖连续曲线和受限的线性
插值弦段。因此极窄间隙可能被拒绝。几何和碰撞工作仍在最终 authority seal 前完成，
封存后不重复整条路径碰撞扫描。该采样包络不覆盖物理跟踪误差。

输出 backend 为 `ruckig-scalar-se2/1`。有受支持 GPU 时，可运行
`FASTSIM_NAVIGATION_REAL_CURVES=1 python -m pytest -q tests/trajectory/test_native_se2.py`，
检查已安装 CUDA 规划器、Mission 坐标转换和限速后轨迹的碰撞状态。

## 交接、时间证据与物理保证范围

Mission 在最终 capture 复核之前通过保留生命周期的 worker 计算参考轨迹；取消时先等待
worker 退出，再释放资源。确认尚未执行的 freshness 拒绝复用同一参考轨迹；规划依赖或
起点改变则重新生成。既有碰撞规划保证仍与未变的路径几何和规划依赖绑定。

`mission.navigation.planned` 新增 `trajectory_compute_ms`、`trajectory_backend`、
`trajectory_sample_count` 和 `trajectory_stop_count`，停点数包含端点。
`curve_segment_count` 记录原生曲线段数；提交导航摘要除采样点和方向外，也包含曲线段数据。
`trajectory_compute_ms` 包含 worker 调用和调度时间；既有 `submission_duration_s` 表示计划执行
时长，不是实测收敛时间。这些信息随控制成功完成后的 planned 事件发布，不是实时进度
事件，也不代替失败时的耗时报告。

连续参考轨迹具有连续的位置、速度、加速度（C2）和有界 jerk。Mission 当前将位置样本
交给 Core 的 `LINEAR` 插值。分段线性回放在采样点有斜率变化，即使位置样本的离散差分
满足上限，也不继承连续加速度、jerk 保证。下游仍可通过可复用接口获取速度、加速度数组。

本模块不建模力矩、电机出力、摩擦、惯量、随负载变化的限制或控制器增益。机器人集成方
负责根据物理属性给出有效约束；完整力矩可行性需要动力学模型及相应约束求解器。
实际振动与跟踪误差仍需使用你们提供的机器人参数和控制器测量验证。


Mission 在移动轨迹原有的整数采样网格上追加终点静止保持。每个保持时间戳由完整采样
序号乘原采样周期计算，避免“已有时长加偏移量”引入额外浮点舍入。路径采样、采样频率、
运动限位、保持长度和 Core 严格的时钟准入检查均不改变。

## 连续导航交界（Navigation >=0.1.7）

原生规划器优先连续行驶；可选优化无法满足空间、转弯半径或工作预算时，保留已验证路线。
`NavigationSegment.control_points` / `SE2Segment.control_points` 携带八个 Cartesian
Bezier 控制点，旧有运动段为空元组。后端保留控制点，Mission 将其转换到关节坐标系，
并纳入路径证据摘要，不在执行阶段拟合新路线。

Bezier 的 `length` 是带符号的参数跨度，朝向由前进/后退切线决定。C2 连续交界共享
非零速度和零标量加速度，各段 Ruckig 曲线分别遵守速度、加速度、加加速度和采样包络
限制，同一连续行驶区间采用统一时间缩放。剩余曲率突变、换向和旋转切换仍然停车。
Bezier 的位置限位采用控制点与切线凸包作保守检查。

路径诊断保留 `continuity_blends`、`continuity_stops`、碰撞和几何拒绝次数，以及
`continuity_budget_exhausted`。保留停车不证明不存在其他平滑路线。纯位置播放仍然是
连续参考的近似，实际跟踪误差需要额外余量。

## 手臂捕获重试诊断

cuRobo 手臂捕获被 `CAPTURE_STALE` 拒绝后，Mission 在重试前记录
`cuRobo arm capture retry`，包含 motion 序号、求解器 profile、尝试序号、capture ID、
错误码及原始原因。即使后续反复规划耗尽动作总超时，也能保留此前拒绝原因。
该日志不改变捕获容差、碰撞检查、重试次数或提交策略，也不证明该动作已执行。
