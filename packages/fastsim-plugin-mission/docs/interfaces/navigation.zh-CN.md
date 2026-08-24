# 导航路径规划契约

UniSolver 将 `fastsim-navigation` 暴露为 `fastsim_navigation` backend。该
backend 提供与仿真器无关的 SE(2) Hybrid A* 全局路径规划，并声明
`Capability.NAVIGATION_PATH_PLANNING`；它不声明实时 MPC 能力。

`NavigationCostmap` 是该 backend 当前的公共 solver 输入。它的上游 adapter
负责 projection、高度过滤、rasterization、gap closing、inflation 和 footprint
policy，这些操作都不属于 `fastsim_plugin_mission.task.unisolver.core`。未来可以在 navigation backend 内实现直接
`CollisionWorld` 输入，而不改变这一所有权边界。

在 FastSim Plugin 部署中，该上游 adapter 是 `scenario`。Navigation 不会
保存机器人 USD/URDF，也不会查询 simulator。每个带 profile 的 Navigation Motion
求解前，Plugin 都请求一个与当前 Observation 精确一致的 Geometry snapshot，按
revision 与 digest 复用静态 entity/link collision model，并取得新的 root/link
pose。随后它把当前机器人与所有已成功 attach 的物体投影为机器人局部坐标下的
保守 `MultiPolygonFootprint`；Planner 同时接收该 footprint 与冻结、规范化的
`CollisionWorld`。

预计算的每 link cuboid 只需各做八个角点变换。sphere、cylinder 与 capsule 使用
保守的 16 边形 bound；triangle mesh 必须携带保守静态 `bounding_radius`。投影不按
高度裁剪，会覆盖全部随机器人运动的 geometry；map 侧障碍物高度过滤仍是独立的
上游 policy。由于实时 link pose 来自 Geometry Service，navigation backend 内不
需要 Pinocchio。如果某个部署使用 Pinocchio 计算 pose，该计算应位于产生 Geometry
的 adapter 边界。

携带物体的静态信息与机器人 geometry 使用同一 cache 路径。请求声明其 model token
后，后续 service 响应可以省略未变化的 object model，但每次求解仍必须返回实时
pose。只有 attachment tail 成功后，该 object 才进入 footprint；Action retry 恢复
也会恢复 Action 前的 attachment selection。

使用以下命令安装可选依赖：

```bash
python -m pip install -e '.[navigation]'
```

backend 生命周期是显式的。构造过程只执行轻量工作，`build()` 加载原生
binding，`update_costmap()` 完整替换缓存的代价地图及其原生 planner。
`plan_path()` 不读取仿真器，也不修改代价地图。所有可能失败的操作均返回
`Result`；无路径、超时、取消、无效输入、过期 revision 和缺少可选依赖均以
类型化的 `NavigationError` 值返回。

```python
from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import (
    FastSimNavigationBackend,
    FastSimNavigationConfig,
)
from fastsim_plugin_mission.task.unisolver.core import Err, FrameId, Ok
from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    NavigationCostmap,
    NavigationPlanRequest,
    NavigationPose2D,
)

frame = FrameId.world()
solver = FastSimNavigationBackend(FastSimNavigationConfig())

match solver.build():
    case Err(error):
        raise SystemExit(error.message)
    case Ok():
        pass

costmap = NavigationCostmap(
    frame_id=frame,
    cells=tuple(tuple(0 for _ in range(40)) for _ in range(40)),
    resolution=0.1,
    revision=1,
)
match solver.update_costmap(costmap):
    case Err(error):
        raise SystemExit(error.message)
    case Ok():
        pass

request = NavigationPlanRequest(
    start=NavigationPose2D(frame, 0.5, 0.5, 0.0),
    goal=NavigationPose2D(frame, 2.5, 2.5, 0.0),
    footprint=CircleFootprint(0.1),
    robot_revision=1,
    goal_revision=1,
)
match solver.plan_path(request):
    case Ok(path):
        print(path.poses)
    case Err(error):
        print(error.code, error.message)
```

代价地图使用行优先布局，第一行对应世界坐标的 `y=0`。数值 `0`、
`1..252`、`253/254` 和 `255` 分别表示自由区域、渐变代价、障碍物和未知
区域。长度单位为米，yaw 单位为弧度，每个 pose 和代价地图都带显式
`FrameId`。路径只包含 Python 标量、tuple、冻结 dataclass、enum 和不可变
诊断 mapping。
