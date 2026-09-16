# 碰撞世界与机器人根位姿契约

本文档定义 UniSolver backend 共用的稳定碰撞输入，也是唯一的公共 3D 环境表示。

## 所有权边界

上游仿真器或机器人状态提供方负责 USD 数据、坐标系发现、铰接正向运动学以及
权威实时状态。上游向 UniSolver 提交规范化的 object pose、已经求解完成的
铰接 link pose、静态碰撞几何、机器人关节观测和机器人运动链根位姿。
UniSolver 保留最近一次显式接受的碰撞世界，但不会成为仿真状态的权威来源。

机器人拓扑、关节限制、planning joints、locked joints、自碰撞、末端 link，以及
arm planner 使用的机器人碰撞模型属于 backend 配置。对于 cuRobo，它们来自
cuRobo 的 YAML/URDF 配置。用于投影导航 footprint 的真实机器人 collision geometry
则来自 FastSim 公共 collision-aware planning capture，不作为 navigation 自己持有的
第二份机器人模型保存。

## FastSim Geometry snapshot 来源

FastSim `0.1.0a20` 提供一份完整 coherent planning-capture view：scene catalog/state、
entity/link/articulation state、frames、geometry catalog/transforms、resource refs 与
attachment state 共用同一 authority revision。当前接口每次 capture 都重新发布这份完整
envelope；它与公共 `scene.geometry@2` 的按 ID transform 读取和 delta subscription API
不同，Mission 导航目前没有申请后者。

Mission 按 entity/geometry ID 消费动态状态。导航把校验过的 immutable mesh bytes 存入按
公共 `resolution_key` 索引、同时受条目数与字节数约束的 LRU；后续 capture 若 key 相同，
无需再次 resolve/read payload。Mission 不缓存展开后的 Python mesh，也不声称后续 a20
capture 只包含 pose。导航会把选中的公共 collision publication 直接投影为二维 adapter
输入；arm adapter 则可以在调用 planner 前物化规范的 `CollisionWorld`。两条路径都不会
让 FastSim service client 进入 UniSolver。

cache 与动态 table 可按 entity/geometry ID 单独寻址。`GeometryQuery(entity_ids=...)` 与
transform delta 是未来 selective upstream feeder 的 adapter seam，不是当前 Mission
运行链。未来 deformable shape provider 必须发布独立 revision 的 shape update；只有
rigid geometry 才能仅靠 pose delta 更新。

Plugin snapshot 可以同时包含当前机器人、环境与 Task-bound object。其中的
`robot_entity_id` 与 attachment 集合告诉 Planner 哪些 object 会随机器人移动，
不得把它们当作普通 world obstacle。导航会把这些选中的 collision element 投影进
请求 footprint；arm 规划 adapter 则根据 planner 的 robot-model 契约把它们与环境
world 分开。

权威物理 attachment record 会与同一 `CollisionWorld` 一起投影到
`RobotAttachmentState`。cuRobo 拟合的 payload sphere 只是这些事实经过 digest 绑定与 FK
校验的派生物，不会替换中心 world 或 attachment registry。detach 会先移除物理 record；
后续 planning capture 再驱动清除派生 native sphere。

## 不可变碰撞层级

公共层级为：

```text
CollisionWorld
  CollisionObject
    CollisionLink
      CollisionElement
        CollisionShape
```

`CollisionShape` 为 `TriangleMesh | Cuboid | Sphere | Capsule | Cylinder`。
几何提交后保持不可变。刚体和铰接物体的实时运动只更新 object/link pose；替换
几何必须显式 upsert 整个 object。

```python
from fastsim_plugin_mission.task.unisolver.core import (
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionWorld,
    Cuboid,
    Err,
    FrameId,
    Ok,
    Pose,
    Transform,
)

frame = FrameId.world()
world = CollisionWorld(
    frame_id=frame,
    revision=1,
    objects=(
        CollisionObject(
            object_id="cabinet",
            pose=Pose(frame, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            links=(
                CollisionLink(
                    link_id="door",
                    object_from_link=Transform(),
                    collisions=(
                        CollisionElement(
                            collision_id="cabinet/door/collision/0",
                            geometry=Cuboid((0.8, 0.05, 1.2)),
                        ),
                    ),
                ),
            ),
        ),
    ),
)
```

碰撞体最终的世界位姿为：

```text
world_from_collision =
    world_from_object
    * object_from_link
    * link_from_collision
```

铰接关节运动后，由上游计算 `object_from_link`。UniSolver 只组合确定性的刚体
变换，不保存铰接轴和限制，也不执行铰接正向运动学。

object id 在 world 中唯一，link id 在 object 中唯一，collision id 在完整
world 中唯一。所有长度使用米、时间使用秒、四元数顺序为 `wxyz`。

## 显式更新

`CuroboBackend` 接受完整 source world 和只改变 pose 的增量更新：

```python
def require_update(result):
    match result:
        case Ok():
            return
        case Err(error):
            handle(error)


require_update(solver.update_collision_world(world))
require_update(solver.upsert_collision_objects(objects, world_revision=2))
require_update(solver.update_object_poses(updates, world_revision=3))
require_update(solver.update_link_poses(updates, world_revision=4))
require_update(solver.remove_collision_objects(ids, world_revision=5))
```

所有 mutation API 都是原子的，并返回 `Result[None, WorldUpdateError]`。未知 ID、
重复 ID、frame 不一致、revision 倒退，以及同 revision 内容冲突均返回类型化
`Err`。solve 调用不修改 source world；显式更新之后，可以在下一次求解时惰性
刷新 backend-native materialization。

## 机器人根状态与 cuRobo 坐标

cuRobo 将机器人固定在原生坐标原点，因此 UniSolver 还接受动态运动链根观测：

```python
from fastsim_plugin_mission.task.unisolver.core import RobotRootState

root = RobotRootState(
    robot_id="robot",
    pose=Pose(frame, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
    revision=7,
)
require_update(solver.update_robot_root(root))
```

`RobotRootState` 不是机器人模型。它只包含机器人 ID、世界坐标中的根位姿、
revision 和可选 timestamp。请求可以直接携带 `robot_root`；否则 backend 使用
最近一次显式接受的根状态。两者都不存在时，backend 在 request frame 中使用
单位根位姿。

cuRobo adapter 派生：

```text
robot_from_world = inverse(world_from_robot)
robot_from_collision = robot_from_world * world_from_collision
robot_from_goal = robot_from_world * world_from_goal
```

cuRobo 返回的 FK pose 通过 `world_from_robot * robot_from_result` 转回世界坐标。
关节轨迹和关节命令不需要空间变换。

配置 `robot.reference_link` 时，`world_filter_radius` 以 coherent simulation capture 中该
视觉 link 的 world 位姿为中心，绝不从可能已经 rebase 的 CuRobo joint state 反算；未配置时
以 cuRobo solver root 为中心。primitive 和 triangle mesh 的静态
`bounding_radius` 都按保守包围范围判断。filter link 位姿变化时会重建选中的障碍物集合，
但所有接纳的 obstacle pose 仍保持 solver-root-relative。mesh 未提供
该范围时退化为使用 collision origin。几何和包围范围只保留一次，实时更新仍然
只上传 pose。

完成半径判断后，固定支撑地板规则只在 collider 相对 captured native robot-entity
root 的最高 Z 已验证为小于等于 `+0.15 m` 时整项省略。这个 15 cm 阈值不可配置；
跨过该平面的 collider 会完整保留，无法验证 bound 时也会保守保留而不是静默排除。
只有这项 maximum-Z 判断使用 native root；obstacle pose、运动学和 goal 使用 solver
root，只有半径接纳判断可以使用配置的 filter link。

即使 source world revision 不变，任一 root 移动也会使所有 cuRobo world view
失效。缓存标识包含完整 source world、solver root 与 native filter root 的位姿及
revision、collision policy 和 backend filter 契约。

## 导航边界

对于消费三维 world 的 backend，UniSolver 规范的三维环境类型仍是 `CollisionWorld`。
`fastsim_navigation` backend 则只接受 `NavigationCostmap`、footprint、start/goal 与
revisions 作为导航专用公共 solver 输入。projection、垂向区间筛选、栅格化、固定
footprint 包络和有界地图策略属于上游 Mission navigation adapter，不属于具体 solver，
也不属于 `fastsim_plugin_mission.task.unisolver.core`。未来可以增加直接三维导航输入，
但不能因此复制一份权威 world model。
