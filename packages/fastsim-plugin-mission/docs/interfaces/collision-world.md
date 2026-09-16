# Collision world and robot-root contract

This document defines the stable collision input shared by UniSolver backends.
It is the only public 3D environment representation.

## Ownership boundary

The upstream simulator or robot-state provider owns USD data, coordinate-frame
discovery, articulated forward kinematics, and authoritative realtime state.
It submits normalized object poses, resolved articulated-link poses, static
collision geometry, robot joint observations, and the robot kinematic-root
pose. UniSolver retains the latest explicitly accepted collision world, but it
does not become the authoritative simulator state.

Robot topology, joint limits, planning joints, locked joints, self-collision,
end-effector links, and the arm planner's robot collision model remain backend
configuration. For cuRobo they come from its YAML/URDF configuration. The
actual robot collision geometry used to project a navigation footprint instead
comes from FastSim's public collision-aware planning capture and is not retained
as a second navigation-owned robot model.

## FastSim Geometry snapshot source

FastSim `0.1.0a20` supplies one complete coherent planning-capture view: scene
catalog/state, entity/link/articulation state, frames, geometry catalog and
transforms, resource references, and attachment state share one authority
revision. The current API republishes that full envelope for every capture; it
is distinct from the public `scene.geometry@2` ID-scoped transform read and
delta-subscription APIs, which Mission navigation does not currently request.

Mission consumes dynamic state by entity/geometry ID. For navigation it caches
verified immutable mesh bytes in an entry- and byte-bounded LRU keyed by the
public `resolution_key`, so a later capture with the same key does not
resolve/read that payload again. It does not cache an expanded Python mesh or
claim that a later a20 capture contains poses only. Navigation projects the
selected public collision publication directly to its 2D adapter input; an arm
adapter may instead materialize the canonical `CollisionWorld` before calling
its planner. In both cases the FastSim service client stays outside UniSolver.

The cache and dynamic tables remain individually addressable by
entity/geometry ID. `GeometryQuery(entity_ids=...)` and transform deltas are
future adapter seams for a selective upstream feeder, not the current Mission
runtime path. A later deformable-shape provider must publish separately
revisioned shape updates; pose deltas alone are valid only for rigid geometry.

The Plugin snapshot can include the selected robot as well as environment and
Task-bound objects. Its `robot_entity_id` and attachment set tell the Planner
which objects move with the robot and must not be treated as ordinary world
obstacles. For navigation those selected collision elements are projected into
the request footprint; for arm planning the adapter can partition them from the
environment world according to the planner's robot-model contract.

The authoritative physical attachment record is projected into
`RobotAttachmentState` alongside this same `CollisionWorld`. CuRobo's fitted
payload spheres are a digest-bound, FK-verified derivative of those facts, not
a replacement world or attachment registry. Detach removes the physical record
first; later planning capture then drives removal of the derived native spheres.

## Immutable collision hierarchy

The public hierarchy is:

```text
CollisionWorld
  CollisionObject
    CollisionLink
      CollisionElement
        CollisionShape
```

`CollisionShape` is `TriangleMesh | Cuboid | Sphere | Capsule | Cylinder`.
Geometry is immutable after submission. Realtime rigid and articulated motion
updates object and link poses only; replacing geometry requires an explicit
object upsert.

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

The final world-framed collision pose is:

```text
world_from_collision =
    world_from_object
    * object_from_link
    * link_from_collision
```

The upstream provider resolves `object_from_link` after an articulated joint
moves. UniSolver composes rigid transforms but does not retain articulation
axes, limits, or perform articulated forward kinematics.

Object ids are unique within a world, link ids are unique within an object,
and collision ids are unique across the complete world. Metres, seconds and
`wxyz` quaternions are used throughout.

## Explicit updates

`CuroboBackend` accepts a complete source world and pose-only incremental
updates:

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

All mutation APIs are atomic and return `Result[None, WorldUpdateError]`.
Unknown ids, duplicate ids, frame mismatches, stale revisions and conflicting
contents at the same revision are typed `Err` values. Solve calls do not alter
the source world. Backend-native materialization may be refreshed lazily after
an explicit update.

## Robot-root state and cuRobo coordinates

cuRobo keeps its robot at the native origin. UniSolver therefore also accepts
the dynamic kinematic-root observation:

```python
from fastsim_plugin_mission.task.unisolver.core import RobotRootState

root = RobotRootState(
    robot_id="robot",
    pose=Pose(frame, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
    revision=7,
)
require_update(solver.update_robot_root(root))
```

`RobotRootState` is not a robot model. It contains only robot identity, the
world-framed root pose, revision and optional timestamp. A request may provide
`robot_root` directly; otherwise the backend uses the most recently accepted
root. If neither exists, the backend uses an identity root in the request
frame.

The cuRobo adapter derives:

```text
robot_from_world = inverse(world_from_robot)
robot_from_collision = robot_from_world * world_from_collision
robot_from_goal = robot_from_world * world_from_goal
```

FK poses returned by cuRobo are transformed back with
`world_from_robot * robot_from_result`. Joint trajectories and commands require
no spatial transform.

The configured `world_filter_radius` uses the coherent simulation capture's
world pose for `robot.reference_link` as its centre when set, otherwise the cuRobo
solver root. It never derives this centre from the potentially rebased CuRobo
joint state.
Primitive bounds and a triangle mesh's static `bounding_radius` are tested
conservatively. A change in the filter link pose rebuilds the selected obstacle
set, while every admitted obstacle pose remains solver-root-relative. When a mesh omits the
bound, its collision origin is used. Geometry and bounds are retained once;
realtime updates still upload poses only.

After that radial test, a fixed support-floor rule omits a whole collider only
when its verified maximum Z relative to the captured native robot-entity root
is at or below `+0.15 m`. The 15 cm cutoff is not configurable. A collider that
crosses the plane is retained whole, and an unverifiable bound is retained
rather than silently excluded. This maximum-Z test alone uses the native root;
obstacle poses, kinematics, and goals use the solver root, while radius admission
may use the configured filter link.

Moving either root invalidates each cuRobo world view even when the source
world revision is unchanged. Cache identity includes the complete source
world, solver-root and native-filter-root revisions and poses, collision
policy, and backend filter contract.

## Navigation boundary

The canonical UniSolver 3D environment type remains `CollisionWorld` for
backends that consume a 3D world. The `fastsim_navigation` backend instead
accepts `NavigationCostmap`, footprint, start/goal, and revisions as its
navigation-only public solver input. Projection, vertical-envelope filtering,
rasterization, fixed footprint envelope, and bounded-map policy belong to the
upstream Mission navigation adapter, not to the concrete solver and not to
`fastsim_plugin_mission.task.unisolver.core`. A future direct 3D navigation
input may be added without duplicating an authoritative world model.
