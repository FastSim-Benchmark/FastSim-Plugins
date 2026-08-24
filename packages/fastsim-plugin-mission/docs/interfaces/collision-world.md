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
rough robot geometry used to project a navigation footprint instead comes from
FastSim Geometry Service and is not retained as a second navigation-owned robot
model.

## FastSim Geometry snapshot source

`scenario` requests static entity/link collision models plus complete
live root/link poses at the exact Observation revision used for a solve. Static
models are cached by entity ID, geometry revision, and SHA-256; live poses are
requested again before every profiled solve. The adapter validates the response
and materializes a complete immutable `CollisionWorld` before calling the
Planner. The service client never crosses into UniSolver.

The Plugin snapshot can include the selected robot as well as environment and
Task-bound objects. Its `robot_entity_id` and attachment set tell the Planner
which objects move with the robot and must not be treated as ordinary world
obstacles. For navigation those selected collision elements are projected into
the request footprint; for arm planning the adapter can partition them from the
environment world according to the planner's robot-model contract.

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

The configured `world_filter_radius` is applied only after collision geometry
has entered the robot-root frame. Primitive bounds and a triangle mesh's
static `bounding_radius` are tested conservatively. When a mesh omits the
bound, its collision origin is used. Geometry and bounds are retained once;
realtime updates still upload poses only.

Moving the robot root invalidates each cuRobo world view even when the source
world revision is unchanged. Cache identity includes the complete source
world, root revision and pose, collision policy, and backend filter config.

## Navigation boundary

The canonical UniSolver source remains the 3D `CollisionWorld`. Projection,
height filtering, rasterization, inflation and footprint policy belong to the
navigation solver layer. The `fastsim_navigation` backend accepts
`NavigationCostmap` as its current public solver input; the upstream navigation
adapter produces it. A future direct 3D input may be added to that backend
without moving projection into `fastsim_plugin_mission.task.unisolver.core`.
