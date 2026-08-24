# Navigation path-planning contract

UniSolver exposes `fastsim-navigation` as the `fastsim_navigation` backend. It
provides simulator-neutral SE(2) Hybrid A* global path planning and advertises
`Capability.NAVIGATION_PATH_PLANNING`. It does not advertise realtime MPC.

`NavigationCostmap` is the backend's current public solver input. Its upstream
adapter owns projection, height filtering, rasterization, gap closing,
inflation, and footprint policy. None of those operations belong to
`fastsim_plugin_mission.task.unisolver.core`.
A future direct `CollisionWorld` input can be implemented inside the navigation
backend without changing that ownership boundary.

For FastSim Plugin deployment, that upstream adapter is `scenario`.
Navigation does not retain a robot USD/URDF or query the simulator. Before each
profiled Navigation Motion, the Plugin requests one exact-Observation Geometry
snapshot, reuses static entity/link collision models by revision and digest,
and consumes fresh root/link poses. It projects the selected robot and every
successfully attached object into a conservative robot-local
`MultiPolygonFootprint`; the Planner receives this footprint together with the
frozen normalized `CollisionWorld`.

Precomputed per-link cuboids take only eight corner transforms each. Spheres,
cylinders, and capsules use conservative 16-sided bounds. A triangle mesh must
carry a conservative static `bounding_radius`. The projection includes the
complete moving geometry without height clipping; map-side obstacle height
filtering remains a separate upstream policy. Because live link poses come from
Geometry Service, Pinocchio is not required inside the navigation backend. If a
deployment computes poses with Pinocchio, that computation belongs in the
Geometry-producing adapter boundary.

Carried-object static information follows the same cache path as robot geometry.
The object model may be omitted from later service responses when its token is
advertised, but its live pose is required on every solve. The object enters the
footprint only after its attachment tail has succeeded; Action retry restoration
also restores the pre-Action attachment selection.

Install the optional dependency with:

```bash
python -m pip install -e '.[navigation]'
```

The backend lifecycle is explicit. Construction is lightweight, `build()`
loads the native binding, and `update_costmap()` completely replaces the
cached costmap and its native planner. `plan_path()` never reads a simulator or
changes the costmap. All fallible operations return `Result`; planning failure,
timeout, cancellation, invalid input, stale revisions, and missing optional
dependencies are returned as typed `NavigationError` values.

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

Costmap cells are row-major with the first row at world `y=0`. Values `0`,
`1..252`, `253/254`, and `255` mean free, graded cost, obstacle, and unknown,
respectively. Lengths use metres, yaw uses radians, and every pose and costmap
has an explicit `FrameId`. A path contains only Python scalars, tuples, frozen
dataclasses, enums, and immutable diagnostic mappings.
