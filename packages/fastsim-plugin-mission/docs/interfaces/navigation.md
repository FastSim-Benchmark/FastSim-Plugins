# Navigation path-planning contract

UniSolver exposes `fastsim-navigation` as the `fastsim_navigation` backend. It
provides simulator-neutral SE(2) Hybrid A* global path planning and advertises
`Capability.NAVIGATION_PATH_PLANNING` and
`Capability.NAVIGATION_PATH_VALIDATION`. It does not advertise realtime MPC.

`NavigationCostmap` is the backend's current public solver input. Projection,
height filtering, rasterization, bounded-map policy, and footprint construction
belong to its upstream Mission adapter, not to
`fastsim_plugin_mission.task.unisolver.core` and not to the concrete solver.
The planning entry receives a revisioned `NavigationPlanningContext` and
`NavigationPlanRequest`. The standalone validation entry receives a
`NavigationPathValidationRequest` containing only a framed costmap, poses, and
footprint. Neither entry queries FastSim or owns a second robot/world model.

## FastSim Mission adapter

Before every Navigation Motion that names `solver_profile`, Mission forces a
coherent collision-aware planning capture (`C0`). It pins live target joints,
scene and frame state, the collision catalog, geometry world transforms,
attachment state, and resource leases. Authors do not provide a floor height,
costmap, footprint, obstacle list, collision IDs, debug path, or
handoff/revalidation policy.

That raw public `C0` view is the sole authority for observed geometry and poses.
Mission also freezes the Task's explicit cuRobo payload selections for the attempt;
these selections determine which observed objects are intended to move with the
robot, including objects carried by contact without a physical attachment.
The derived world is used to call Hybrid A*, time-parameterize the result, and write the attempt PNG.
The `C0` resource lease stays alive through computation and handoff. Revalidation
uses that same lease and the immutable view, derived world, plan, and verified
payload cache.

The adapter selects actual `collision` entries through their bidirectional
collision filters. It removes the target robot, transitively physically attached
payload entities, and validated Task-selected logical payloads from the obstacle
set. Logical payload geometry uses the actual poses from the same capture and
is included once when physical and logical selections overlap. Mission derives a world-Z
query interval from the complete target robot plus moving-payload
`COLLISION` assembly after captured poses, rotations, and scales are applied.
The lower boundary is the moving minimum raised by a fixed 0.1 mm contact
epsilon, so a supporting floor that only touches the robot is omitted. The
upper boundary is the moving maximum plus a fixed 5 cm allowance. Only obstacle
volume with strict positive overlap with that interval is projected; geometry
entirely below it or overhead is omitted.

Supported inline box, sphere, capsule, cylinder, and compound parts are tested
and projected independently from their captured 3D `quat_xyzw` transforms.
Convex and triangle meshes are read through bounded resource leases, must match
the captured SHA-256 and schema, and are height-filtered per triangle before
projection. A horizontal halfspace outside the interval is omitted; any
infinite halfspace intersecting it, unsupported geometry, or incomplete
geometry fails closed. The derived moving minimum/maximum and both fixed margins
are retained in navigation provenance. None is a YAML or solver setting.

Resource-backed entries use FastSim `0.1.0a20`'s public batch geometry contract.
The relevant resource count shares the 65,536-entry relevant-geometry ceiling;
resource resolution still uses batches of at most 4,096 entries. Per-resource
and aggregate byte limits remain enforced, and no obstacle is truncated to fit
either ceiling.
Mission batches descriptor resolution and bounded canonical-byte reads, checks
the captured byte size, schema, and SHA-256, and parses only the supported mesh
layouts. FastSim's resource catalog does not carry local geometric bounds.
Mission computes local AABBs and conservative radii privately from the verified
bytes. It retains the verified raw payload, never the expanded Python vertex or
triangle tuples, in an entry- and byte-bounded LRU keyed by FastSim's immutable
`resolution_key`. FastSim `0.1.0a20` collision-aware `planning.capture` still
returns the complete coherent catalog, transforms, resource references, and
dynamic state on every capture. The separate public `scene.geometry@2` service
does provide `GeometryQuery(entity_ids=...)` transform reads and bounded delta
subscriptions, but Mission's current navigation path does not request that
optional service. Mission consumes captured dynamic facts by entity/geometry ID
and, when a later capture advertises the same immutable key, does not resolve or
read that rigid mesh payload again. On a cold obstacle miss, bounds computation,
height/window selection, and rasterization share one decode. A changed digest
is a new key and is read and verified again. No bounds field is added to
FastSim, UniRoboSim, solver input, or Scenario YAML.

The planning catalog is authoritative for effective physical geometry.
Provider-applied entity-root scale is already represented by captured geometry
scale, parent-frame local translation, compound-part offsets, and world poses.
Mission projects those facts unchanged; it does not multiply the locked
Scenario scale again. Locked uniform scale facts remain an admission consistency
check. There is no navigation scale override or fallback configuration.

The cache and dynamic state remain keyed by geometry/entity ID rather than one
opaque whole-world blob. Current planning admission still requires FastSim's
coherent full capture envelope; Mission only resolves and decodes the immutable
mesh payloads needed by its moving/path-relevant projection. A future adapter
may use the existing `GeometryQuery(entity_ids=...)` seam and transform deltas
to avoid full upstream pose publication, but that selective feeder is not the
current runtime path. A future deformable payload must use a separately
revisioned shape-update contract; it must not be treated as a rigid pose delta.

The robot's actual colliders and all physical or Task-selected logical payload colliders are projected
without obstacle-height clipping and transformed by the inverse captured base SE(2) pose
into a conservative robot-local `MultiPolygonFootprint`. The obstacle polygons
are rasterized at the fixed Mission resolution into a bounded world-frame map
derived from the captured start and authored absolute world goal. Occupied
cells use the native lethal cost `254`; the rest are free. This policy is
runtime logic, not solver configuration.

Every polygon projected from the actual moving `COLLISION` set is then
Minkowski-summed with the axis-aligned square `[-0.005, 0.005]^2` metres. This
exact 5 mm L∞ envelope belongs to the moving robot footprint and conservatively
covers bounded capture noise between planning and handoff. It is not an
obstacle-motion tolerance. Its width is fixed Mission policy and has no YAML or
solver setting.

Mission pushes the context into the Task-owned `UniSolverSession`, then calls
the selected `fastsim_navigation` Hybrid A* backend. A successful
`NavigationPath` is converted from world poses to the manifest-declared
embedded-base `(m, m, rad)` joints and time-parameterized as a multi-frame
`ControlTrack`. The [trajectory module](trajectory.md) requires explicit
`trajectory_limits[solver_profile]` for every target axis. Native `NavigationPath.segments`
retains the actual CUDA primitives and independently admitted planner-side blends. Local
Ruckig scalar time laws account for geometric derivatives in reference velocity,
acceleration and jerk. Samples inside an arc do not stop; remaining curvature discontinuities,
reversals and rotation transitions have zero velocity and acceleration.
Each continuous run duration is rounded upward to the public target
cadence, and samples use `dt = 1 / max_command_rate_hz`. The full trajectory is
computed before the final authority seal. Duration and sample budgets are
checked without relaxing limits. The final measured joint velocities must also
be within the configured stationary tolerances. Position-only linear control
playback does not inherit the continuous reference's jerk guarantee.

Mission retains and heartbeats the original collision-aware planning lease (`C0`)
through planning, debug generation, and control handoff. After computation it
revalidates that same lease through the public planning authority. The authority
confirms unchanged planning dependencies and supplies a fresh validated capture
and one-shot `PlanningSubmissionHandle`. Mission checks the measured base position
and wrapped heading against the solver start (1e-6 m/rad tolerance), preserves all
solver path geometry, and only lifts yaw to the current raw joint winding.

Before control submission, Mission also checks the attempt's Task logical payload
selection and the observed object-to-anchor relation against the fresh capture.
A changed selection, missing or ambiguous object/link, incompatible frame, or
relative translation beyond 1 mm rejects the handoff. Angular drift uses the
selected object's explicitly declared `planning_capture_tolerances.angular_rad`,
projected by FastSim in `PlanningCaptureView.object_angular_tolerances`; without
a declaration the limit remains 0.001 rad. This applies to the complete 3D
relation, including roll and pitch. For example, 0.008726646259971648 rad is 0.5
degrees. The policy itself must remain identical between captures. Mission
requires the matching capture API, rejects unsupported builds, and does not
introduce a separate Mission tolerance setting. The navigation-world builder also
stamps that per-object angle into its observed anchor witness; revalidation
rejects a changed policy and uses the same limit when comparing the fresh witness.
Retry and restore invalidate the corresponding logical view. This Task check
supplements the public planning seal; it does not relax Core freshness checks or
write synthetic physical attachment facts into the captured scene.

A logical payload selection records planning intent. It does not create a rigid
constraint or certify successful physical gripping, retention, or release. Those
outcomes still require contact simulation and task evaluation. Unselected free
objects remain obstacles.

Mission does not re-anchor the first pose. For a contact-carried logical payload,
the Task revalidation also checks the derived moving geometry against the planned
footprint envelope and validates the original path against fresh observed
obstacles. It never replaces the public planning seal. The physical-only and
empty-payload paths retain their seal-only handoff. The solver's collision
guarantee remains tied to its unchanged planning dependencies.
Dependency changes or start drift trigger a bounded whole-plan rebuild; only an
officially unexecuted freshness rejection retries sealing the same plan. Other
capture, solver, authority, or control failures fail closed. All leases close on
success, failure, or cancellation. Planning, debug generation, retries, and
controller settlement share one end-to-end `motion_timeout_s`. Existing timing
events retain `focused_revalidation_ms=0` for the physical-only and empty-payload paths.

Fresh-obstacle corridor admission uses a spatial hierarchy of the original
swept-segment AABBs. A node is skipped only when its enclosing bounds are
disjoint from an obstacle's exact fresh bounds; every intersecting leaf still
admits that obstacle for the existing fresh-map and path checks. This avoids
scanning every path segment for distant static obstacles when even a one-ULP
change in the moving height envelope requires their reclassification. Height
and pose comparisons remain exact, so obstacles introduced by real motion or
a changed height envelope are still checked. Internal-node and leaf AABB tests
share the unchanged 2,000,000-test work limit; exceeding it still fails closed.
The existing 4,096-pose limit bounds construction to at most 4,095 segment leaves
and 8,189 hierarchy nodes. The tree is built only when an obstacle needs a query;
unchanged or height-disjoint obstacles retain their fast path. No collision
geometry, footprint margin, authority seal, or revalidation tolerance changes.

After an authority-admitted navigation Chunk reaches a non-success terminal
status, Mission publishes `mission.navigation.control.failed` before propagating
the original control error. The event preserves the public `ChunkResult`
status, reason, lifecycle ticks, applied-frame counts, diagnostics, commanded
physical base target, and submission digests. Mission then samples the same
public `ScopedControlSession.observe()` surface. It accepts actual base state
only when all three per-axis position and velocity channels match the target
entity, schemas, units, shape, fresh same-generation envelope, and finite
values. Captured evidence reports commanded and observed `(base_x, base_y,
base_yaw)`, velocities, signed and absolute axis errors, transformed world
SE(2), and position/yaw errors, together with both terminal and sampled
observation identities and ticks. The sample can be later than the exact
terminal observation, so those identities make that ordering explicit. If the
observation call or strict decoding fails, the event reports
`observation_status: unavailable` and bounded error evidence without inventing
actual state. Diagnostic collection or event-publication failure never replaces
the original control terminal error.

FastSim `0.1.0a20` strict revalidation is deliberately whole-publication: its
`expected_motion_entities` argument binds authorization evidence but does not
scope the compared scene, frame, or collision facts. A scene whose unrelated
dynamic facts change beyond the public tolerance between every original planning capture and final seal
therefore exhausts the bounded replanning loop and submits no control. Selective
`scene.geometry@2` reads can reduce monitoring and mesh work, but cannot issue a
`PlanningSubmissionHandle` or replace this authority boundary. A truly scoped
sealed handoff requires an additive FastSim authority contract rather than a
Mission-side bypass.

Every capture and resource lease closes on success, failure, cancellation, and
retry. The Task-owned `UniSolverSession` closes idempotently at the run terminal
state. The complete planning/debug, bounded whole-plan retry, and
controller-settlement sequence shares one end-to-end `motion_timeout_s`.

Each planning attempt atomically writes its deterministic PNG before the final authority seal to
`<tempdir>/fastsim-navigation-debug/<sha256(run_id)[:16]>/mission-navigation-ordinal-<ordinal:08d>-attempt-<attempt:04d>.png`.
Once the write completes, `mission.navigation.debug.attempt` publishes the
file evidence with `final: false`; a later stale or rejected attempt is therefore
observable and never overwritten by the next attempt. After a successful
submission, `mission.navigation.debug` publishes final evidence for the same
file with `final: true`. Both events report the absolute path, SHA-256, byte
size, image dimensions, map/path revisions, and metadata digest. Black pixels
are lethal obstacle cells; cyan outlines are sampled robot footprints along
the path, not obstacle ghosts or a motion-history trail. The PNG's embedded
`navigation_debug` metadata records the costmap origin, resolution, width, and
height, so the raster can be compared in world coordinates. Debug generation
remains a mandatory atomic step with no configuration switch and does not enter
the final submission freshness window. A Navigation Motion without
`solver_profile` remains the separate direct embedded-base path and does not
invoke this adapter or Hybrid A*.

Install the optional dependency with:

```bash
python -m pip install -e '.[navigation]'
```

The extra requires `fastsim-navigation>=0.1.5,<0.2` and `ruckig>=0.15.3,<0.16`.
Ruckig uses offline, local point-to-point calculation, without its cloud waypoint API.
Navigation version 0.1.5 is required for analytic segments and the interpolation
collision envelope. Missing segment evidence fails rather than treating arcs as
polylines. The
backend also exposes standalone `CollisionChecker.validate_path`; that solver
capability is independent of FastSim's standard capture revalidation.

The backend lifecycle is explicit. Construction is lightweight, `build()`
loads the native binding, and `update_costmap()` completely replaces the
cached costmap and its native planner. `plan_path()` never reads a simulator or
changes the costmap. `validate_path()` is standalone: it uses the costmap in its
request and neither mutates nor depends on the cached planning context. All
fallible operations return `Result`; planning failure, timeout, cancellation,
invalid input, stale revisions, and missing optional dependencies are returned
as typed `NavigationError` values.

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

Costmap cells are row-major, with `origin_x`/`origin_y` locating the first row
and column in the explicit `FrameId`. Values `0`, `1..253`, `254`, and `255`
mean free, graded cost, lethal obstacle, and unknown, respectively. Lengths use
metres and yaw uses radians. A path contains only Python scalars, tuples, frozen
dataclasses, enums, and immutable diagnostic mappings.


## Continuous navigation junctions (Navigation >=0.1.7)

The native planner prefers continuous motion and retains the admitted route when
optional refinement cannot satisfy clearance, turning-radius or work bounds.
`NavigationSegment.control_points` / `SE2Segment.control_points` carry eight
Cartesian Bezier control points, or an empty tuple for historical primitives.
The backend preserves these points; Mission transforms them into the joint frame
and includes them in path evidence. It never fits replacement geometry.

Bezier `length` is a signed parameter span; yaw follows its forward/reverse
tangent. C2-compatible pieces share nonzero boundary speeds and zero scalar
acceleration. Local Ruckig profiles respect velocity, acceleration, jerk and
sampling-envelope limits, with a common time scale per continuous run. Remaining
curvature jumps, reversals and rotation transitions still stop. Position-limit
checks use conservative control-point/tangent hulls for Bezier pieces.

Path diagnostics retain `continuity_blends`, `continuity_stops`, collision and
geometry rejection counts, and `continuity_budget_exhausted`. Retained stops are
not a proof that no smooth route exists. Position-only playback still approximates
the continuous reference; physical tracking error needs its own margin.
