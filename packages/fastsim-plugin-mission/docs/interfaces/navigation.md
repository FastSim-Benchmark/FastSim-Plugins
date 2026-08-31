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

That raw public `C0` view is the sole authority used to build the navigation
world, call Hybrid A*, time-parameterize the result, and write the attempt PNG.
The `C0` resource lease is closed before the handoff sequence begins; the
immutable view, derived navigation world, plan, and verified payload cache are
the only `C0` evidence retained for revalidation.

The adapter selects actual `collision` entries through their bidirectional
collision filters. It removes the target robot and transitively
attached payload entities from the obstacle set. Mission derives a world-Z
query interval from the complete target robot plus attached-payload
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

Mission also decodes locked Scenario entity-root scales once by canonical
`entity_id`. The effective collider scale is the captured geometry scale times
that immutable root scale; parent-frame local translation and compound-part
offsets are scaled consistently before projection. This closes the current
Isaac-backed case where a scale shared by the entity root and collider owner is
absent from the relative collision entry. Non-uniform root scale is rejected
because a rotated child could otherwise require an unrepresentable shear.
There is no navigation scale override or fallback configuration.

The cache and dynamic state remain keyed by geometry/entity ID rather than one
opaque whole-world blob. Current planning admission still requires FastSim's
coherent full capture envelope; Mission only resolves and decodes the immutable
mesh payloads needed by its moving/path-relevant projection. A future adapter
may use the existing `GeometryQuery(entity_ids=...)` seam and transform deltas
to avoid full upstream pose publication, but that selective feeder is not the
current runtime path. A future deformable payload must use a separately
revisioned shape-update contract; it must not be treated as a rigid pose delta.

The robot's actual colliders and all attached payload colliders are projected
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
`ControlTrack`. The fixed Mission reference-track limits of `5.0 m/s`
translation and `3.0 rad/s` yaw, together with `motion_duration_s`, establish a
minimum per-segment interval. Mission reads the runtime-effective cadence from
the public target descriptor's `max_command_rate_hz` and privately computes
`ceil(minimum_interval * rate) / rate`. This small calculation is Mission
implementation policy, not a public FastSim helper, a backend rate, or a YAML
field. The final uniform `index * dt` timeline is checked against
`motion_timeout_s` after quantization.

The deterministic debug PNG is completely written from the `C0` map and path
before Mission requests a fresh collision-aware handoff capture (`C1`). Mission
immediately calls the public standard strict
`PlanningCaptureLease.revalidate(expected_motion_entities=...)` operation on
`C1`. A successful call returns a `PlanningRevalidationLease`: its
`validated_at` capture is `C2`, and its `submission` is the one-shot public
`PlanningSubmissionHandle`. No private Easy method or borrowed internal
candidate participates in this chain.

Mission re-anchors the submitted world path to the actual `C2` embedded-base
state, uses the exact raw `C2` joints as its first sample, and continuously lifts
subsequent yaw values from that raw branch to avoid wrap discontinuities. It
first validates the complete re-anchored path against the original `C0`
costmap through the native standalone validator. Its private world builder then
uses the immutable-payload cache plus the public `C2` batch resource lease for
a focused `C0`-to-`C2` delta check over the actual submission path, including
moving-footprint provenance and path-relevant changed obstacles. Resource-backed
geometry uses the same verified public reads and Mission-derived bounds.

Only current focused evidence is encoded as an exact `ControlChunk`, sealed to
the `C2` revalidation dependency and validated observation, and submitted
directly through the public scoped control session with the one-shot planning
submission handle. FastSim consumes that handle during authority admission;
the same handle cannot authorize another Chunk. A strict `CAPTURE_STALE` while
forming `C2`, or a freshness-only rejection at authority admission, performs a
bounded same-plan handoff retry by acquiring a new `C1`/`C2` pair. It does not
repeat Hybrid A* or rewrite the `C0` debug image. Only a focused stale result
invalidates the planned world and makes the bounded outer loop acquire a new
`C0`, rebuilding the costmap, footprint, Hybrid A* path, timeline, and debug
evidence. Contract, resource, solver, non-freshness authority, validation, or
control failures fail closed rather than being reclassified as staleness.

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
dynamic facts change beyond the public tolerance between every `C1` and `C2`
therefore exhausts the bounded handoff loop and submits no control. Selective
`scene.geometry@2` reads can reduce monitoring and mesh work, but cannot issue a
`PlanningSubmissionHandle` or replace this authority boundary. A truly scoped
sealed handoff requires an additive FastSim authority contract rather than a
Mission-side bypass.

Every capture and resource lease closes on success, failure, cancellation, and
retry. The Task-owned `UniSolverSession` closes idempotently at the run terminal
state. The complete planning/debug, bounded whole-plan retry, and
controller-settlement sequence shares one end-to-end `motion_timeout_s`.

Each planning attempt atomically writes its deterministic PNG before the `C1`
capture to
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
the fresh `C1`/`C2` handoff window. A Navigation Motion without
`solver_profile` remains the separate direct embedded-base path and does not
invoke this adapter or Hybrid A*.

Install the optional dependency with:

```bash
python -m pip install -e '.[navigation]'
```

The extra requires `fastsim-navigation>=0.1.3,<0.2`. Version 0.1.3 is the
minimum locally verifiable release for the native Hybrid A* binding. The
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
