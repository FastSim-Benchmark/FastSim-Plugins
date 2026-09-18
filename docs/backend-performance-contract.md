# Backend integration required by Mission and Record

Mission uses the existing public `SceneQueryService.state(SceneQuery)` interface
and its `SceneStateSnapshot` for settling. It does not import the proposed
`ScenePoseQueryService` or `ScenePoseSnapshot` contracts, which are unavailable in
the current Core. Reads remain scoped, fresh and subject to Core authorization,
revocation and generation checks; there is no cached-pose fallback.

Record 0.3.13 still requires the geometry subscription extension described below.
The dependency version floor alone does not establish support. Recording deployment
requires the backend implementation and joint integration validation.

Record geometry capture subscribes with `geometry_ids` and `geometry_rate_hz` in
addition to the existing render-state subscription arguments. The envelope's
`geometry_states` contains `GeometryRenderState` entries with geometry ID,
world position in meters and xyzw orientation. Geometry must come from the same
authority capture as the state frame, at its independent requested cadence.
Freeze the subscriber selection for each capture/publish transaction: a new or
closed subscription during native reading must not invalidate that frame.

Backend joint catalogs must expose effective native velocity/effort limits in SI
units; Mission does not infer missing limits. Optional IsaacLab position/velocity
target-version submission must preserve per-step forces, actuator evaluation and
wrenches, and invalidate cached submission state after partial native failures.

Known outstanding acceptance work remains separate from interface availability:
Mission's sparse position samples can alias periodic movement; stronger window
evidence requires coordinated Mission/backend work. Selected kinematics should
batch only requested bodies rather than downloading an entire articulation for
sparse requests. These issues must not be hidden by relaxed tolerances or fewer
planning iterations.

Before deployment, validate imports, authorization/generation boundaries,
same-tick writes, dynamic subscriptions, complete 3D recording, cancellation,
reset and shutdown against the delivered backend versions. Run integration through
FastSim's own launcher with the normal planning budget and identical recording
content. No fallback to a stale snapshot or simulator-private API is introduced.
