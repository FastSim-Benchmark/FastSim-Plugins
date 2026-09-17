# Backend integration required by Mission and Record

Mission 0.1.21 and Record 0.3.13 retain the new public backend contracts. The
reference Core/UniRoboSim/Isaac Lab implementation is being handed to its owners;
these plugin changes are source integration work, not confirmation that a released
Core distribution already provides every required interface. The dependency
version floors alone do not establish support. Deployment must wait for the
backend implementation and joint integration validation.

Mission imports `ScenePoseSnapshot` and `ScenePoseQueryService` from
`fastsim.api.scene`. The runtime service must implement
`pose_state(query: SceneQuery | None = None) -> ScenePoseSnapshot` and return fresh,
complete scoped entity/link poses and twists, including same-tick state writes.
Snapshots carry run/generation/tick/time/capture time and catalog identity. Core
must preserve authorization, revocation and identity checks. The UniRoboSim
extension is `PlanningScenePoseWorld.planning_scene_pose_state(environment_index=0)`
returning `PlanningScenePoseState`; unsupported worlds reject explicitly.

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
