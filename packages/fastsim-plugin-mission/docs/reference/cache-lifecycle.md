# Mission cache lifecycle

Mission owns capture-derived data. Solvers consume Mission contexts; they do not
query the simulator. Current state and submission authority still come from a
fresh coherent capture. Reusing immutable geometry never reuses an expired lease.

| Layer | Retained data | Necessary update |
| --- | --- | --- |
| FastSim provider | Bounded explicit-subset resource batches and equivalent read results | Static catalog/generation changes revoke storage; each caller receives its own wrapper |
| Mission shared mesh cache | Canonical, unscaled vertices and triangles | Run, plan, generation, authorization, environment, digest, schema or axis convention changes |
| cuRobo projection | Immutable local geometry, fitted attachments, oriented surface checks | Geometry/scale/anchor changes; current poses remain independently checked |
| Navigation projection | Verified meshes, per-object cell ownership, overlap counts and vertical thresholds | Changed objects are rerasterized; removals decrement their coverage; unchanged height classifications reuse cells |
| WholeBodyQP capture | Robot model and per-object collision shapes | New/changed geometry is converted, removed geometry is discarded, poses/velocities use current state |

The shared decoded mesh LRU is bounded to 256 MiB with conservative Python-object
accounting and 4096 entries. Navigation additionally retains bounded verified raw
payloads. These are current reusable inputs, not an unbounded history of frames.
Cache keys never use capture sequence advancement alone to invalidate geometry.

One cuRobo instance per robot prepares and warms in an empty world. All admitted
profiles share its coordinate union and solver buffers; profile names retain
configuration data only. Switching updates bounds and captured holds, and revokes
the previous context. The default collision cache reserves 4096 cuboid and 4096
mesh slots per instance. Admission takes the maximum declared capacity across
profiles. A prepared v2 planner rejects overflow without rebuilding or rewarming.
GPU memory covers one union model and one solver buffer set per robot/backend.

cuRobo pose-only changes call `update_obstacle_pose`. Adds, removals and geometry
replacement use the fork's `SceneCollision.apply_obstacle_updates`; unmentioned
meshes retain their native acceleration structures. Deleted slots are recycled.
Updated worlds are read back and attested before planning. Device or geometry-load
failure during a native mutation invalidates the owning solver. Shared mesh names
with different geometry across native environments are rejected explicitly.

Navigation creates its planner/stream during preparation. A stable grid uploads
only changed contiguous cell ranges. Removing one of two overlapping objects does
not clear the other's occupied cells. A changed grid frame, origin, dimensions or
resolution requires replacing the grid projection, but preserves the native
planner and stream. Route heuristics are invalidated on changed cells. Grid storage
is reserved to the native 4,194,304-cell limit; an unchanged map does no upload.
The existing bounds on Mission windows and geometry work remain enforced.

Navigation appends an endpoint hold of `motion_duration_s` to the same sealed
trajectory, rounded up to its sampling period. This lets the physical controller
settle at the goal without weakening postprocess tolerances. The hold uses the
existing duration and sample-count budgets and does not trigger another plan.

Lula retains its configured robot description and solver. It accepts updated arm
contexts and seeds; it has no collision-world synchronization capability.
WholeBodyQP retains its robot model and OSQP allocation, with `obstacle_capacity`
(default 256, range 0–4096) bounding obstacle slots. New Motions reset posture,
velocity history and grasp/goal state. Simultaneous executions on one backend and
capacity overflow are rejected. A failed execution is closed before another starts.

This contract covers the solvers selected by Mission's supported Motion types.
It does not pre-initialize unused standalone capabilities, and does not eliminate
fresh-state, collision-alignment or sealed-submission validation.

A checkpoint restore starts a new authority generation and recreates Mission's
sessions under the existing restore contract. Old captures are revoked, projection
caches are discarded, and the new navigation builder reconnects to the shared
Mission mesh cache with the configured entity scales. The once-only preparation
guarantee applies within one session generation.
