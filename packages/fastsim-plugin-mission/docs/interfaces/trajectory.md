# Joint trajectory parameterization

`fastsim_plugin_mission.trajectory` converts an existing polyline or analytic SE(2) path
into a rest-to-rest reference with explicit per-joint velocity, acceleration
and jerk bounds. It owns timing, not geometric planning or feedback control.
The current Mission integration applies to `NavigationMotion` with a
`solver_profile`; direct navigation and cuRobo arm execution keep their existing
execution paths. Install the package's `[navigation]` extra to use this module.

## Configuration supplied by the robot integrator

Place the following mapping inside the Mission plugin's `config`. Its profile
key must match the Motion's `solver_profile`, and its joint keys must exactly
match the public control target's joint IDs. Values below are illustrative
test values, not recommended settings for any robot; replace them with limits
for the actual actuator, mechanism, payload and controller.

```yaml
trajectory_limits:
  navigation:
    max_samples: 4096
    joints:
      base_x:
        position_unit: m
        max_velocity: 0.4
        max_acceleration: 0.8
        max_jerk: 2.0
        stationary_velocity_tolerance: 0.001
      base_y:
        position_unit: m
        max_velocity: 0.4
        max_acceleration: 0.8
        max_jerk: 2.0
        stationary_velocity_tolerance: 0.001
      base_yaw:
        position_unit: rad
        max_velocity: 0.5
        max_acceleration: 1.0
        max_jerk: 3.0
        stationary_velocity_tolerance: 0.001
```

Position units are `m` or `rad`. Derivative units are respectively `m/s`,
`m/s²`, `m/s³`, or `rad/s`, `rad/s²`, `rad/s³`; limits are positive finite
symmetric magnitudes. These are per-axis bounds, not a vector-norm speed limit.
Optional `min_position` and `max_position` use the position unit; omission means
that side is unbounded. Angles are continuous, unwrapped joint positions.
Mission lifts navigation yaw to the measured joint winding and rejects a lift
outside the supplied position interval.

`stationary_velocity_tolerance` is required, finite, and between zero and that
joint's `max_velocity`. The final sealed observation must contain matching,
finite joint velocities with the correct units. Motion above tolerance causes
a bounded replan; missing or invalid velocity data fails. The reference assumes
zero starting velocity and acceleration. A tolerance admits measurement noise;
it does not prove exact physical rest or measure starting acceleration.

Mission requires every limit explicitly before capturing a profiled navigation
plan. Missing fields, unknown fields, wrong units or mismatched axes fail without
using fixed speed defaults. `max_samples` defaults to 4096 and may be 2..4096,
including endpoints. `motion_duration_s` sets a minimum execution duration;
`motion_timeout_s` bounds the entire capture, planning, trajectory generation,
handoff and controller-settlement sequence. Execution alone fitting that timeout
does not guarantee enough remaining time for the whole sequence.

## Polyline Python API

The standalone module does not require a simulator, capture or Mission instance:

```python
from fastsim_plugin_mission.trajectory import (
    JointLimits, TrajectoryRequest, parameterize_polyline,
)

trajectory = parameterize_polyline(TrajectoryRequest(
    waypoints=((0.0, 0.0), (0.5, 0.0), (0.5, 0.3)),
    limits=(
        JointLimits("slide", "m", 0.4, 0.8, 2.0, min_position=-1, max_position=1),
        JointLimits("turn", "rad", 0.5, 1.0, 3.0),
    ),
    sample_period_s=0.01,
    max_duration_s=20.0,
    minimum_duration_s=0.0,
    max_samples=4096,
))
print(trajectory.duration_s, trajectory.positions[-1])
```

Ordered `JointLimits` must match every waypoint axis. Requests accept 1..128
joints, 1..4096 points and 2..65536 output samples (Mission caps output at 4096).
Immutable `TimedTrajectory` returns `joint_ids`, `position_units`, `times_s`,
`positions`, `velocities`, `accelerations`, `stop_indices`, and `backend`.
The first sample is at zero; intervals equal `sample_period_s`. Stop indices
include endpoints and corners, with zero reference velocity and acceleration.
A stationary path still emits at least one sample interval of hold.

Mission appends its stopped endpoint hold on the same integer sample grid as
the moving trajectory. Each hold timestamp is computed from its full sample
index and the original period, avoiding extra floating-point rounding from
adding a duration to an offset. Path samples, cadence, motion limits, hold
length, and Core's strict clock admission remain unchanged.

For each straight segment, `q = start + delta * s`. Each scalar derivative
bound is the minimum of the corresponding joint bound divided by
`abs(delta)` over moving axes. Ruckig locally computes only the 1-DOF `s: 0 → 1`
rest-to-rest motion. Exact forward-collinear runs can merge; genuine corners
and reversals stop. No spline or cloud waypoint operation changes the geometry.
This can be slower on paths containing many small corners. Each segment's
duration is rounded upward to the sample grid, slowing it without increasing
derivatives. Position bounds follow from staying on the supplied segments.

`TrajectoryError.code` distinguishes `INVALID_INPUT`, `POSITION_LIMIT`,
`BACKEND_UNAVAILABLE`, `BACKEND_FAILED`, and `BUDGET_EXCEEDED`. Excess duration or
sample count rejects the request before output allocation. There is no silent
fallback or relaxation of constraints.

## Analytic SE(2) API used by Mission

Mission uses `SE2TrajectoryRequest` and `parameterize_se2`. Navigation 0.1.5
exports the actual CUDA straight, Dubins circular-arc and rotation primitives;
Mission preserves them through `NavigationPath.segments` and converts their
starts into the embedded joint frame and continuous yaw winding. There is no
post-planning arc fit. Input samples must agree with their analytic segments and
every interval must be covered; missing or inconsistent evidence fails.

```python
import math
from fastsim_plugin_mission.trajectory import (
    JointLimits, SE2Segment, SE2TrajectoryRequest, parameterize_se2,
)

arc = SE2Segment((0.0, 0.0, 0.0), math.pi / 2, 1.0, 0.0, 60)
trajectory = parameterize_se2(SE2TrajectoryRequest(
    waypoints=tuple(arc.position(i / 60) for i in range(61)),
    limits=(JointLimits("x", "m", 0.5, 0.8, 2),
            JointLimits("y", "m", 0.5, 0.8, 2),
            JointLimits("yaw", "rad", 0.8, 1.2, 3)),
    sample_period_s=0.01, max_duration_s=30.0, segments=(arc,),
))
print(trajectory.duration_s, trajectory.stop_indices)
```

This standalone example defines geometry and illustrative limits only; it has
no collision map. In Mission, the segment fields `start`, signed `length`,
`curvature`, `rotation`, and `sample_count` come from the admitted native plan.
Do not replace its sample count with an arbitrary value. Samples within a
segment share one scalar time law; equal-curvature, same-direction runs can
merge conservatively. Remaining curvature discontinuities, reversals and rotation transitions
still stop at zero velocity and acceleration. An arc is not a curvature-continuous
blend at a straight/arc junction, so this does not promise non-stop motion there.

For `q(s)`, timing enforces all three chain-rule terms:

```text
velocity     = q' * s_dot
acceleration = q' * s_ddot + q'' * s_dot²
jerk         = q' * s_jerk + 3*q'' * s_dot*s_ddot + q''' * s_dot³
```

Conservative per-axis derivative bounds determine scalar Ruckig limits. This
includes centripetal acceleration and curvature-dependent jerk. Arc position
extrema are checked analytically between the original samples. The frame advance
is at most one native validated interval (`1/sample_count`); the planner reserves
a full swept step of collision margin, covering the analytic curve and bounded
linear playback chords. Very narrow clearances can now be rejected. Geometry and
collision work remain before the final authority seal; there is no duplicate
full-path collision scan after sealing. The sampling envelope does not cover
physical tracking error.

The output backend is `ruckig-scalar-se2/1`. Use
`FASTSIM_NAVIGATION_REAL_CURVES=1 python -m pytest -q tests/trajectory/test_native_se2.py`
to run the installed CUDA planner, Mission coordinate conversion and timed-path
collision integration checks on a machine with a supported GPU.

## Handoff, timing evidence and physical limits

Mission computes the reference in a retained worker before final capture
revalidation. Cancellation drains that worker before releasing its resources.
An unexecuted freshness rejection reuses the reference; a changed planning
dependency or starting pose rebuilds it. The existing collision-planning
guarantee remains tied to the unchanged geometry and dependencies.

`mission.navigation.planned` adds `trajectory_compute_ms`, `trajectory_backend`,
`trajectory_sample_count`, and `trajectory_stop_count` (including endpoints).
`curve_segment_count` reports the original native primitive count. Submission
navigation digests include the primitive data as well as sampled poses/directions.
`trajectory_compute_ms` covers the retained-worker call, including scheduling;
existing `submission_duration_s` reports planned execution time, not measured settlement.
These diagnostics become available with the planned event after successful
control completion; they are not a live progress event or a failure-time report.

The continuous reference is C2 with bounded jerk. Mission currently sends its
position samples using Core's `LINEAR` interpolation. Piecewise-linear playback
has slope changes at samples and does not inherit continuous acceleration or
jerk guarantees, even when discrete position differences satisfy those bounds.
The returned velocity and acceleration arrays remain available to downstream
consumers through the reusable API.

This module does not model torque, motor effort, friction, inertia, load-dependent
limits or controller gains. Choosing limits from physical properties belongs to
the robot integrator; full torque feasibility requires a dynamics model and a
corresponding constrained solver. Actual vibration and tracking error still need
measurement with the supplied robot parameters and controller.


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

## Arm capture retry diagnostics

Before retrying a cuRobo arm capture rejected as `CAPTURE_STALE`, Mission logs
`cuRobo arm capture retry` with the motion ordinal, solver profile, attempt,
capture ID, error code and original reason. This preserves the rejection cause
when repeated replanning later reaches the end-to-end motion timeout. The log
does not change capture tolerances, collision checks, retry limits or submission
policy, and is not evidence that the attempted motion executed.
