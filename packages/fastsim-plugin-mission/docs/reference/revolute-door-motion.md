# Revolute door Motion

[English](revolute-door-motion.md) | [简体中文](revolute-door-motion.zh-CN.md)

For grasp mode without `handoff`, and for `release_then_enter`, the measured initial door-to-tool rigid transform is
retained as the pulling pose reference, including orientation. A supported contact
does not rebase the TCP every capture. This is a robot kinematic target, not a
physical weld or door actuator; actual loss of contact still rejects the motion.

`kind: revolute_door` is a post-grasp Motion in the `custom` Action's `move` slot.
It uses `backend: wholebody_qp`, `role: wholebody`. The standalone
FastSim-WholeBodyQP library owns Pinocchio, Coal, Pink and OSQP; Mission owns scene
capture, resource leases, physical bindings, control submission and cancellation.
No changes to the FastSim or UniRoboSim implementation are required.

For a single `contact.mode: push` Motion without handoff, a fresh measured
completed door angle ends the Motion without another movement command. The panel
may separate from the pushing finger at its stop. This terminal separation does
not relax contact requirements before completion, penetration checks, admitted
geometry, contact direction, or timestamp freshness. Grasp and handoff behavior
are unchanged.

## Optional retreat after a completed push

By default, a completed push stops as described above. Set these Motion fields
to retreat before reporting completion:

```yaml
execution_mode: incremental
push_retreat_distance_m: 0.02
```

The distance is in metres, finite and within `[0, 0.1]`; zero (the default)
disables retreat. Only single-hand push contact without handoff or a secondary
end effector is supported. Full-trajectory, pipelined, continuation and
external-release execution are rejected.

After measured door completion, Mission freezes the measured tool's world pose
and offsets it along the panel's outward normal. The same QP preserves tool
orientation. Completion requires measured position and orientation within the
existing alignment tolerances; the door must remain within its goal tolerance.
Collision, penetration, joint bounds, held joints, observation freshness and
Motion timeout checks remain active. No new collision exemption or physical
contact change is introduced. The requested distance does not guarantee clearance
for the next planner's collision representation: verify the subsequent withdrawal.

## Held-object collision exemptions

Add this field to the `revolute_door` Motion that opens the door while carrying an object:

```yaml
robot_collision_exempt_objects: [milk_box]
```

Each value is a bound task object alias, resolved like `door.object`. The field is
a sibling of `door`, `contact`, and `solver_profile`, not a solver config option.
The default empty list preserves existing collision checks. Multiple objects are supported.

For a `scene.objects` entity, also merge this planning scope into the Run's
existing `plugins.mission.access`, preserving its `services`, `control`, and
`observe` grants, including the services and control scope required by
`planning.capture`. This list uses canonical scene entity IDs, not task aliases:

```yaml
plugins:
  mission:
    access:
      # Preserve existing services, control, and observe grants.
      planning:
        expected_motion_entities: [objects.milk_box]
```

This authorizes the expected motion during scene revalidation without adding
the object to robot control bindings. Missing scope is rejected with
`expected motion entity is outside the plugin binding`.

Every collision geometry of each selected entity is exempt from checks against
all robot collision links in this motion's QP and geometry checks using the same
capture. Robot self-collision, other objects, and door contact rules retain their
existing behavior. Duplicate or unknown aliases, entities without collision
geometry, and aliases resolving to the robot or current door are rejected. The
objects remain in the capture with normal geometry, pose, and velocity validation.

The permission lasts for this Motion only. Omit the field or set `[]` on the next
Motion to restore checks, including when reusing the solver and geometry cache.
This is an explicit declaration by the caller: it does not detect grasping,
slipping, or release and does not require a simulation attachment. Use it after
establishing a grasp; dropping the object during the motion does not revoke the
permission. It creates no physical attachment or simulation contact filter and
adds no carried-volume planning against doors, walls, or other environment geometry.

## Optional active-hand velocity reference (0.1.27)

`active_hand_speed_rad_s` opts a `release_then_enter` Motion into a measured-hinge
pose/velocity reference. Omitting the field preserves the previous controller.
Other handoff orders and motions without this serial handoff reject the field.
The value must be finite and in `(0, 0.5]`; `0.5` is a configuration request limit,
not a demonstrated physical safe speed. For an experimental request, add this
field to an otherwise complete serial door Motion:

```yaml
active_hand_speed_rad_s: 0.12
handoff:
  pull_effector: left
  push_effector: right
  push_geometry: refrigerator/door_panel
  order: release_then_enter
```

The pulling pose retains the initial measured door-relative grasp transform.
Its position reference follows the current measured door angle with only the
existing bounded grasp-deflection compensation; it does not add the previous
nominal arc lookahead or its measured-rate braking. The push point uses the
currently measured inside surface with zero nominal arc advance. The reference
velocity is the hinge tangent at that same target: `v = omega × (p - hinge)`.
Pulling supplies a QP `PoseTarget` whose linear velocity is at the target tool
origin; pushing supplies the existing `PointTarget.velocity` at the contact point.
Only numerical targets carry velocity; geometry checks still use ordinary SE3s.

The requested angular rate is bounded independently by the geometric chord and
modeled joint-rate envelope. Near the goal it is capped at four times the
remaining measured angle, and becomes zero inside the original goal tolerance.
Each entry into `pull` or `push` applies a one-second smoothstep request ramp using
the observed phase-entry simulation timestamp. This limits the requested speed;
elapsed time never proves executed angle, readiness, or successful application.
No future angle state is integrated. The last normalized measured configuration
is restored before computing the final numerical envelope.

Final policy phase controls velocity after same-capture transitions. `settle`,
`release`, `withdraw`, `enter`, `contact`, and `finish` supply no active-hand
feedforward. The idle hand retains its existing world hold. Pose, hinge and
velocity are expressed in the same frozen model chart of the current capture;
a common-frame rotation rotates both velocity vectors without adding an origin
translation term. This is a tracking objective, not hierarchical task priority.
The finite physical joint limits scaled by 90%, configured captured waist locks,
full collision admission, measured contact/progress, fresh captures, true ACKs,
and the existing at-most-0.1-second window remain enforced. Pull/push do not gain
an unvalidated multi-frame preview or an overlapping submission path.

After a `no_clear_tool_route` proposal result, this optional mode spaces repeated
pull-stage route proposals by ten times `max(safe_distance, alignment_tolerance_m)`
of measured door-edge travel (20 mm with the Demo's 2 mm settings). The first
search is unchanged. The original measured-world recovery trigger still forces
a search when enabled. Entering an unchecked goal-angle band also forces a search;
so does a newly stopped or reversing angle after both the original travel spacing
and angle-progress tolerance have been exceeded since the last search. Repeated
identical measurements or small jitter do not renew that search. This bounds the
proposal delay near a joint stop without granting progress or extending the stall
deadline. A failed proposal cannot permit handoff: a clear proposal must still
be followed by the existing fresh held-door full-robot preflight. Every pull
command retains the original contact, raw collision, limits, holds and ACK checks.
Omitting `active_hand_speed_rad_s` keeps the original proposal cadence.

`active_hand_reference` diagnostics identify final phase, requested and numerical
feedforward angular rates, measured angular rate, capture/integration intervals,
geometric/goal caps, phase-entry time, startup factor, target frame/point and
model-frame velocities. `numerical_point_velocity_model_m_s`,
`numerical_tangential_angular_rate_rad_s` and `numerical_to_requested_rate_ratio`
distinguish the QP output from the requested and physically measured rates; the
ratio is null for a degenerate axis or zero request. A suppression reason
identifies inactive phases, startup
or the goal band. Numerical feedforward is a request, not measured door speed or
proof of execution. This mode requires WholeBodyQP `>=0.2.2`; a complete real-asset
timing validation is still required before claiming a speed improvement or a
20-second opening. Local catalog/version changes are not an OSS publication.

The current recommended refrigerator validation is Demo's
`door_single_hand_validation.yaml`. It starts from the closed door and an upright
robot, uses upstream cuRobo approach and grasp with all five waist joints locked,
then retains the left-hand grasp while opening to -1.5 rad. Opening frees the three
base, five waist and seven left-arm coordinates; the seven right-arm coordinates
remain held. Base/waist/arm weights are 2/7/1. There is no `handoff` or `secondary_ee`,
so entry, release and timed-transfer modules are not used. This single-hand flow
is the user-selected primary plan. The two-hand entries remain experimental after
R14 and are no longer being expanded.

Single-grasp speed control also subtracts `max(0, direction * measured_rate) / 4`
from the compensated advance, clamped at zero, before applying geometry/rate
bounds and startup ramping. The rate comes from fresh measured angle differences
and simulation timestamps, not reported joint velocities. The 0.25 s braking
horizon matches the inverse native frame tracking gain. Reverse motion cannot
increase the reference advance. `single_rate_braking_rad` records this reduction.

The speed comparison used the same standard post-grasp checkpoint and direct
camera recording. `single-hand-r4-speed` added bounded grasp-deflection compensation
with the original 0.015 rad nominal advance: opening took 73.033333 simulated
seconds, with 0.428331-degree maximum reversal. Its recorded quiet tail was too
short to establish the independent 0.5 s quiet-window criterion.
`single-hand-r5-speed` raised the nominal advance to 0.03 rad, used the two-second
startup and tighter terminal window, and reached the angle goal in 35.85 simulated
seconds. However, maximum reversal increased to 1.621781 degrees, so this aggressive
variant is not the selected implementation.

The current `single-hand-r6-braking` additionally uses measured-rate braking.
Opening Action started-to-completed spans **41.333333 simulated / 222.967704624 wall
seconds**, versus 298.683333 / 988.43621842 for r3: about 7.23 times faster in
simulation and 4.43 times faster in wall time. Total startup/recording/shutdown
time was 263.537036617 seconds. Final angle was 86.099944 degrees against the
85.943669-degree target, within 0.005 rad. All 239 controller contact captures
retained the established grasp; maximum frozen-reference drift was 12.320178 mm.
Unsmoothed 60 Hz angle differences give a 25.375519-degree/s peak, 0.636358-degree
maximum reverse excursion and 48.978385 degrees of accumulated reverse travel.
Small repeated oscillations therefore remain; this is not a zero-jitter result,
and the r3 slow baseline still has lower reversal. The final consecutive tail
below 0.1 degrees/s lasted 0.533333 s and passed the independent quiet-window
audit. The 41.67 s two-camera original-speed video is
`.fastsim-demo/door-grasp-locked-validation/single-hand-r6-braking/videos/door-two-views.mp4`.
Source/configuration/checkpoint SHA-256 values matched before and after the run.
This is one checkpoint-based physical trial, not a multi-asset robustness claim;
the upstream fresh-grasp trial remains the earlier r2 evidence.

The speed regression suite covers mirrored directions, varied radii and transformed
hinges, compensation saturation/decay, rate braking and rejection of small in-band
terminal oscillations. Mission validation: 3301 passed, 30 skipped; Ruff and mypy
passed. Demo door-contract validation: 11 passed. Panel-push closing is unchanged
and uses the independently recorded earlier closing evidence below.

A subsequent shorter-step investigation did not replace r6. In
`single-hand-r7-fine-steps`, `dt` was reduced from 0.1 to 1/60 s using an isolated
profile and a fresh locked-waist grasp. Actual feedback averaged 9.98 Hz rather
than 60 Hz; the mean interval beyond the command duration was 83.56 ms of
simulation time. The early angle-speed spectral peak moved from about 6.6 Hz
(r6) to about 10 Hz. This supports excitation by the stop/start control cadence,
but is not proof that friction or grasp mechanics are irrelevant. The grasp was
lost after approximately 30 simulated opening seconds; the recorded maximum
opening was about 23.55 degrees before a 7.17-degree reverse excursion.

`single-hand-r8-fused` resumed that new checkpoint and combined captured-state
conversion and numerical advancement into one retained worker. Feedback still
averaged 9.91 Hz with 84.25 ms mean extra simulation interval. It lost grasp after
approximately 138 simulated seconds, reaching about 83.06 degrees before a
10.26-degree reverse excursion. Recorded worker timings are wall time and must
not be confused with those simulation intervals: sampled state conversion was
about 4–5 ms and the complete numerical advancement about 80–90 ms; the latter
includes contact/geometry work and is not the bare OSQP solve. Both failed trials
and their direct recordings are preserved. The ineffective worker change was
removed, and r6 source/configuration/checkpoint hashes were reverified. The shorter
period remains an isolated experiment, not the default. Continuous command delivery
and faster feedback remain unresolved; decreasing `dt` alone did not fix jitter.

`single-hand-r3-recorded` then repeated single-hand opening from the standard
post-grasp checkpoint with synchronous cameras and unchanged controller/configuration
hashes. Mission succeeded at 85.682749 degrees, within the unchanged 0.005 rad goal
tolerance. The opening Action took 298.683333 simulated seconds and 988.436218 wall
seconds; total wall time, including preparation and teardown, was 1041.624615 seconds.
All 1,647 controller captures retained the grasp. Maximum unsmoothed reversal was
0.202471 degrees. The final consecutive tail at or below 0.1 degrees/s lasted
0.583333 seconds, passing the separate 0.5-second quiet audit for this repetition;
this does not establish zero oscillation or long-term stability. This is a checkpoint
repetition, while r2 above/below supplies the complete approach-and-grasp validation.
The direct-camera initial/final images were visually checked and the finalized video
is `.fastsim-demo/door-grasp-locked-validation/single-hand-r3-recorded/videos/door-two-views.mp4`.
This valid synchronous recording replaces the failed r2 render replay as video evidence.

`single-hand-r2-full` completed the full closed-door, waist-locked cuRobo approach
and grasp, then left-hand opening flow, with formal Mission success events. Its
final opening angle was 85.674361740839 degrees against 85.943669269623 degrees:
the 0.2693075-degree deficit is within 0.005 rad (0.286479 degrees). Opening
Action started-to-completed events span 920.017473674 wall seconds and their
committed observations span 315.916667 simulated seconds, including post-Motion
settling; total wall time was 1073.1613073 seconds. This was
headless physics without synchronous cameras, so its wall time is not a direct
performance comparison with r1's camera-recorded run. All 1,657 controller captures
reported established and retained grasp, with maximum reported grasp error
4.2558 mm. This is sampled geometric evidence, not continuous contact or force
closure proof. All six recorded source/configuration SHA-256 checks matched.
The held waist references did not eliminate all physical drift: maximum deviation
from each stage's initial waist positions was 0.03482 degrees during approach and
0.001284 degrees during grasp.

The independent unsmoothed angle-difference audit still found motion reversals.
In the first two seconds of the recorded opening window, maximum reversal was
0.346253 degrees and peak absolute speed was 10.19527 degrees/s; afterward these
were 0.120105 degrees and 4.14821 degrees/s. With the same asset's static
handle-origin-to-hinge radius of 0.337408424 m, those reversals correspond to
approximately 2.04 mm and 0.71 mm of handle-origin arc travel; this is not a new
measurement of the contact radius. The final consecutive tail at or below
0.1 degrees/s lasted 0.43333 seconds, with last absolute speed 0.018851 degrees/s.
Thus the angle goal and implemented controller completion conditions passed, but
the separate 0.5-second quiet audit was **not confirmed**. This does not establish
zero oscillation or completion of every stability requirement. All 20 raw frames
from Motion completion at 333.0 s through the final 333.316667 s remained within
angle tolerance; this 0.3167-second tail does not establish long-term stability.
The public render replay reports completion of all 19,999 source frames from
0.016667 to 333.316667 s, preserving source FSR SHA-256
`a04c0e8ea487942e7d25a55fac0407933867cc6b33d1a1564a54346d7062a5ec`.
However, **media visual validation failed**: the final camera view still shows a
closed door, contradicting the recorded final angle. Replay completion does not
establish correct visual reproduction. The cause is under investigation; the
`single-hand-r2-replay` media cannot serve as opening evidence. The original
physics FSR is complete, and its measured angle and Mission success evidence
remain separate from this failed visual validation.

`single-hand-r1-full` was actively stopped without success. Its final opening
angle was 85.136095 degrees against 85.943669 degrees, a 0.807574-degree deficit
outside the 0.005 rad completion tolerance. The recorded opening window lasted
400.1333 simulated seconds; total wall time was 1452.7885 seconds. Terminal FK
reconstruction placed the actual TCP only 0.674 mm from the frozen final geometric
target, while its door-relative position differed from the initial frozen grasp
anchor by about 4.35 mm. All 2,218 controller captures reported retained grasp
contact, with no reported loss;
this is sampled geometric evidence, not force telemetry. The final 40.18 seconds
had absolute angle-difference speed at or below 0.1 degrees/s, but stillness outside
the angle tolerance is not completion. The FSR finalized correctly and the video
is playable. No specific friction or stiffness cause is established without force
telemetry. The terminal-feedback revision described below is implemented. Its
frozen revision passed the Mission suite (3,286 passed, 30 skipped) and the 11 Demo
door tests. The r2 physical result and its remaining quiet-window limitation are
reported above.

The simple version opens a door with one hand. Adding **only** `secondary_ee`
gives the same QP another tool position objective. Omitting it preserves the
single-hand version. Both versions apply robot self collision, robot-door and
robot-environment constraints to the complete modeled robot, including both
arms and the enabled base. Higher positive joint weights discourage base motion;
they do not disable its coordinates.

```yaml
move:
  kind: revolute_door
  robot: g2
  ee: right_gripper_center
  solver_profile: door_qp
  door:
    object: door
    joint: hinge
    target_angle_rad: -0.872664626
  contact:
    geometry: door_recess_lip
    robot_frames: [gripper_r_left_support_link, gripper_r_right_support_link]
  secondary_ee:
    ee: left_gripper_center
    target:
      name: world_to_left_gripper_center
      pose:
        source: inline
        frame: world
        data:
          - name: assist
            position: [0.95, 0.1, 1.2]
            quaternion: [1, 0, 0, 0]
      trans: []
```

`door` selects the object, revolute joint and goal angle; `contact` owns
collision permissions and the optional `mode` (`grasp`, the default, or `push`).
Both groups are required. Omit `secondary_ee` for one hand.
Optional groups reject `null`, and all groups reject unknown fields. `grasp`,
`tool`, `tracking` and authored axes have been removed and are rejected.

Without handoff, Motion `ee` selects the primary EE at its origin.
Handoff uses the robot preset's local tip offset instead (see below).
The former `tool.point` specified a contact offset from the EE origin. Direct EE
tracking needs no such offset. Both primary and secondary EE names must belong to the complete robot model.

`door.joint` resolves a unique authored name on `door.object`. Its child link
automatically supplies the panel frame. At the first revalidated capture, read the
current EE position `p0` and panel pose `T_d0`, then freeze `p_local = T_d0^-1 p0`.
For rigid-grasp tracking, also retain the full initial transform
`T_d0^-1 T_ee0`; the unadvanced pose reference is `T_d(t) (T_d0^-1 T_ee0)`.
Each subsequent reference is `T_d(t) p_local`, advanced around the measured hinge
by the automatic lookahead. No authored grasp link, door-side point or tool-side
point is needed. Collision geometry never selects the kinematic position reference.
Capture once per Motion: recapturing each cycle would hide slip. A new Motion
establishes its own reference.

Physical grasp acquisition is a precondition. Initial zero error follows from
capture and cannot prove contact or an established grasp. Progress retains
`grasp_error_m` for the geometric EE-to-frozen-door-reference deviation. It detects
subsequent position drift, not contact force. At the first capture, opposing
contact normals on distinct declared contact frames can establish a geometric
witness. Those collider pairs stay frozen. During pulling, at least one original
pair must retain signed gaps within the model position tolerance (including the
penetration bound), with distinct surface witnesses separated across the current
finger centers. Mesh penetration normals can jump at triangle seams; they
establish the pair but do not redefine it every frame. This permits compliant or rolling
contact without treating the TCP as a welded material point. It does not prove
force closure. In the legacy `support_then_release` policy, retained contact lets the arc advance
from the current measured grasp so permitted rolling does not pull the tool back
toward the initial TCP. Grasp mode without handoff and serial pulling keep the initial full door-to-tool
pose reference described above, including orientation.
Without an initial opposing witness, the captured-reference tracking and original
TCP drift guard remain active. The frozen diagnostic reference is never reset.

### Single-sided panel pushing

Set `contact.mode: push` for a hand that already touches a door panel. This mode
requires a declared finger collider within the position tolerance, a compressive
normal with a lever in the requested hinge direction, and continuity on the
initial panel side. It rejects missing geometry, excessive penetration, normal
separation, and contacts that would require pulling. Tangential surface sliding
is allowed. The QP tracks a measured finger surface witness with a point task;
it does not impose a frozen TCP-to-panel transform or opposing-grasp test.
`diagnostics.push_contact` reports the selected finger, gap, and surface point.
This geometric evidence does not measure contact force. A two-hand `handoff`
must still start in the default `grasp` mode.

For legacy `support_then_release` grasp tracking, read the axis from the selected physical revolute joint. At the first capture,
freeze its tool-local direction `u0 = R_ee(0)^T a_h(0)`, then constrain
`R_ee(t) u0 ≈ a_h(t)`. This retains the EE's initial overall inclination relative
to the hinge while allowing only spin around the hinge axis. No predefined EE
axis needs to be parallel to the hinge. The numerical band reuses the solver's
`alignment_tolerance_rad`. Observed inclination drift outside that band fails
without a retained opposing-contact witness; with that witness, the same QP cone
continues correcting inclination while measured contact validity gates execution.

`contact.geometry` is the exact ID of the independently marked collider (formerly
`handle_geometry`). `contact.robot_frames` contains the robot frames permitted to
touch it (formerly `contact_frames`), typically finger or gripper contact surfaces.
QP clearance is exempted **only for those frames paired with that single collider**.
Other colliders on the same link, other robot parts and environment constraints
remain active. The list must be nonempty with unique nonempty names. It does not
create a grasp, change simulator collision flags or control contact forces.

Contact geometry may belong to the panel link or its fixed descendants. Runtime
checks its rigid relationship to the selected hinge; another door or an intervening
movable joint is rejected. Its owning link comes from the collision catalog without
extra authoring. Kinematic tracking always uses the hinge child and initial EE.

For a recessed grip, manually split the load-bearing lip into its own mesh and
declare it as an **independent physical collider**, then select it with
`contact.geometry`. No additional grasp link, point or handle naming is required.
Splitting only the visual mesh is insufficient if capture still exposes
the whole panel as one collider. The adapter preserves captured triangle meshes; declared convex components
remain separate. Avoid an upstream convex hull that already fills the cavity.

`secondary_ee.target` uses the existing **PoseTarget `name / pose / trans`**,
replacing the custom `tool_frame / position / weight` fields. The final relation
(`target.result`) selects the second tool frame, which must exist in the robot
model and differ from the primary tool. Inline, local and remote pose sources are
validated and frozen at admission. World, robot, object, object_link and ee frames
and constant, sampled and lookup transforms use the common Pose contract. Quaternions
are WXYZ; `trans` is required and can be empty. `robot` uses the aligned model root;
`ee` uses the current secondary tool pose.

The full chain is resolved from the first revalidated capture. Select the generated
position nearest to the current secondary tool in world space, breaking ties by
generation order, then freeze that world target. Progress includes
`secondary_goal_index`. This deterministic local selection is not a global
reachability search. The second tool retains position-only tracking with free
orientation. Quaternions still participate in chain translation and must not be
discarded before expansion. Its internal position weight remains 2.0. Secondary
error is reported but is not an additional door-completion condition.

Completion uses the **measured physical door angle** and the internal
`RevoluteMotion` detector's default tolerance. `angle_tolerance_rad` is no longer
an authoring field; supplying it is rejected. Grasp mode without `handoff` requires
absolute measured angle error at or below 0.005 rad. On entering that band, it
freezes the measured TCP pose in world coordinates and continues QP holding with
the existing drive preload. Completion requires at least three fresh captures
spanning `max(0.5 s, 5 * dt)`, all inside the goal band, with their measured angle
span at or below
`0.1 * min(goal_tolerance, alignment_tolerance_rad, alignment_tolerance_m / r)`.
Leaving the goal band clears this hold and observation window and resumes angle
tracking; a previously latched detector result cannot complete the motion.
Legacy supported handoff and panel-push mode retain completion on entering the
internal tolerance in the goal direction or passing the goal. Predicted angles,
EE errors and command counts cannot declare success. The serial
`release_then_enter` policy additionally requires completed transfer, measured
push progress, retained inside contact, and a stationary door within the angle
tolerance; merely passing its target does not complete that policy.

`door.target_angle_rad` must be finite and within the physical joint limits.

Tracking parameters are derived internally. Each cycle uses the perpendicular
captured EE reference radius `r`, control period `dt` and modeled joint speeds.
Grasp mode without handoff uses a nominal advance of 0.03 rad; serial
`release_then_enter` retains 0.015 rad. Single-grasp tracking and serial `pull` add filtered forward
tangential deflection between the frozen grasp reference and measured tool, capped
at one nominal advance and enabled only for an established retained grasp. The
filter coefficient is `1 - exp(-4 * dt)`; opposite-signed displacement or unretained
contact decays the compensation toward zero. This compensates measured load
deflection without rebasing the grasp or assuming an asset-specific radius.
Both subtract a braking lead from the fresh forward door-angle difference rate
over the inverse tracking gain. Serial compensation is active only in `pull`;
settling, release, transfer and push retain their own targets and original
certificates. Stale-command revalidation does not update this filter or its rate
history. The geometric bound
`acos(max(-1, 1 - alignment_tolerance_m / r))` and the joint-rate envelope
`v_tan * dt / r` may reduce it.
This uses position tolerance to bound the arc approximation, not to cap arc length.
Single-grasp tracking adds bounded integral feedback from actual door-angle error
to compensate residual error near the target. The bias and resulting angular
advance remain within the existing lookahead bound; the frozen door-to-tool
grasp reference is not recaptured. Integration is conditional to avoid winding
up while the advance is saturated. A two-second smoothstep ramps single-grasp startup without reducing its
steady-state advance; serial startup retains one second.
Serial and legacy paths continue to clip their advance to the remaining angle.
Legacy supported handoff and panel-push mode retain `alignment_tolerance_rad` as
their nominal horizon, with the same geometric and rate bounds. Single-hand
panel-push closing retains its previous contact and control behavior.
Here `v_tan` is the reference-speed upper bound from the tangential point Jacobian
and movable joint rate bounds. Held joints contribute no speed; both URDF limits
and solver joint motion preferences bound the rates. This chooses a reference
advance; QP constraints still determine actual feasible velocity.
Reject a radius unresolved at model position precision or no modeled tangential
motion capability.

Contact gaps and the fallback EE-to-panel-reference guard reuse `alignment_tolerance_m`. Solver model
alignment defaults are 0.002 m and 0.01 rad; these remain shared model settings rather than per-Motion
tracking knobs. The command budget is `ceil(motion_timeout_s / dt)`. A final measured
completion check is allowed after the budget's last command, but no further command
can be sent. The outer Motion wall-clock timeout also remains active. Budget and
timeout exhaustion can only fail, never substitute for measured completion.

Legacy flat fields are rejected. Move `handle_geometry/contact_frames` to
`contact.geometry/robot_frames`. Remove `grasp`, `tool`, `tracking`, all authored
axes and `angle_tolerance_rad`; use PoseTarget for the secondary goal. Recompile
Plans and do not reuse checkpoints across a changed Plan.

Blueprint bindings may change existing numeric leaves, including inline secondary
candidate coordinates. Objects, joints, contact geometry, robot contact
frames, Pose names and external source identities are frozen selectors.

Physical grasp acquisition precedes this Motion. It creates no weld, door motor or
contact-force controller. The contact witness and fallback position guard above
validate subsequent observations. `contact.geometry` rejects compounds. Legacy
supported handoff retains the primary grasp's initial hinge-relative inclination
with free spin around the hinge; grasp mode without handoff and serial pulling
track the initial full door-relative pose. All use whole-body velocities and hard
constraints, including held robot geometry.
The secondary objective is weighted, not a strict priority. Moving geometry and
velocity are reread from each revalidated state, without authored angle gates,
waits or staging waypoints. Step-budget or Mission timeout exhaustion is failure.

## Installation and control contract

Install the standalone repository and Mission's optional `wholebody` extra in
the Python 3.12 `isaac6` environment. Other Mission backends do not import native
QP dependencies. Physical execution uses the three-layer declaration:

```yaml
door_qp:
  robot: /assets/robot.yaml
  solver: /assets/qp.yaml
  profile: /assets/profiles.yaml#door
```

Set `reference_link: mobile_base_link` in the robot asset alongside `schema` and
`urdf`. Mission owns this common robot mapping for alignment and the legacy 1 m window;
it is not forwarded to the solver. `profile.base_link` selects the solve chain
and may differ from the physical reference link.
The following direct declaration constructs only the numerical backend; without
robot mapping it cannot execute a physical door motion:

```yaml
door_qp:
  backend: wholebody_qp
  role: wholebody
  config:
    urdf_path: robot.urdf
    tool_frame: right_gripper_center
    geometry_backend: cuda
    dt: 0.02
    safe_distance: 0.02
    activation_distance: 0.12
    max_iterations: 10000
    joint_motion:
      joint_mobile_forward: {speed_limit: 0.12, weight: 0.6}
      joint_mobile_side: {speed_limit: 0.12, weight: 0.6}
      joint_mobile_yaw: {speed_limit: 0.25, weight: 0.6}
    held_joints: [idx71_gripper_r_inner_joint1, idx31_gripper_l_inner_joint1]
    held_joint_targets: {idx71_gripper_r_inner_joint1: -0.78, idx31_gripper_l_inner_joint1: 0.0}
    excluded_frame_pairs: []
    allowed_static_contacts: {}
```

Supply audited self-collision exclusions for the actual mechanism; the generic
default excludes nothing. Explicit static contact permissions can handle modeled
wheel-ground contacts but cannot exempt dynamic geometry or any door geometry.
The physical component must grant one joint-position group containing **every
independent solver joint**. G2's reduced mimic model has 35 independent velocity
coordinates; mimic followers must not be commanded independently. `dt` must obey
the granted command-rate limit. The robot and door must both belong to the
plugin's compiled bindings.

Every command uses a public collision-aware planning capture and one-shot
revalidated submission handle. The QP consumes the revalidated observation,
including the measured hinge and moving geometry. All robot joints are submitted
atomically with `ALL_FRAMES_APPLIED`, then recaptured. Completion consumes a new
physical angle observation and submits no further motion segment. Reset, stale
timestamps, changed geometry layouts, mismatched model frames, solver rejection,
missing seals and failed control segments reject execution and release owned
resources. Existing submission cancellation drains the submitted segment.

For `release_then_enter`, a later command whose sealed observation expired can
be retained only after public admission reports rejection with zero accepted,
started or applied frames. Mission freezes its original complete candidate,
nominal path reference and previously issued drive reference in physical
coordinates. A fresh capture checks the same world holds, raw joint limits,
door drift, contact permissions and complete scene/self geometry, without
solving again or advancing the phase, path index or controller history. The
actuated target values remain identical; each retry creates a new chunk and
one-shot seal. Fresh admission preserves the original drive-tracking bounds,
quiet anchors and remaining phase/path deadlines. The existing freshness limit
remains unchanged. Retry exhaustion,
fresh guard failure, identity change and cancellation stop execution. The first
unapplied command retains the existing bounded start retry. Progress and
`mission.revolute_door.command_revalidated` events report requested targets;
only a successful control result establishes that frames were applied.

Mission batches conservative whole-robot scene/self AABB checks at each layer's
original threshold: `max(0, safe_distance - alignment_tolerance_m)` for ordinary
model validation and `safe_distance` for strict tools. Only a finite lower bound
strictly beyond that threshold plus scaled roundoff may skip a Coal distance
check. Successful public `valid_pose` checks use a bounded 512-entry LRU keyed by
the exact complete SE3 matrix bytes and validator identity; changed matrices are
revalidated and closing the window clears the cache. `obstacle.validate()` still
runs in full each time; current shapes, world placements and obstacle selection
retain their existing checks. All other guards, sampling and the 0.25 simulated
second SDK deadline remain unchanged. This internal optimization does not
establish a native pass, measured speedup or improved door opening.

Primitive geometry, declared convex meshes and original triangle meshes are supported. Unsupported
resource representations and nonuniformly scaled curved primitives are rejected.
The adapter verifies collision-bearing URDF frames against captured physical
frames; this is not a proof that two different mesh assets are identical.

This is a local differential controller. It can stop at a local minimum and does
not guarantee that every second EE target is reachable before the door goal.
Discrete linearized inequalities do not prove continuous physical collision
avoidance under arbitrary tracking error, latency or contact dynamics. Solver
rejection is not a certified physical emergency stop. Unit/contract tests are
separate from full G2 scene acceptance and end-to-end control-rate measurements.

`PosePathMotion`, `pose_path`, its transform expansion and MPC session helper
have been removed. Old configurations fail strict decoding. The shared navigation
trajectory utilities and standalone cuRobo MPC backend interfaces remain.

Position references are integrated persistently from the prior command, while
kinematics and inequalities always use measured state. Non-held joint tracking
error beyond `max_tracking_error_si` (default 0.05 in joint SI units) rejects the
execution. Locked coordinates have zero QP velocity at their current measured
positions: an uncommanded gripper cannot supply fictitious avoidance motion.
The drive reference separately retains the last fully applied command, including
completed physical-joint holds. Passive coordinates follow fresh measurements.

Passive closure measurements just outside a URDF limit are bounded only within
the existing positional/angular model precision. The numeric state and its hold
use the same bounded value, preserving zero modeled velocity. Raw observations
remain unchanged; `passive_limit_adjustments` reports measured and model values.
Larger deviations are rejected; active-joint limits are not relaxed.
For all scalar joints, float32-sized boundary roundoff (at most
`32 * float32.eps * max(1, abs(bound))` in joint SI units, allowing accumulated
pose/joint conversion roundoff as in geometry alignment) is reconciled before
constructing the numeric state and hold. `joint_limit_roundoff_adjustments`
discloses these corrections without changing observations or URDF limits;
larger active-joint hold violations still fail.
`held_joint_targets` is validated against locks and scalar limits; it does not
override the measured lock or command a new physical grasp. With no previous
applied reference, initialization uses the measured position. This preserves an
existing position-drive preload without estimating contact force.

## Geometric pull-to-push handoff

Add `handoff` to a custom Action's `revolute_door` Motion to enable Mission's
contact-transfer policy. `secondary_ee` alone retains its original,
fixed-world position objective; it does not release the pulling hand.

```yaml
# Fields inside the custom Action's move Motion; contact frames must match right_tip.
handoff:
  pull_effector: right_tip
  push_effector: left_tip
  push_geometry: door_inner_panel
secondary_ee:
  target:
    name: world_to_left_gripper_center
    pose:
      source: inline
      frame: object_link
      object: door
      link: panel
      data:
        - name: inside_push
          position: [0.35, 0.0, 1.1]
          quaternion: [1, 0, 0, 0]
    trans: []
```

`handoff.order` defaults to `support_then_release`, preserving the supported
transfer. `release_then_enter` selects the independent serial policy described
below: preserve the helper's captured waiting pose, release and withdraw the
pulling hand, then insert the helper. It does not require an authored helper
preparation point. Neither order acquires the initial grasp.

These coordinates are illustrative and **must be annotated for the asset**.
Use a point on the permitted inner surface, avoiding bins, racks, handles and
contents. The annotation's +Z axis points into the permitted inside approach
space; its quaternion is WXYZ. It describes the surface side, not an EE attitude.
`link` must be the selected hinge child or a fixed descendant. The exact
`push_geometry` must belong to that moving door and be an independent,
non-compound collision shape. Keep the frame, bins and contents as separate
captured obstacles. Do not exempt a convex hull covering both the panel and bins.
A point annotation cannot compensate for missing obstacle geometry.

Declare the referenced presets in the robot asset (both `fastsim-robot/1` and
`fastsim-robot/2` support `effectors`):

```yaml
effectors:
  right_tip:
    frame: right_gripper_center
    point: [0.0, 0.0, 0.0]
    contact_frames: [gripper_r_left_support_link, gripper_r_right_support_link]
    open_joints: {right_finger_joint: 0.04}
  left_tip:
    frame: left_gripper_center
    point: [0.0, 0.0, 0.0]
    contact_frames: [gripper_l_left_support_link, gripper_l_right_support_link]
```

Frame/joint names and opening targets are asset-specific. `point` is a local
control-tip offset in metres, used to seed the region search. The pushing task
selects a measured surface witness from all permitted contact links and expresses
that witness in the registered EE frame; it does not drive the TCP into the panel.
The complete two-finger mechanisms can be declared, including proximal links,
finger bodies and pads; the common slider, base, palm and wrist retain avoidance.
The Demo's current `right_inside` preset declares the ten collision frames with
prefix `op3_e_r_link` and suffixes `12/14/15/16/17/22/24/25/26/27`. Empty frames
`13/18/23/28`, common slider `1`, base, palm and wrist are excluded. This is an
asset-specific declaration, not a solver rule based on those names.
Primary `frame` must equal the profile EE/tool frame;
the secondary result must match the pushing preset's frame. The primary contact
list must equal `contact.robot_frames`, and the two lists must be disjoint.
For `release_then_enter`, every declared contact frame must also own collision
geometry within its corresponding tool subtree. A known frame on another robot
branch, or a frame without collision geometry, is rejected at construction rather
than silently omitted from contact or swept-clearance checks.
Primary opening joints must be scalar, independent URDF joints, held by the
profile during pulling; opening targets must respect URDF limits. Ordinary free
coordinates open through QP integration. A closure locked by the tree-planning
contract instead requires a separately admitted physical-joint group: after a
feasible release step, Mission closes the capture, executes that bounded physical
motion, and recaptures the changed geometry. It never unlocks the tree model.
Opening proceeds from measured positions in increments of at most one quarter of
the joint's linear or angular model tolerance (0.5 mm with a 2 mm linear tolerance).
Serial captured physical admission further caps each jaw increment at one
sixteenth of that tolerance (0.125 mm here), including ordinary release, to reduce
door motion between fresh observations. Numerical requests keep their existing
quarter-tolerance bound. Neither bound certifies physical door stability.
Each physical increment requests one QP period; physical velocity limits and
settlement still apply. Between increments the whole-body QP can adjust the hand
pose; successful adjustments become the next hold reference. Further opening
pauses when another obstacle is closer than the avoidance distance. In the default
`support_then_release` policy, when every declared primary finger clears the
captured handle and its outward translation path,
release ends and
the measured partial aperture is held during retreat. The preset opening target
is a maximum stroke, not a mandatory full opening. The default policy's geometry-free
numerical callers instead require the authored opening position within model tolerance;
the serial policy rejects missing handle geometry and has no such fallback.
These discrete checks do not certify a continuously collision-free opening sweep.
Withdrawal admission additionally uses bounded conservative advancement against the
captured handle geometry. A positive current gap with an obstructed intermediate
exit pose does not admit release. The distance bound covers pure translation at the
captured door pose; it is not a certificate for later door motion or all scene obstacles.
The serial policy extends withdrawal checks to the entire tool and all captured non-exempt
scene obstacles, as described below. `release_path_clear` records the result.
An uncertified path keeps incremental release
active; reaching the gripper limit cannot bypass it.
When a finger approaches another obstacle, the primary pose reference recovers one
model tolerance of working clearance beyond the avoidance boundary before further
opening. This translation is limited by the currently available handle clearance;
`release_pose_offset_m` reports it. Holding exactly the measured pose at the hard
avoidance boundary is insufficient to make room for the next jaw increment.
Release and push each start a new progress interval; helper preparation time is
not counted against completion of the physical release.

Mission resolves/admit-freezes the Pose source and transform chain once. It then
freezes each candidate in the admitted panel-link frame and reconstructs
`T_world_link(t) * T_link_candidate` from every revalidated capture. The selected
candidate index stays fixed. The same capture supplies robot positions, measured
hinge state, door pose and obstacle geometry; an anchor identity change fails.
There is no per-tick file/network reload or repeated sampling.

In handoff mode, the annotation's +Z selects the inside approach direction; its
position is a region marker, not a unique contact target. Mission projects the
measured helper contact surfaces onto the inward-facing triangle-mesh or box surface with a
positive opening moment arm, clipping the hinge dead zone at model precision.
An interior visibility ray rejects hidden back faces of layered panels; an invalid
nearest projection searches the remaining surface candidates. The
surface reference is recomputed from measured geometry, preserving mesh holes.
This local projection is not a global reachability proof; QP collision and joint
limits still gate commands. Other geometry representations fail explicitly.
Without `handoff`, `secondary_ee` retains its point-target semantics.

### Experimental serial release before entry

`release_then_enter` runs explicit `pull → settle → release → withdraw → enter →
contact → push → finish` phases in `SerialDoorHandoff`. Upstream planning establishes
the primary grasp. On the first opening capture, the helper's actual full pose is
saved in world coordinates; no dedicated outside preparation action or waiting
point is required. Waiting supplies a task for
that world pose rather than freezing its joint branch: carrier movement must be
compensated by the arm. Full-body numerical planning includes both hands,
subject to the caller's explicit joint holds and positive motion weights. Checked
withdrawal and entry track the resulting timed nominal joint path with bounded
joint feedback. The Demo profile uses base/arm/waist weights 2/1/7; it releases the pre-grasp waist locks
for pulling and pushing. During `settle`, `release` and ordinary `withdraw`, the
two tools' shared ancestor coordinates are captured once and held. Their measured
drift is checked against model alignment tolerances. Full measured FK remains the
collision source; a small tracking error is never erased from the observation.
The live QP uses the current legal carrier measurement for its numerical locks,
predicting zero carrier velocity. Physical command assembly retains the original
captured carrier references and checks the complete raw measured recovery. This
avoids a one-step return conflicting with the QP's joint-limit approach envelope;
it does not reanchor the physical hold or relax its drift and geometry checks.
The ordinary branch releases these temporary carrier holds after measured safe
withdrawal. A complete freshly checked whole-body withdrawal and entry alternative
can release only authored free carrier axes earlier, while checking the waiting
tool's complete pose at every retained, timed and outgoing command sample.
Entry retains every caller-declared hold and plans both tools together:
the released hand keeps its full world-pose target while the base, waist and arms
can move along the checked timed path. Every fresh capture checks the actual
released tool against the remaining door sweep, including passive coordinates.
Both the integration path and its timed samples must keep the released tool clear
of that sweep; endpoint success alone is rejected. Each outgoing command repeats
the parking check with raw passive measurements. These are sampled model checks,
not native continuous collision detection or a guarantee of physical tracking.
Nominal Cartesian withdrawal/entry admission adds a full pose check for the stationary hand at
one quarter of the configured alignment budget (0.5 mm / 0.0025 rad here) for the start
and checked samples on the original path, shortcut chords and timed path; a start outside this reserve also
rejects, with no reanchoring or extra seeds, while actual 2 mm / 0.01 rad checks and
original budgets remain unchanged, and this approximation reserve does not guarantee
servo tracking.

Only a nominal stationary-hand rejection during the final timed-path guard records
`timed_state_guard_failure` in that compound attempt: the actual complete candidate
model q, target SE3, frame, position/rotation residuals and quarter limits. Its
`callback_index_zero_based` counts real guard invocations, not timed samples, knots or
segments. Nonfinite residuals are `null`, with `position_residual_finite` or
`rotation_residual_finite` false; the original rejection reason remains unchanged.
An earlier collision refusal, parking refusal or unadopted simplification probe
does not invent such a callback witness.

A successful complete release and transfer model proof that the host confirms was discarded for
a fresh capture leaves only a direction proposal and does not authorize execution of the old path.
With the original stillness conditions satisfied, each fresh capture first uses the
complete raw tool clearance, exit corridor and bounded correction rules, and each jaw step retains its own
fresh C2 admission without repeating full IK just to continue opening, while a
nonstationary door keeps the current jaw hold.
Once the raw corridor is clear, an unready issued drive and raw reserve below
`safe_distance + alignment_tolerance_m` (4 mm here) select persistent reserve with the
original world/carrier holds; a ready drive adds no universal 4 mm raw requirement.
The locally certified proposal unloading may precede future entry planning.
Actual withdrawal still requires a fresh complete compound, a fresh raw corridor
check and every original guard, including the pending withdrawal replan on the
next fresh capture, and proposal reuse adds no planning time credit for the same
progress marker.
Command recovery may start with a held-axis error within that axis's model alignment
budget. The checked allowance shrinks along the measured-to-command segment to the
ordinary hold precision at its endpoint; larger measured drift rejects recovery.
These frame-pose tasks are weighted objectives. A final residual within tolerance
does not certify that a nominally held hand stayed within that tolerance at every
intermediate sample; it must not be described as a hard pose lock.
Across stages, a change in the solver model frame re-expresses saved holding poses,
withdrawal directions, entry routes and outstanding waypoints in the new frame.
Their physical world references do not move with the model origin; withdrawal
directions receive only the rotation part of that coordinate change. The helper's
captured waiting pose and any paused entry pose likewise retain their world meaning.
Once a timed joint certificate is retained, model-frame changes beyond the model
position/angular tolerance reject execution and require replanning; re-expressing
SE3 goals alone cannot preserve an already timed joint path.

1. `pull` opens the aperture with the helper's waiting-pose task active. Geometry
   generates at most 20 direct and free-edge routes from up to five visible inside
   surface candidates, using the measured hinge and panel extent. Shallow endpoints
   place the declared pushing finger geometry inside; deeper alternatives use the
   whole tool's extent. The wrist need not enter the inside half-space before a
   finger can push. Complete-tool bounds still govern every route's clearance.
   No fixed opening angle, world-axis rule, or asset-specific entry point decides
   the transition.
2. Candidate tool translations must clear the captured non-exempt scene. A
   withdrawal search derives directions from measured tool, handle and panel axes,
   with distances set by their complete geometry bounds. At most twelve distinct
   exit candidates are retained; directions with a dot product of at least 0.985
   are merged. A parked tool must clear the entire future hinge arc against the
   selected door link and all its captured fixed descendants, without contact
   exemptions. Collision geometry below an additional movable descendant joint
   is rejected because its future path is unspecified.
   Once an entry translation clears, the policy enters `settle` and requests a
   physical holding pose before any expensive full-robot rollout. Fresh captures
   must show that the held door is stationary. `BoundedFramePlanner` then tests
   the full robot's withdrawal and entry,
   including joint limits, explicit holds, captured-obstacle collision and self-collision.
   It uses an independent numerical solver with the current Motion's velocity
   limits, so prospective rollout and reset do not alter live execution history.
   After a geometric route attempt or numerical preflight, physical execution
   raises the internal `DoorRevalidationRequired` signal before a live QP step.
   Mission discards the unused submission seal, captures again, and calculates
   the live command from the new observation. It neither advances live solver
   history during preflight nor submits a command under the old seal.
   This preflight keeps the current closed-jaw geometry and its existing grasp
   contact exemptions; it checks carrier/arm feasibility, not physical release.
   Before release, the first four exits with an extra 0.05 m geometric parking
   margin are preferred, followed by the first four ordinary exits. Duplicate
   endpoints are removed, leaving at most eight exits. Each exit offers up to
   four clear entry routes. Geometric entry proposals first use `safe_distance`
   plus the larger of model alignment tolerance and five percent of the complete
   tool footprint. If none clears, one bounded second family uses
   `safe_distance + alignment_tolerance_m`. Both families check the same complete
   geometry and captured scene at `safe_distance`; the smaller proposal offset
   does not lower the safety floor or increase the numerical candidate budget.
   Each rejected entry proposal records its first failing collider/obstacle pair,
   segment and actual distance sample in `entry_route_proposal`. Rejection reasons
   distinguish collision, nonfinite distance, insufficient advancement and the
   unchanged 256-sample certificate budget. Evidence comes from the original
   check without another distance query; an uncertified route remains rejected.
   Initial pulling retains the original door-travel proposal gate. Only after
   the current held preflight loses all clear entry routes and resumes pulling
   can fresh measured helper-tool or scene geometry trigger a recovery check.
   Comparisons use world geometry so a numerical-root rebase alone does not
   trigger it. Recovery retries grant no progress credit and do not renew the
   original stall deadline.
   One shared twenty-run budget counts withdrawal,
   original-entry and continuation-fallback numerical attempts, so the search
   may stop before all candidate combinations are attempted. After withdrawal,
   up to twenty entry proposals remain available under the same twenty-run bound.
   Numerical success remains in `settle` until another fresh observation admits
   release. Numerical rejection resumes pulling without opening the jaw.
3. `settle` targets the primary holding pose. While the door remains held,
   measured angular speed and angle drift must satisfy the positional/angular
   precision budget over the short feedback window `max(0.2, 2*dt)` seconds.
   Stillness must persist for that window; a single low-speed sample is insufficient.
   Velocity measured under the grasp is not extrapolated over the later unsupported
   transfer. The full-robot preflight runs only under this observed hold, so the
   previous pulling command cannot continue throughout a long numerical search.
   Door drift can invalidate the candidate and resume pulling. Failure to
   settle within `max(5, 100*dt)` seconds fails instead of waiting indefinitely.
4. `release` uses `IncrementalRelease` and fresh measured jaw positions for every
   small opening step. All terminal tool geometry, including palm and both finger
   bodies, must clear the handle and its withdrawal path against every non-exempt
   captured scene obstacle. The handle is checked even for previously allowed contact
   frames. Missing handle geometry is rejected. Bounded pose corrections may
   recover working clearance; full opening and elapsed time are not success gates.
   Pose correction and jaw opening run in separate physical steps. The physical
   closure transaction then captures geometry and all robot coordinates again.
   `fastsim-kinematics>=0.1.3` (the `kinematics` extra) projects captured point
   closures connected to the opening drivers on the measured branch, including
   their passive joints. Physical scalar captures may also include declared URDF
   fixed joints and mimic followers. Mission selects every independent coordinate
   at the projector boundary, preserving its raw value without clipping or angle
   wrapping; missing, unknown or nonfinite coordinates reject admission. The
   original capture remains unchanged. Unaffected coordinates, including the other hand's
   linkage, retain their complete measured values. Missing closure
   coverage, inconsistent seeds, singularities and branch jumps reject prediction.
   Seventeen bounded continuation intervals check the projected piecewise joint
   path against scene and self-collision, including all geometry changed by initial
   closure correction. Collider motion bounds include rotation and shape radius;
   moving obstacles use the actual scheduled segment duration.
   Collision proof may bisect an interval along that same complete scalar joint
   line when its endpoints pass but the robot-motion bound is too coarse. One
   admission shares at most 64 extra splits; every child retains full scene/self
   checks and the original full-duration obstacle budget. Endpoint violations,
   an unsafe midpoint or exhausted refinement budget reject admission. These
   midpoints refine the existing joint polyline; they are not additional closure
   predictions and do not change the seventeen projector requests or branch.
   Each interval normalizes its two complete joint endpoints once before the
   per-collider motion-bound sums. Geometry radii and ancestor-length scalars
   are reused only within that parent interval and its refinements. Obstacle
   motion padding is evaluated on first actual use in the same local proof;
   permitted unused pairs do not evaluate it. Every child still subtracts the
   full scheduled-duration padding. These are local arithmetic results, not
   cached collision or admission results, and are rebuilt for the next parent
   interval and capture. The three paths, all seventeen requests per path,
   fraction-zero projection, branch continuation, contact floors and shared
   refinement budget are unchanged. This does not establish a speed improvement.
   The declared grasp
   may retain handle contact within the absolute model alignment budget during
   opening; all other pairs require `safe_distance`. Release completion still
   requires full-tool handle clearance. These are model-path certificates, not
   native continuous collision detection or a contact/servo guarantee.
   For a disjoint external jaw group, this door Motion can preserve the literal
   previous applied reference as the next opening command's first frame. Continuity
   begins only after this Motion's own complete release ACK, with the same
   Run/generation/session/entity/plan and exact jaw axes; an earlier grasp ACK is
   insufficient. Each new opening independently proves raw-to-end, raw-to-ACK and
   ACK-to-end paths from the same fresh closure anchors and contact floors. The
   last path continues the projected raw-to-ACK branch. All three share the
   original refinement budget and full-duration moving-obstacle padding. Both
   raw-to-end and ACK-to-end retain the original one-sixteenth-tolerance cap and
   opening direction. Before these proofs, the private opening flow intersects
   both caps with the original request and authored goal. It can shorten the
   candidate, then proves that selected endpoint from the original raw anchors;
   it never moves either limit outward. If no forward endpoint satisfies both
   caps, the entire group returns the original captured-stop targets, without a
   continuity receipt or synthetic progress, planning credit or clock renewal.
   This budget stop must submit a fresh complete captured hold, even if an older
   pause hold was already acknowledged. Its private result only vetoes retaining
   that older reference after the Host verifies every target is the same capture's
   complete finite raw jaw value. Only a new complete actual ACK replaces the
   applied reference. Proven zero application leaves it unchanged; partial or
   unknown application fails. Ordinary reusable pause holds keep their existing
   retention behavior.
   A selected increment classified as a hold by the existing `1e-12` SI Host
   comparison likewise returns those actual-stop targets; that comparison is
   unchanged.
   Invalid ACK layouts, nonfinite values or scalar limits still reject before
   this intersection; a stop cannot conceal invalid authority. A selected end
   equal to the previous ACK may preserve tracking but proves no new target
   displacement. Later real measured progress retains its original accounting.
   The complete actual group must
   match the declared opening axes. All-hold or mixed opening/hold results retain
   the original captured-start stop behavior. A stale retry needs a new proof;
   partial or unknown application cannot establish continuity. This changes the
   authored start reference, not measured progress, clocks, clearance or the
   servo guarantee. Generic physical motions retain their measured first frame.
   Empty opening targets establish an explicit physical hold. Each newly submitted
   hold binds every unrequested jaw axis to its own fresh captured position,
   rebound on stale retries; failed submissions never become retained holds.
   Serial unloading and waiting for door quietness are normalized to a paused
   aperture request, even when policy diagnostics contain nonempty actual-hold
   targets. When the external jaw axes are disjoint from the body transport's
   controlled joint IDs, a successfully applied all-axis pause hold
   retains that reference on subsequent paused steps instead of repeatedly
   recapturing and rewriting it under load. A successful new opening submission
   invalidates the pause marker; the next pause establishes another fresh hold.
   Primary clearance can retain that already applied pause hold. Overlapping body
   transport and jaw axes retain fresh-hold behavior; disjoint resources are not
   assumed. Every control tick still checks raw jaw/passive geometry. This never
   reuses an unadmitted opening reference or grants additional aperture.
   Short serial opening commands use
   `all_frames_applied`, then recapture instead of waiting for full jaw convergence.
   This phase uses the same short feedback window. Each increment also checks
   cumulative angle drift against the certified door-angle clearance. While
   renewing quiet evidence, release commands hold the measured jaw aperture;
   exceeding that clearance rejects further opening even if the door has stopped.
   For jaws actuated through the QP, the integrated command is clamped between the
   current measured aperture and the single admitted increment. A blocked jaw
   therefore cannot accumulate multiple opening steps in its drive reference.
   A zero release pose correction preserves the existing holding reference. It
   does not recapture the current hand pose and accumulate tracking drift into the
   next target; a nonzero admitted correction establishes the adjusted reference.
   The selected full-robot feasible exit is retained while the actual partial
   aperture still clears its corridor and future parking arc. A shorter geometric
   alternative can replace it only after a new full-robot feasibility check.
   Failed numerical exit searches are remembered against the complete raw
   measured configuration, root, targets and captured obstacle geometry/motion.
   Changes beyond one quarter of the existing alignment tolerances renew the
   search, measured from that failure rather than the previous observation.
   Every capture still checks the retained exit's current corridor and parking
   arc before consulting this rejection cache. A hit only skips repeated
   numerical work, allowing a newly captured, separately admitted jaw increment;
   it never certifies a path or extends the progress deadline.
   A release-stage planning capture discarded by the host before any new command
   does not consume the jaw-progress deadline on the next fresh capture. This
   credit applies once per measured jaw-progress state; repeated searches without
   progress still exhaust `max(5, 100*dt)` seconds. Freshness, cumulative door
   drift, carrier and quiet-window checks remain unchanged.
   Each fresh capture accounts actual jaw progress toward the opening limit
   before the no-progress deadline and exit search; targets, passive motion,
   reverse motion and subthreshold noise cannot restart that deadline.
   If the carrier-held numerical alternatives fail, a bounded whole-body branch
   may use only explicitly authored free joints. It follows one measured warm
   branch through the public Kinematics multi-frame Cartesian path, retaining
   inactive joints and configured locks. The waiting helper's complete pose is
   checked at each joint sample against the existing alignment tolerances; both
   tools retain the full safe-distance scene and self-collision margin. Withdrawal
   and the subsequent ordered entry route, including their timed paths, must both
   pass before this branch is selected. A fresh withdrawal capture repeats that
   complete admission before releasing the carrier hold. A rejected prefix never
   changes the carrier hold or becomes an executable path.
   Release searches at most four carrier-held QP alternatives and then at most
   four numerical whole-body exit attempts, each with at most four entry continuations. Each Cartesian
   plan shares 600 retained waypoints across its ordered goals. Fresh withdrawal
   admission regenerates exits from the currently measured tool orientation;
   an earlier fixed-orientation corridor cannot be reused after servo rotation.
   Generated whole-body exits consider the original first four proposals before
   nearer-parking alternatives. A complete exit rejected by public Cartesian IK
   may append a nearer endpoint along the same measured ray, preserving the hand
   orientation, raw warm start and held coordinates. Only after considering the
   original queue can these points use the remaining numerical exit budget;
   original and nearer attempts together remain capped at four. Nearer-point
   geometry is checked only while numerical attempts remain. Per rejected
   ray, at most eight complete future-door-sweep checks include the original
   endpoint and fractions `0.5`, `0.75`, ... approaching it. Only the first nearer
   point certified at `safe_distance + alignment_tolerance_m` (4 mm in the Demo)
   is queued. The complete tool corridor at `safe_distance` (2 mm in the Demo),
   joint limits, full-robot scene/self checks, holds, original world waiting pose,
   and complete untimed and timed withdrawal/entry admission remain required.
   Explicitly supplied exit sets retain their previous behavior. Fresh withdrawal
   repeats the same search and complete admission against the new measured state.
   This bounded fallback does not establish a globally shortest path, a speed
   improvement or native handoff acceptance.
   During physical ordinary `release`, before primary clearance and outside
   unloading or reserve preparation, the old certificate's full angle budget
   must still pass first. Actual jaw progress and its original stall deadline are
   then observed. When accumulated drift uses at least half that budget, or
   drift plus the original short-window velocity prediction would exceed it,
   another quiet, stationary capture can run the same complete held-grasp
   withdrawal/entry preflight used before release. The half-budget threshold is
   earlier planning scheduling, not a larger tolerance. Only full success
   replaces the compound paths and certified angle together; rejection or an
   exception restores the preceding proof group and fails. This preflight
   retains its original planning contact permissions and does not admit a jaw
   opening. It returns a planning-only hold, which the Host discards before QP,
   body or jaw submission and follows with a new capture. Stationarity evidence
   is invalidated even if the new horizon is shorter; fresh observations must
   rebuild the original release window. World holds, carrier targets,
   `release.start`, measured-jaw progress and mechanical deadlines do not restart.
   Existing confirmed planning credit remains once per actual progress marker.
   The release-stage C1 quiet gate, next physical jaw opening and start of local
   unloading add accumulated certificate drift to the original short-window
   velocity prediction. They cannot each spend the full budget independently;
   other stages retain their previous predicates. A budget-only C1 failure uses
   the existing frozen-candidate quiet defer, after all other guards; the jaw
   callback holds its measured aperture and never runs expensive planning.
   A small finite measured limit excursion during ordinary physical release
   can instead retain its already applied inward body reference and observe the
   next committed tick. This is a command-free observation, not another QP
   correction or a certificate. Its separate current-capture receipt binds the
   complete owned body ACK, policy, timestamp, root and previous command. Every
   violating coordinate must be an owned active scalar, outside captured holds,
   carriers and jaws, within the original measured-start alignment envelope;
   its true applied reference must satisfy the unchanged strict model bounds
   and point inward. The original raw-to-ACK nominal, absolute and compensated-drive
   geometry checks, world holds, contact floor and tracking limits all run.
   The old hard cumulative angle limit and mechanical progress deadline still
   apply. Each fresh tick repeats these checks; no body or jaw command, planning
   attempt, readiness sample, anchor or deadline credit comes from the wait.
   Once the measured model input is legal, the original complete preflight can
   run. This does not require zero measured velocity, predict moving-obstacle
   safety between captures, or guarantee physical recovery before the deadline.
   Active unloading/reserve substates do not renew their fixed goals or angle
   certificates through this ordinary-release path. An already exceeded old
   certificate still fails. `release_certificate_renewed`, the published
   `entry_certified_angle_rad` and `release_compound_capture_time_s` identify a
   newly checked planning proof, not an applied jaw command or native success.
   A clear measured partial aperture and a freshly admitted complete withdrawal/
   entry path do not yet establish that the previous position-drive reference is
   clear. If that synchronized issued reference still requires the original grasp
   permission to pass the full-tool safety margin, the policy stays in `release`
   and unloads its retained grasp preload. Only this existing biased drive may
   retain the original grasp permission; the raw-to-new-small-nominal-step path
   removes it and checks both complete tools at `safe_distance`, with the helper's
   original world waiting pose. Absolute drive paths still require that same
   margin for other scene pairs and self-collision; their waiting-hand setpoint
   increments use the servo-equivalent holding budget described below.
   Before starting fixed-goal unloading, measured partial clearance at
   `safe_distance` and an unclear issued drive enter a persistent reserve stage.
   It keeps the original world hand hold, carrier and waiting pose while requesting
   closed-linkage jaw steps capped at one sixteenth of the model tolerance
   (0.125 mm in the Demo). The complete measured pull tool must reach
   `safe_distance + alignment_tolerance_m` from the handle and other applicable
   scene pairs (4 mm in the Demo), unless the issued drive becomes ready first.
   This adds no 4 mm requirement to an already ready drive's original withdrawal
   branch. Quiet pauses keep the stage pending; no future withdrawal/entry IK
   repeats during this preparation. C0/C1 body nominal paths and C2 opening
   admission retain the original full-robot checks and strict `safe_distance`
   clearance without grasp exemption; only the existing biased drive keeps its
   original permitted contact. The original world targets, certificate angle and
   measured-jaw progress deadline do not reset. Clearance below `safe_distance`
   fails, and blocked opening or an exhausted authored jaw range cannot bypass
   the deadline. On readiness, a fresh complete compound and measured corridor
   must pass before withdrawal; the locally certified proposal below is the only
   unloading preparation exception. This is a preparation reserve, not
   a guarantee of physical tracking or native handoff success.
   A host-confirmed direction proposal in whole-body `release` can instead start local
   unloading when a fresh quiet capture has at least 4 mm complete raw reserve but the
   issued reference is not yet ready at 6 mm. Before committing a fixed raw-wrist world
   goal of at most 4 mm, the policy checks the original quiet/door angle budget, carrier
   and waiting hold, complete raw-to-legal scene/self/limit and both-tool 2 mm checks,
   and the exact short tool corridor. This local proof needs no future entry IK. It
   does not clear the pulling hand, free the carrier, reset a clock, execute the old
   path or add planning credit. At the fixed goal, the original strictly checked
   0.125 mm jaw steps may continue to issued readiness; actual withdrawal still requires
   a fresh complete compound, fresh raw corridor, recapture and pending withdrawal
   replan. Local certification does not guarantee physical progress or later feasibility.

   Unloading initially preserves the jaw aperture and carrier hold. Its
   world anchor is established once from the raw wrist along the admitted exit
   direction, at `min(exit_length, safe_distance + alignment_tolerance_m)`
   (at most 4 mm in the Demo). It is not reset to later wrist measurements, and
   ordinary unloading captures do not rerun the complete compound search.
   Each unloading capture checks only the remaining translation from its actual
   raw wrist to that fixed world anchor, expressed in the current model frame.
   The complete exit vector is retained separately. A long exit ray exhausting
   its distance budget does not establish a collision on the short unloading
   segment; that segment must still pass its own clearance check. Short-segment
   success never certifies the complete withdrawal/entry path or releases the
   carrier hold.
   A failed unloading corridor records that capture's measured gaps before
   rejection; a failed corridor certificate alone does not establish penetration.
   A separate `max(5, 100*dt)` no-progress interval starts on the first fresh
   command-bearing unloading capture. While approaching the fixed anchor, only
   sufficient measured wrist translation renews it. At the original pose precision,
   a raw-clear hand whose issued reference has not reached its readiness clearance may
   set `release_clearance_opening` and request another bounded jaw increment.
   The carrier, original waiting hand and fixed unload target remain held. Fresh
   C1/C2 admission repeats the arrival, full-tool clearance, door quietness and
   original deadline gates. Closed-linkage prediction then preserves the full
   `safe_distance` to the handle, including declared contact fingers, across all
   opening intervals. The original opening direction and limit remain; this
   clearance substage caps the physical increment at one sixteenth of the joint's
   model tolerance (0.125 mm here), as does ordinary serial physical opening.
   Meaningful measured opening exceeds one quarter of that physical cap
   (31.25 micrometres here). Ordinary release and this substage use the same
   cap for progress accounting; nominal opening proposals remain unchanged.
   After this substage begins, only sufficient measured forward jaw motion renews
   the same deadline; a clear local prefix, requested target or successful SDK
   result does not. Rejected opening converted to a successful actual hold records
   that applied hold. Subsequent rejected nonempty requests retain it only while
   the disjoint jaw's full acknowledged reference and run/generation/session
   identity still match; no new physical frames or ACK are recorded. A successful
   opening invalidates that hold. `mission.revolute_door.release.checked` reports
   fresh admission and identifies a retained reference separately from a request.
   Loss of door quietness requests the
   current pose without planning or transitioning. Loss of measured clearance or
   excessive door/carrier drift rejects execution. Raw/model and raw/issued paths
   retain the full `safe_distance` checks. Before `release_drive_ready`, every
   pull-tool collider at the issued endpoint additionally needs
   `safe_distance + 2 * alignment_tolerance_m` to the handle for the whole-body
   strategy while still in `release` (6 mm here), or
   `safe_distance + alignment_tolerance_m` for carrier-held release (4 mm here),
   including declared contact fingers. This initial endpoint buffer does not
   establish physical or exit feasibility. The raw reserve, fixed unloading goal
   and new withdrawal commands retain their 4 mm rules; the 2 mm path guards,
   0.125 mm jaw cap and original clock are unchanged. Physical jaw admission uses this same issued endpoint
   check: a passing 2 mm path with insufficient preparation reserve continues
   checked opening instead of reporting an already clear drive. This preparation reserve leaves room for later
   inactive-coordinate changes; fresh transfer checks still require 2 mm and can
   reject subsequent drift. Once raw geometry and issued readiness are clear,
   another fresh complete withdrawal/entry admission
   is required before `withdraw`. That admission retains the door's rotation
   direction; measured jaw progress uses each jaw's separate opening direction.
   Each serial QP step constructs its nominal reference once before freezing it.
   Scalar limit overshoot may project exactly to the original bound only within
   `32 * float32_eps * max(1, abs(bound))`; larger prediction errors reject.
   Continuous-joint representations, raw measurements and physical drive
   references remain distinct. Unloading and fresh command validation use the
   same frozen legal nominal reference, with the original complete geometry gates.
   A rejected geometric or numerical preflight publishes its own captured input through
   `mission.revolute_door.preflight` with `next: failed` before the original error
   escapes. The diagnostic snapshot retains raw and numerical joint maps, the
   issued reference, world mapping, original waiting target and obstacle poses.
   It identifies this capture separately from
   earlier jaw admissions. Failure submits no command and starts no retry.
   Serial policy failures such as release stalls retain the same captured
   evidence; `serial_policy_failed` identifies them and `preflight_failed`
   distinguishes a rejected planning attempt from a policy gate failure.
   Feedback-command rejections (`serial_feedback_failed`) likewise publish this capture's
   complete raw and numerical coordinates, issued/nominal/previous references and actual
   `feedback_guard_attempts` candidate/reason/`returned` records (at most the existing ten
   checks, passing only with `returned: true` and `reason: null`);
   `feedback_final_guard_candidate_model_positions` is `null` if the guard was not reached.
   Publication retains the original fatal error and changes no behavior, threshold or
   budget; missing snapshots in earlier recordings are not filled in.
   When the original measured transfer-hold guard rejects, `measured_transfer_hold_failure`
   records its first failure from that C0 capture's raw FK: frame and simulation time,
   model/world target and actual poses under the same current world mapping, position/rotation
   residuals, finite flags and the unchanged limits. A nonfinite residual is `null` with its
   finite flag false. The record is consumed only at the same timestamp and cleared between
   new checks; missing actual measurements are not replaced by nominal, previous-command or
   older captured poses. These are captured simulation diagnostics, not hardware-test or
   reconstructed historical failure evidence.

   Feedback-command failure publication declares `feedback_guard_attempts_encoding: model-q-v1`: each actual
   guard retains its complete `candidate_model_q`, `reason` and `returned`, omitting only the
   duplicate derived scalar map. This checked robot-model configuration is not an issued
   physical scalar target. The main failed event retains this capture and its complete
   references, followed by `mission.revolute_door.preflight.context` events containing
   retained planning history. Join them through `preflight_context.context_id`, matching
   run/generation/capture/step/plan/tick identity and all context indices/counts.
   `failure_sim_time_s` labels the current failure; each context `value` retains the original
   planning fields and timestamps, not a new proof for that capture. Missing contexts or an
   earlier capture cannot fill a missing fatal snapshot. Every packet remains within the
   existing public 2048-node budget.

   A rejected worker result returns to the main task before publishing and
   rethrowing its original error, so publication precedes task service revocation.
   A search with no clear exit or entry route reports that current geometric
   failure even when it performs no numerical call.
   Diagnostics separate `raw_partial_release_clear`, `release_drive_ready` and
   `release_unloading` and `release_clearance_opening`; `release_path_clear` stays false while unloading is not
   ready. Internal state-only policy evaluation can check kinematics without a
   drive reference. Production execution always supplies its previous issued
   reference and rejects a missing one. These gates do not establish native
   release or task completion.
   The 2026-10-13 `native-release-unloading` trial failed after 178.45 s of wall
   time at 60.783333 simulated seconds. Inspected raw unloading states showed
   1.365089 mm wrist progress along the anchor direction, 30.5837 micrometres of
   jaw closing, unchanged recorded door angle and a waiting helper within its
   original pose limits. Terminal reconstructed handle clearance was 2.174504 mm.
   The old complete exit-ray check exhausted 128 intervals after sampling less
   than 19 mm of a reconstructed 397.375 mm ray; its most limiting sample was at
   18.637 mm and remained above 2 mm. That budget refusal is not measured native
   collision. The accepted runtime exit vector was not serialized, so this ray
   diagnosis uses the matching source candidate and logged anchor direction.
   Independent prefix audit rejected the recording for missing certified release
   and measured exit completion. At that stage, the short-remaining-segment correction
   had not established native release/exit or task success.
   The next `native-local-unloading` trial failed after 172.74 s of wall time at
   59.266667 simulated seconds. Progress sequence 55 requested unloading from
   the 58.966667 s observation, but its first body command was rejected as
   `arm authority rejected a stale sealed planning observation`. Its policy
   calculation took 0.243334 s of host wall time; this excludes the remaining
   solver, command guards and submission and is not simulation observation age.
   The authored control freshness limit remains 0.25 simulated seconds. The
   rejection was drained with no accepted or applied command. Because external
   jaw submission follows successful body submission, the new applied-once SDK
   pause hold had not yet executed in this trial. No certified withdrawal or
   measured exit completion was recorded; neither short-corridor feasibility
   nor `release_unloading: true` establishes applied motion or task success.
   Its first unloading progress had zero pose offset while door stillness was
   false. The accepted exit vector and fixed unloading goal were not recorded,
   so that history does not uniquely reconstruct the intended fixed-goal path;
   candidate-based short-corridor checks remain conditional model diagnostics.
   Terminal raw-state reconstruction reported 2.749701 mm handle clearance,
   21.438403 mm to other scene geometry and waiting-hand error of
   0.471296 mm / 0.00235633 rad. The recorded door angle matched the 22.233333 s
   anchor; the jaw had closed 19.644 micrometres. Of four proposed 4 mm local
   anchors, candidates 1/2/3 passed the geometric corridor check and 0 failed,
   without identifying the live target or proving a joint path. The independent
   prefix audit failed for missing certified release and measured exit completion;
   Mission also remained incomplete.
5. On a fresh capture that confirms whole-tool and production drive clearance
   after the complete release-stage admission, the primary handle-contact
   exemption is removed, the measured aperture and primary pose are saved, and
   `withdraw` starts by holding both tools at their safe waiting poses. Held-door
   stillness evidence is discarded even if the remaining travel horizon shrinks.
   A separately actuated jaw receives an explicit physical hold at its measured
   aperture, replacing the last incremental opening target. No withdrawal preflight
   runs on this clearance transition: only the next fresh capture plans withdrawal
   against the actual opened-tool geometry, followed by another fresh observation.
   Retreat is admitted only after the released door passes a new quiet window with
   velocity projected over the full unsupported travel horizon. Before retreat
   starts, failure to settle within `max(5, 100*dt)` seconds rejects the motion.
   Cumulative angle drift is checked against the existing certificate before
   following or replanning a path; a new path cannot erase excessive prior drift.
   Excessive speed or exhausted remaining certificate room still rejects execution.
   Withdrawal distance follows measured handle/tool extents and clearance margins rather than
   a fixed 15 cm stroke. Withdrawal completes only after a later capture follows
   the final full-robot reference within the tracking budget.
   Before declaring completion, the complete measured pulling tool must also
   clear the remaining door arc. Every later capture in `enter`, `contact`,
   `push` and `finish` repeats this parking check with the actual passive finger
   coordinates and all captured fixed door descendants. No grasp exemption or
   nominal endpoint can replace measured parking evidence.
   Certified whole-body withdrawal adds an internal terminal parking handshake within
   `withdraw`. Reaching the final nominal sample keeps the same path, final reference,
   feedback tracker and genuine applied active-axis reference; it does not clear waypoints
   or declare retreat complete. The raw scene/self and both-tool 2 mm checks, remaining
   future-door arc, original quiet/right-waiting conditions and tracking bound still apply.
   The first parking capture freezes both wrist world targets once using FK of its already
   checked final nominal configuration and that capture's current world mapping. The left
   parking goal comes from this FK, not the geometric waypoint; the original endpoint gate
   (`score <= 1`) remains required, without reanchoring. Both raw wrists must converge to
   these fixed nominal world targets within one quarter of the alignment budget
   (0.5 mm / 0.0025 rad here). The genuine issued drive still retains its original tracking,
   limit, hold and three 2 mm path checks; only inactive geometry uses fresh measurements,
   and a missing issued reference rejects. At least three distinct normal C0
   observations spanning `max(0.2, 2 * dt)` must also keep both raw wrists within that quarter
   budget of the window's first poses. C1 revalidation uses detached goal/anchor/world-reference/window
   snapshots and does not observe, count samples or advance path, policy or feedback history.
   Window resets and repeated final feedback do not renew the original progress deadline
   or add planning credit. Only readiness sets one raw left-wrist world anchor, then requires
   fresh complete entry planning and recapture. This handshake does not guarantee later
   physical tracking, coupling or full-chain success; all fresh guards continue to apply.

   The whole-body branch may select `withdrawal_strategy: whole_body` earlier;
   `wholebody_withdrawal_certified: true` requires the fresh complete withdrawal
   admission. The strategy string alone never releases the carrier hold.
   In that certified whole-body `withdraw` or `enter`, a C0 capture may pause
   advancement when the original door-quiet condition or window is not met,
   provided measured speed over the original short window fits the certificate's
   remaining angular room. Raw and last-applied drive geometry, holds, applicable
   parking and tracking retain their original checks.
   For validation, only coordinates not driven by this whole-body motion use current
   admitted measurements; controlled axes retain their applied reference and the raw
   measured start remains checked. This state-only pause sends
   no new body or jaw frame; the servo may still move toward its last applied
   target. It advances no nominal sample or feedback history and renews no phase
   or tracking deadline or certificate. Resume requires the original full-horizon
   quiet condition and complete quiet window. Frozen C1 candidates retain their
   strict refusal rules. Public observation notifications wake a committed
   `scene.query` tick/time check; no sleep or replacement hold is used. Native
   acceptance of this behavior remains unproven.
   Final feedback admission separates the physical world hold from the loaded
   position-drive reference. Raw actual FK and every raw-to-nominal sample still
   use the original physical holding pose and its existing alignment budget
   (2 mm / 0.01 rad in the Demo). The raw-to-absolute-command segment retains all
   robot limits, scene/self checks, strict clearance for both tools (2 mm in the
   Demo) and applicable future-parking checks. The additional previous-issued-command to
   candidate-command segment uses the servo-equivalent holding target
   `FK(previous) * FK(actual).inverse() * original_physical_hold`, expressed in
   the same coordinate frame, with that same pose budget. This is a setpoint
   increment check recomputed at each fresh capture; it does not predict the
   physical servo response. Existing drive preload is preserved. The original
   world holding target remains fixed, with no additional measured-drift allowance.
   Strict Cartesian scene checks use freshly transformed complete robot and
   obstacle AABBs, expanding the robot boxes by the full `safe_distance` (2 mm in
   the Demo), to exclude only provably distant obstacles before narrow-phase
   geometry distance calls.
   Local shape bounds may be cached; robot/obstacle world placements and selected obstacle
   lists are recomputed at each raw-FK sample. The ordinary validator's possibly
   smaller effective margin is not reused for the strict check. Full geometry,
   contact permissions, the sample budget and strict self-collision checks remain
   unchanged in meaning. Scene and strict self pairs also use batched finite
   world-AABB distance lower bounds. A pair is skipped only when its finite lower
   bound exceeds the full safety distance plus a coordinate-scaled 64-machine-
   epsilon roundoff guard. Unbounded shapes or absent bounds keep their narrow-
   phase check; a nonfinite distance lower bound never skips it. Invalid poses or
   malformed/nonfinite local bounds fail explicitly. Overlapping/boundary boxes, original pair order,
   first-failure semantics and sample budgets retain their existing behavior.
   Local bounds are frozen for one checked path; current world poses are always
   recomputed. For the recorded `native-servo-budget` 110.0 s raw state, the first
   obstacle-window comparison recorded 1508→1032 distance calls and 60.93→46.21 ms.
   A separate batched pair-filter comparison recorded 1032→48 calls and
   46.574→37.592 ms, with the same successful one-sample result and restored FK.
   These are single profiled CPU model checks against 21 refrigerator obstacles,
   excluding room/floor inventory and running no IK/QP/GPU planning. They establish
   neither a full-trajectory speedup nor resolution of admission freshness failures
   or native execution performance.
   The following `native-strict-aabb` trial failed after 379.395 s of wall time at
   153.433333 simulated seconds with
   `serial handoff entry invalidated after withdrawal: cartesian_cartesian_start_limits`.
   Physical withdrawal reached reference 162/162; its last published capture
   reported 0.134896 mm tool-target error, 0.189868 mm whole-geometry tracking
   error and 172.79 mm pulling-finger clearance from the handle. The next capture
   recognized arrival but rejected the entry start before publishing that stage
   transition or submitting entry. Thus the last published retreat-complete flag
   remained false. Independent prefix audit remained `passed: false` for missing
   the measured-exit-completion marker, despite the attained final reference.
   There was no native entry or task completion. The sole active-axis violation
   was raw `idx01_body_joint1` at 0.000100949451735 rad, 0.949452 microradians
   beyond the common Pin/Kinematics upper bound of 0.0001 rad. This measured
   physical tracking excursion does not establish float32 encoding as its cause.
   Whole-body entry after withdrawal now retains the raw observation and validates
   a separate model recovery segment. IK uses the legal `model_positions` already
   produced by `DoorExecution`; active scalar changes must equal the raw limit
   projection within its existing `32 * EPS32 * max(1, abs(projected_limit))`
   numerical budget. Existing inactive-passive alignment admission is unchanged.
   The complete raw-to-legal segment checks full-robot scene/self geometry, both
   tools' strict safety distance, the original parked/waiting world holds, future
   parking, held coordinates and bounded measured-start limits before retaining
   the legal timed start. This validates a model recovery segment; it does not
   establish execution of an additional independent physical recovery action.
   The budget and Kinematics' strict start-limit contract remain unchanged; no
   new IK seed or protected-layer modification is used. Native recovery, entry
   and task success remain unproven.
6. `enter` requires another stationary-door check and a newly planned route from
   the actual withdrawn configuration. Planning first tries the original ordered
   geometric endpoints. If numerical planning succeeds but parking admission fails, a fallback
   continues each SE3 segment through helper targets separated by at most 0.05 m
   and 0.05 rad, using the short relative rotation and retaining every original
   endpoint. A numerical rejection moves to the next candidate without refinement.
   Empty/nonfinite targets or more than 600 continuation targets reject
   that fallback. Each plan shares one total 600-step QP budget across its goals;
   subdivision does not reset the budget or solver between targets. Original and
   fallback attempts both count toward the bounded planning-run search budget.
   The released-hand pose task remains active at every target, and both the
   integrated and timed joint samples still require future-door-sweep parking
   admission. Fallback subdivision can increase planning and transfer time; short targets
   alone do not establish safe parking or physical tracking.
   If the new plan predicts a longer travel
   horizon, both hands retain their waiting pose targets while a fresh quiet window
   is observed. A later capture-interval increase during entry similarly pauses
   progress and targets the helper's current world pose until the new window passes.
   Resetting that window does not itself mean the door moved. Excessive measured
   angle drift or speed outside the bounded C0 pause admission still rejects entry.
   The checked joint path includes both hands and their shared carrier.
   If the released door moves beyond the
   admitted precision, or no current route can be admitted, execution fails.
   For the selected whole-body branch, fresh entry planning uses the same bounded
   Cartesian continuation and checks the parked hand's complete pose and remaining
   door sweep at every sample. Fresh observations and feedback-corrected commands
   retain the same parked-pose alignment budget.
7. `contact` approaches the visible inside region with a measured finger-surface
   task. Either declared finger may establish contact; the annotation is not a
   mandatory contact point. The selected witness must come from an inside-admitted
   frame, including the same capture that finishes `enter` and first enters
   `contact`; a closer inadmissible witness cannot win the selection. If no frame
   is admitted in `contact`, `push` or `finish`, execution is rejected. Only admitted frames
   gain permission against the designated panel. Palm/wrist avoidance remains
   active. Only actual inside contact within model precision starts `push`.
8. `push` advances around the measured hinge. `contact`, `push` and `finish` use
   the short feedback window, not the previous unsupported travel duration.
   Entering `finish` discards prior stillness evidence and requires a fresh window
   at the measured target angle, together with post-transfer push progress and
   inside contact. Both `push` and `finish` reject measured overshoot in the
   requested direction beyond the angle tolerance immediately, including a jump
   past the target before `finish` was entered; it is never counted as completion.

The unsupported horizon uses the timed transfer-reference and release
command counts multiplied by the largest observed execution-cycle interval,
never below solver `dt`. Full-range release requests are counted at the serial
physical-admission cap of one sixteenth of model tolerance. This estimates the
horizon without guaranteeing actual execution duration. The interval immediately after a geometric or numerical
preflight is excluded from this cadence estimate, whether the candidate was
accepted or rejected: it contains planning work without a physical command.
Only that interval is excluded; a slower subsequent execution cycle still
lengthens the horizon and invalidates the old quiet window. Timestamp freshness,
measured door drift and phase deadlines continue to use actual observations.

Before timing, successful Cartesian paths may replace redundant joint knots
with newly checked joint chords. Every authored frame-goal endpoint and the
original start/end remain. At most sixteen replacement attempts share the
collision-sample limit for extra candidates; the original and final whole-path
checks each retain their existing per-check limit. Rejected or untested subpaths retain their
original knots. Complete scene/self geometry, strict tools, held coordinates,
steady frame poses and future-parking guards use their original sampling and
margins. Continuous-joint winding and ambiguous pi branches are preserved.
The entire replacement path and its later timed samples are checked again.
This changes only successfully solved paths; it cannot repair an IK rejection.

The physical host also enables private pulling-drive preparation in `settle`.
Before the first release request it freezes the aperture and preserves the
original wrist world hold, helper waiting target, carrier references and grasp
permissions. The complete legal QP increment is requested from the verified
applied pulling-branch reference. Finite scalar axes project only this increment
onto their remaining position margin before the existing common velocity/tracking
scaling. A saturated axis preserves its applied value without forcing the other
axes' increments to zero. No previous drive endpoint is clipped into legality;
it must still pass the original complete guards. Continuous joints retain their
short-arc rule. A zero QP increment preserves any existing
load-bearing drive offset; preparation does not retract that offset while the
grasp remains held. Joint velocity/tracking limits and the full-robot 2 mm
command increment remain required. Every candidate
retains full raw-to-nominal world holds, previous-drive-to-candidate servo holding
and raw-to-candidate scene/self/limit checks; rejected proposals use only bounded
refinement. Load-bearing servo bias remains diagnostic. In physical `settle`, a
verified applied-reference scope for this capture enables a stronger geometric
observation window. It uses at least three distinct normal C0 captures spanning
`max(0.2, 2 * dt)`: raw and verified
applied-reference poses of both wrists, and all pulling-tool collider corners in
both references, must stay within the quarter alignment budget (0.5 mm / 0.0025 rad
in this Demo) of the window's fixed first world values. The complete captured
moving-door geometry has the same world pose and corner budgets; membership,
local bounds, world hinge and axis must remain equivalent. The complete observed
door-angle range, not just its displacement from the first angle, must fit one
quarter of the smallest full-panel angular room observed in that window.
Historical samples need not each satisfy the instantaneous velocity quiet test.
Only a fresh capture satisfying that unchanged quiet test and all original
admissions may derive held stationary/readiness from the qualified window.
Its stationary time and angle use the same fixed first observation. This private
held-phase predicate replaces the former consecutive-quiet-then-world-window
sequence; it does not change the general stationary test, released phases or C1.
Confirmed discarded planning captures restore only the earlier window and its
previously acquired permission, which current nonquietness can only remove;
the discarded sample cannot upgrade readiness. Switching authority modes,
unsafe observations or limit recovery invalidate incompatible window permissions.
Unbound state-only callers retain their original observation behavior. It does
not reset the drive to raw measurements, reanchor a world target, renew the
original settle deadline or certify removal of contact force. State-only callers
retain the default controller unless the physical owner explicitly enables this
private preparation. Settle/release quietness, fresh command revalidation and jaw
admission share the complete panel-corner radius for their angle budget. Full
native-chain validation is still required.
The first body candidate when `settle` becomes `release` continues this correction
and requires its wrist and complete pulling-tool increment from the previously
applied reference to fit the quarter budget. Retained-command revalidation freezes this transition flag and
repeats the same checks without advancing readiness or a progress clock. Later
ordinary release keeps its existing controller; candidate geometry does not
establish actual readiness.

After a successful complete preflight, physical `settle` may wait without a new
body command while the original quietness and stability window are not yet
ready. This requires a still-current transfer certificate, every original
grasp-drive admission in the fresh capture, and the physical owner's verified
applied reference bound to this capture; limit-recovery captures cannot use it.
The pause preserves that applied load-bearing setpoint and the original world
anchors, aperture, numerical history and progress deadline. It performs no QP
step, SDK submission or acknowledgement. Fresh captures continue the geometric
window described above and the unchanged current quietness check, including the first
quiet captures before that window is complete. An already-authorized planning
interval is credited only once; waiting cannot manufacture planning credit or
ready samples. Failed world, limit, contact or collision guards still reject.
`grasp_drive_held_quiet_waiting` and the timestamped readiness/window/bias fields
describe these current observations, not a new command ACK or force measurement.

In physical `settle` preparation, a small scalar model-state limit excursion
can request the normal QP recovery path before readiness is observed. This
requires a strictly legal genuinely applied previous reference, and every
out-of-limit model coordinate must be an explicitly writable active axis inside
the existing measured-start alignment envelope. Carrier, configured/captured
holds, passive axes, nonfinite states and larger excursions do not use this
branch. It clears the readiness window and requests no jaw movement, release
transition, planning credit or deadline renewal. The QP's legal nominal and
candidate still require all original raw-to-nominal, previous-drive-to-candidate
and raw-to-candidate world/contact/scene/self/limit checks, speed/tracking bounds,
the 2 mm geometry cap and bounded refinement. Recovery itself supplies no ready
sample; only later normal fresh C0 captures passing the original numerical and
physical checks can rebuild the window. The existing bounded float32 numerical
projection rule is unchanged.

Before physical `pull` captures a new dynamic shared-carrier hold, each of its
finite scalar numerical coordinates must satisfy the original strict model-limit
guard. A small excursion on a writable active axis inside the existing alignment
envelope leaves the controller in ordinary `pull` QP recovery instead. No route
attempt, angle-cache update, hold, readiness or planning credit is created by that
deferral. It preserves the original angle gate: if that trigger was pending, the
next fresh legal capture can retry at the same door angle. It does not force a new
search when an earlier route attempt already consumed that trigger. Raw
measurements and numerical roundoff admission remain unchanged. Larger, passive,
nonfinite or unwritable excursions remain rejected. Configured/captured holds are
excluded from new dynamic carrier captures, and an already locked illegal carrier
does not gain recovery permission. All ordinary command guards and the original
physical-progress deadline still apply.

A new physical carrier hold also requires the current capture's complete,
previously applied body reference. The Host compares the literal SDK ledger with
the existing drive in the fixed Motion chart before admitting it. An initial
missing or unmatched ledger permits ordinary pulling but cannot create a carrier
hold or consume a route attempt. Once established, its Run, generation, session,
entity, plan and owned axes remain mandatory. The dynamic carrier target retains
that applied drive, rather than replacing its load offset with the measured
coordinate. The original measured capture remains the separate carrier-drift
anchor; changing a drive target never enlarges its measured drift budget. Both
measured and applied carrier coordinates retain the original
strict model-limit checks; numerical QP holds still use current measured geometry.
Captured waist holds, existing carrier targets, world anchors, command guards and
deadlines are unchanged. The capture permission is revoked after the same C0 and
does not authorize a later capture or a grasp-ready pause.

The physical host privately binds the actual body target's owned joint IDs and
the resolved Motion-start holds before execution. On owned nonpassive scalar
axes outside the separate jaw transaction, these captured targets outrank later
carrier captures and remain fixed in proposed nominal, drive and window
geometry. Dynamic carrier capture excludes configured and resolved captured
holds, including `hold_current` omissions; shared-ancestor topology is retained.
Unowned head, jaw and passive geometry still follows the current capture. Raw
and start states are never rewritten. Planar conversion uses the existing
physical/model mapping; unsupported partial planar holds retain their explicit
rejection. Unknown canonicalization callbacks cannot reuse guard receipts.

Owned captured holds also apply to a separate numerical planning-start proposal.
The raw capture and its admitted numerical model remain unchanged. Before a
carrier-held exit rollout or a whole-body transfer rollout can use that proposal,
the complete raw-to-proposal segment must pass the existing measured-start
admission: joint limits, shrinking held-axis tracking allowance, complete
scene/self geometry, strict tool geometry and the applicable original world
holds. The held preflight retains both wrist world targets and its original
grasp permissions; released entry additionally retains its future-parking guard.
Only then does the original strict planner check the proposal, including its
unchanged `1e-6` held precision. Unowned geometry remains fresh. This is a checked
model-start construction, not an executed recovery or a new measurement, and
does not replace the later fresh raw/nominal/drive checks, 2 mm command bound,
parking quarter margin, body tracking budget, bounded refinement or deadlines.
Rejected admission cannot publish a path prefix or renew a progress clock.

Release-exit translation proposals and their tool-clearance checks share the
same captured legal model configuration. A numerical rollout may restore its
separately admitted owned-hold planning start; each following translation
candidate restores the original route basis before checking geometry. The raw
capture remains separate and still passes the complete measured-to-proposal
admission. This does not rewrite endpoint orientations or admit a rotating tool
route, increase the four-candidate budget, or change command history and deadlines.

By default, `TimedJointPath` parameterizes a successful complete nominal joint path with Mission's
existing Ruckig trajectory dependency. It uses admitted per-joint velocity limits
and the robot model's acceleration/jerk limits, and rests at retained polyline
corners. Unsupported coordinates, missing limits, paths exceeding 300 seconds or
4096 configurations, and incomplete rollout prefixes are rejected without
relaxing limits or truncating the route. Each fresh measured capture can advance
at most one reference, no sooner than solver `dt`; a delayed capture never skips
ahead to catch up with elapsed time. All robot collider AABB corners must follow
the current reference within twice the model position tolerance before advancing,
including torso, wrists and both fingers regardless of contact exemptions.
Excessive tracking error holds the current reference for at most `max(5, 100*dt)`
seconds before rejection. Held coordinates are projected to their current
measured values. Both the previous-reference-to-next-reference segment and the
measured-to-next-reference segment are rechecked against fresh scene geometry,
self-collision, joint limits and holds using the planner's bounded intermediate
samples. These checks preserve the live solver's state and restore measured FK.

Certified serial whole-body exit and entry select a private continuous-reference
parameterizer. The public `parameterize_polyline` and default `TimedJointPath`
retain their exact-polyline, stopped-corner behavior. The private path uses C2
quintic pieces with shared intermediate velocities and accelerations, and zero endpoint velocity
and acceleration. Same-direction intermediate coordinates can pass with nonzero
velocity; reversals and corners that require a complete stop retain it. Constant
held coordinates stay constant and continuous joints retain their unwrapped
branch. Bernstein control-point and derivative bounds admit joint position,
velocity, acceleration and jerk limits before uniform time-grid sampling.

This is a newly generated reference, not permission to skip old collision
samples. Every actual playback chord is checked again with the complete scene,
self-collision, strict tools, held coordinates, steady-frame quarter budget and
applicable future-parking guard. A rejected reference remains a rejected route;
timing never silently falls back to a different path. The conservative legacy
grid horizon remains a lower bound for quiet/future-motion certification.
Capture pacing, bounded command feedback, C0/C1 validation, unapplied-command
transactions and measured phase completion remain required. This change removes
unnecessary nominal stops; it does not queue the entire handoff or guarantee
20-second execution. Sampled position-linear commands and physical servo motion
do not inherit the reference curve's continuous acceleration/jerk guarantee.

The physical Host can enable bounded multi-frame reference windows for these
certified serial exit/entry paths. The optional `WholeBodyCommand.reference_window`
contains one true acknowledged start and future proposals on the legal physical
tick grid; its duration is at most `min(0.1, controller_dt)` seconds. Before any
proposal, a valid clock/rate without a legal evenly spaced window covering one
complete original reference period explicitly selects the existing single-point
mode. The Host first finds the original legal grid with at most 15 intervals,
then retains the largest divisor of its interval count that is at most two.
This selects two or three physical frames on that grid with the same complete
duration and endpoints; it only lowers the command rate. At `60Hz` and `.1s`,
the selected times are `0`, `.05` and `.1s`. Every adjacent-frame guard still
runs; fewer intervals can require smaller feedback proposals and more captures.
This bounds repeated frame-validation work without guaranteeing submission
freshness or faster completion. Shorter prefixes are rejected. The selection event reports the reason; enabled
window admission failures remain failures. Each window
uses one real feedback observation and stages its nominal cursor and feedback
history. Preview frames are never passed back as measured states or used to
complete a phase. Every frame and adjacent chord receives complete fresh C0/C1
admission, including the unchanged original full reference, fixed-world holds,
parked-tool quarter budgets, tracking bound, joint limits and collision guards.
The 2 mm command-step check applies to each adjacent physical frame, including
the true acknowledged start. A whole window can therefore move farther than
2 mm. Velocity bounds use physical frame intervals.

All active frame targets and authored times remain literal during C1 recapture;
fresh inactive coordinates are validation context only. Only genuine complete
application plus verified final active-axis drive references commits the staged
cursor and feedback history. Proven zero application discards that stage while
retaining real observations, fixed anchors and original deadlines. Partial or
unknown application fails the Motion and drains control; affected-axis references
without application proof are invalidated. An ACK from another or an already
committed window cannot advance this state. The old `reference_window=None` path
retains its single-point behavior. Windows reduce submission round trips but do
not establish gap-free window replacement, physical acceleration/jerk bounds or
20-second task completion.

Physical-frame freezing uses the Host's existing `1e-12` SI comparison budget
for coordinate conversion. C1 and zero-application recovery use the same budget
when comparing model values: a fixed planar map can change a model coordinate
by one ULP on a round trip. The Host canonicalizes the first physical frame to
the real acknowledged drive values before freezing the window; future physical
targets remain the original literals. All fresh geometry and holding checks
still apply to the converted model proposals.

`FeedbackJointTracker` turns that nominal reference into a position command. It
starts from the previous legal actuator command, preserving the existing load
offset instead of replacing it with measured joint positions. Each fresh capture
combines the reference increment's feedforward with bounded integral position
feedback. It uses solver `dt`, without catching up after a planning pause; joint
velocity, hard position and command-tracking bounds limit the correction. The
update uses one common step scale for all active joints, respecting the velocity
limit and bounding both the candidate's error from the captured measurement and
its increment from the previous issued command by the existing
`max_tracking_error_si` (0.05 in each joint's SI unit). This preserves that bound
throughout each local joint interval as its actual value converges toward the old
servo target. It does not cover overshoot or motion outside that interval; C1 retains its original strict
tracking bound and all fresh guards. Unapplied physical candidates remain frozen,
and the original nominal history and clearance checks are unchanged. A shortened
command retains its requested nominal target so later feedback can continue converging.
An already out-of-bound previous command still rejects execution. This does not
raise the tracking bound or change collision and hard-limit checks. The
whole-body tracking gate remains twice the model position tolerance (4 mm in the
Demo). Both previous-command-to-new-command and measured-to-new-command segments
receive full-body scene/self-collision, hold and joint-limit sample checks before
submission. In a certified whole-body withdrawal or entry with the carrier freed,
the task's full raw/nominal/previous-drive admission runs before feedback history
is committed. If the full increment is rejected, the previous command must first
pass that same admission. At most eight positive halvings then shorten the active
increment around that command, preserving its preload, current held coordinates
and the complete requested nominal reference. Each candidate repeats all checks;
an unsafe previous reference or exhausted budget rejects without committing
feedback history. This is position feedback, not force control or an independent
endpoint QP. On return to contact QP, the legal command preload is retained and
only QP velocity history is reset.

Before measured retreat completion, a production feedback command for certified whole-body
withdrawal adds an endpoint reserve when any active increment from the previous issued
command has a magnitude above `1e-12` SI. After the original three 2 mm path admissions pass, the
candidate's complete pulling-tool geometry, with current inactive hand coordinates, must
remain at least `safe_distance + alignment_tolerance_m` from the handle (4 mm here).
Zero increments retain the original full 2 mm checks, and an unsafe previous drive still
rejects. This withdrawal handle reserve does not apply to entry or completed parking;
the tracking bound, eight-halving budget, original holds, history and deadlines are
unchanged. This current
endpoint reserve does not guarantee future servo or passive motion, physical progress or
native success.

Certified whole-body entry advances its timed reference only when the raw parked
hand satisfies the fixed-world position/rotation quarter budget (0.5 mm /
0.0025 rad here) and every collider of that complete pull-tool subtree follows
its current nominal geometry within the position quarter budget. The moving
bodies retain the original whole-robot timed-path tracking budget
(`2 * alignment_tolerance_m`, 4 mm here); they do not inherit the parked tool's
additional quarter pacing constraint. Otherwise the same checked, non-null nominal reference
remains available for bounded feedback; neither motion nor score improvement renews
the original progress deadline, and entry cannot complete. The original measured
2 mm / 0.01 rad hard guards still apply. After the original three path admissions,
a nonzero active command also checks the servo-equivalent held-hand position and
rotation channels: a channel within its quarter must remain within it; a channel
outside its quarter but within the hard limit may not increase beyond the
scale-aware `64 * float64_eps` comparison allowance, and at least one outside
channel must decrease beyond that allowance. Zero increments retain all original
guards. C1 repeats this admission without advancing state; fixed world targets,
tracking bounds and the eight-halving budget remain unchanged. Other timed
transfers retain their default behavior. This conditional correction is not a
physical tracking guarantee.

Fresh retained-command revalidation keeps each command's prepared-angle bound.
The original static-door certificate also constrains `settle`, `release`,
`withdraw` and `enter`. It does not constrain intended door travel in `contact`,
`push` or `finish`; those phases still require fresh admitted inside geometry,
the prepared-angle bound and every original command guard. `push` and `finish`
also retain their overshoot rejection. Revalidation neither reanchors the transfer
certificate nor advances the policy.

A nonzero certified whole-body entry drive increment also has a complete-robot
endpoint cap, after the original three admissions and held-hand quarter check
pass. The previous genuinely issued active-axis reference and candidate use the
same fresh legal inactive coordinates; the planner's maximum corresponding
collider AABB-corner displacement between their FK endpoints must not exceed
`alignment_tolerance_m` (2 mm here). Every robot collider participates regardless
of contact permissions. C0 may use its existing eight positive halvings while
retaining the full nominal reference and fixed world anchors. C1 applies the
same cap; `entry_drive_geometry_step` and invalid-metric refusals remain fatal,
not the deferred held-hand-reserve case below. Zero active increments retain
all original checks. This endpoint bound does not bound physical peak motion
or guarantee servo recovery or completion of the handoff.

The physical host enables private checkpoints for unapplied certified entry
commands. In C1, only a fresh `entry_steady_drive_reserve` refusal after every original
check, including parked-tool checks, can return a deferred result. The host must
first drain the stale-rejected SDK attempt and prove zero application, unchanged
run/generation/session/grant identity and the same genuinely applied active-axis
reference within the original `1e-12` precision. Under the current lease it then
restores only that candidate's nominal cursor and feedback history, preserving
new observations, fixed world anchors and the original progress deadline. It
closes the unused seal and waits for an authoritative strictly newer tick before
C0 recomputes a command; repeated deferrals cannot extend the retry deadline.
The associated `preflight` event reports `next: fresh_capture`,
`reason: entry_steady_drive_reserve` and `sdk_zero_applied: true`, with this
capture's actual/model, pending/previous references and restored cursor rather
than old planning history. Only SDK success with all authored frames applied
acknowledges the command transaction; measured completion may discard unused
bookkeeping without inventing an ACK. Other hard, tracking or geometry refusals,
partial application and changed applied references still terminate.
This is not a general retry or a guarantee that the servo will recover.

The public control facade may also return `CAPTURE_STALE` before constructing
or submitting a chunk. An exact public `ControlResult` with no chunk ID, no
admission, no terminal and no track results permits the existing bounded retry:
close the old capture, recapture and rebuild the complete release admission.
It never advances the applied reference. A submitted chunk without a terminal,
partial application or a different rejection status still terminates.

A retained C1 refusal caused only by the original door-velocity quiet budget has
a separate bounded waiting path. Every other original C1 guard must pass first,
including limits, raw/nominal/drive geometry, world holds and parking. After a
drained stale rejection proves zero application, the host retains the exact
candidate, physical actuator literals, actual ACK, anchors and numerical history.
It closes the unused seal, waits for a strictly newer committed tick and repeats
complete C1 validation without a solver step or cursor restoration. At most 16
such recaptures are allowed across all SDK retries for that same candidate. The
original `max(5, 100 * dt)` unapplied interval and original phase/tracking deadlines
remain in force; waiting cannot renew them or contribute readiness. A simultaneous
entry-reserve refusal, another failed guard, changed identity/reference or partial
or unknown SDK application remains fatal. The `preflight` event records
`reason: retained_door_quiet_budget`, `sdk_zero_applied: true` and the cumulative
`quiet_recaptures`. Only a fully revalidated unchanged command can be resubmitted.

C0 has a separate pause for a certified entry command that has never been
submitted. It requires the actual bounded feedback admission to record all ten
returned checks: the full increment refused only the held-hand reserve or the
new endpoint cap, the zero increment passed every original guard, and all eight
positive halvings refused only the held-hand reserve. No other rejection uses
this pause. Before restoring state, the host verifies the unchanged capture,
run/generation/plan/session/grant and genuinely applied active-axis reference;
the execution rechecks the original checkpoint's nominal reference and previous
command against the same fresh complete geometry. The owners restore only the
unsubmitted path cursor and feedback history, preserving observations, fixed
world anchors and the original progress deadline. The host closes the unused
capture and waits for a strictly newer public tick without submitting a command
or recording an ACK. The event identifies `origin: C0` and `never_submitted: true`;
it does not claim `sdk_zero_applied`. Repeated pauses cannot renew the deadline.
Hard, zero-command, restoration, identity or tracking failures still terminate.
This handles non-monotone feedback shortening; it does not guarantee that a later
measurement admits a nonzero command or completes the handoff.

Certified whole-body entry also bounds the spacing of its playback references.
The original timed configurations, full next sample and final goal remain
retained. Within one original interval, playback may choose a checked manifold
intermediate whose complete-robot FK endpoint displacement from the current
reference fits the existing measured-reference tracking budget
(`2 * alignment_tolerance_m`, 4 mm here). The actual drive increment retains
its separate 2 mm cap. The original full next target
continues to receive fresh complete geometry, strict-tool, world-hold and parking
checks in C0 and as a detached frozen target in C1; a short intermediate cannot
hide an unsafe full target. Only one positive reference advance is allowed per
fresh, time-ready capture after the parked pull wrist and every pull-tool collider
satisfy their quarter bounds and whole-robot following satisfies the original
`2 * alignment_tolerance_m` budget. Held-coordinate
refreshes, repeated timestamps and held references add no progress credit.
The original sample index increases only when its full target is reached, and
completion still needs a later measured capture following the original final
sample. Private checkpoints retain the partial reference and original sample
ownership; an unapplied restoration preserves the original progress deadline.
Feedback receives the complete requested intermediate reference with its old
preload, and every original command guard remains required. This is bounded
playback of the retained path, not a new IK plan or a larger timeout; it adds no
continuous-jerk, physical response or full-handoff guarantee.

Within a single capture, complete command validation may be reused only for
exactly the same raw, reference, previous and candidate configurations, held
coordinates, scene permissions and task context. A successful raw-to-nominal
subcheck can also be retained across candidate attempts when every input to that
subcheck, including candidate held coordinates, remains exactly the same. A
successful strict full-reference check in certified whole-body entry supplies
that nominal proof only when
the complete full and current configurations, held values and all validation
context match exactly. Bypassed or failed full checks and differing partial
references cannot seed this proof;
fresh C1 captures perform their own validation. Every
candidate still receives its previous-drive and raw-absolute checks, tracking
bound, hold reserve, increment cap and parking checks. Changed inputs and all
fresh C1 captures establish their own validation authority. This saves duplicate work rather
than removing a guard. Timings `c0_state_wall_s` and `c0_command_wall_s` measure
the executed state and command callbacks after a validated lease is returned;
they exclude lease acquisition and SDK/physics execution and do not imply
command application. The original end-to-end wall timeout remains in force.
When present, `transfer_nominal_guard_checks` and `transfer_nominal_guard_reuses`
count nominal checks and successful reuse only inside C0 feedback candidate
callbacks, excluding later fallback checks. Fresh C1
validation clears the old counts.

Physical certified entry without a carrier hold can also share successful basic
joint-segment checks inside one synchronous C0 worker call. This private scope
accepts only the original concrete model and validation functions under the
captured resource reservation. Complete endpoint configurations, held values,
the measured-start flag, model limits, root, scene permissions, geometry and
validation settings must match exactly. Unknown implementations or callbacks
perform the original checks. Resource ownership and the known read-only shape
call chain establish unchanged mesh content; shape identity or AABB equality
alone is insufficient. Only an actual successful basic check issues a receipt;
failures and exceptions do not. A hit restores the original start FK and skips
only that duplicate basic check. Strict tool and self collision, steady-frame
and future-parking samples still run. Previous-drive segments with ordinary
start semantics cannot use measured-start receipts. The bounded scope closes on
every worker exit and never enters a prepared command, checkpoint or fresh C1
capture. Original trajectory samples, guards and time budgets remain required.
When present, `transfer_basic_guard_checks`, `transfer_basic_guard_reuses` and
`transfer_basic_scope_enabled` report actual basic checks, successful reuse and
trusted-scope eligibility for that C0 call; fresh C1 clears the previous counts.

The same C0 scope can admit the original window entry call chain after checking
its window, preview, feedback, DTO and copy-method authority. Its exact key also
binds the current window configuration, path and original full target. A context
change clears its proofs; unknown implementations perform the original checks.
Certified window withdrawal can reuse only an identical nominal subcheck within
that C0. Each frame's raw and drive paths, adjacent chord, reserve, parked-tool,
velocity and 2 mm checks still run. Neither optimization caches a window's
admission across captures or proves that the SDK will accept a fresh submission.

Each retained window's fresh C1 validation owns a new, initially empty nominal
receipt bound to that prepared command, its rebased policy copy and the current
capture. Its independent complete-target check still runs and does not seed this
receipt. Only an actually successful, identical raw-to-nominal subcheck may be
reused among that C1 window's frames, after original native geometry, model and
checker authority and all exact inputs agree both before and after the check.
Candidate held-coordinate changes invalidate that proof; unknown implementations
run the original checks. Each frame's candidate-specific guards still run in
full. The local receipt is cleared on every exit; another capture or retry starts
empty and cannot consume a C0 proof. C0 diagnostics remain C0-only. This does not
change sealed-observation freshness, retry limits or command application rules,
and does not guarantee that validation completes within the submission budget.

A certified, carrier-free retained window may also reuse an identical successful
basic collision point within that fresh C1 call. The bounded local scope binds
the prepared command, its actual rebased policy copy, current raw/model state,
all frozen targets and frames, owned holds and original native geometry/checker
authority. Every visit still checks limits, held coordinates and measured-start
admission and updates FK; every Cartesian, strict-tool, steady-frame, parked-tool
and per-frame guard still runs. Only the original collision subcheck's successful
result may be reused, after exact context checks before and after it. Failure,
exceptions, changed or unknown authority and scope closure clear the bounded
proofs. Neither C0 nor another C1 capture or retry can consume them.

When attempted, optional `c1_collision_points` reports this C1's `enabled`,
`point_checks`, `point_reuses`, `authority_wall_s` and `collision_wall_s`.
The wall totals measure context verification and actual collision misses with a
monotonic wall clock; they never grant permission or extend a deadline. An
attempt without an admitted scope reports false and zero counts/times. A
constructed scope without current authority reports false; its counters and
times still describe the actual checks performed, not a trusted result. These fields are cleared
at each C0/C1 entry, and the original C0 counters retain their meaning. Collision
reuse is neither a complete guard PASS nor a persistent safety certificate;
these measurements do not guarantee a faster native validation or submission
within the sealed-observation freshness limit.

The physical Host chooses a separate reference period for a newly constructed,
certified whole-body `body_entry` plan. It uses the public physics clock and
admitted command-rate limit: the legal integer-tick interval is
`ceil(max(controller_dt, 1/max_command_rate_hz)*physics_hz)` through
`floor(2*controller_dt*physics_hz)`. Continuous playback selects its lower
endpoint; the old polyline policy's upper endpoint remains a separate
certificate baseline.
Invalid clock/rate data or an empty interval fails explicitly. This is a planning
policy, not a promise about capture frequency. With the original `.1s` controller
and `60Hz` clock these periods are `.1s` for playback and `.2s` for the legacy
certificate. The complete newly parameterized path receives
a fixed grid and all timed-path checks before activation. Sampling and reference pacing
use the same period; the first advance also waits until activation plus one
period. Partial progress and unapplied-command restoration cannot restart that
clock. An active path is never resampled. Without reference windows, each fresh
capture still advances at most one original sample. QP/Tracker dt, gains, velocity integration and the
original ten-second tracking timeout remain unchanged. Reported duration uses
the new path timestamps. The conservative certificate count retains both the
old controller-dt grid and the old upper-period grid, as well as the new duration
rounded up to controller steps; denser playback cannot shorten the door
quiet/future-motion horizon. All original geometry checks and the
end-to-end budget remain required. Fewer nominal samples do not guarantee faster
closed-loop execution or full handoff completion.

Geometry sharing retains mathematical intermediates rather than collision
admission. The obstacle window may reuse a world-box transform only for the
same current local bounds, exact native SE3 and transform function. Its bounded
512-entry cache returns readonly boxes and clears on close or an empty scene;
pose validation, current margin expansion, obstacle validation and narrow
checks remain active. It uses the bounds supplied by the existing local-shape
cache. Within one parking call, door corners, future support and radius are
computed lazily in the original hand-to-door order and reused only for exact
native SE3 door and hinge poses while their mathematical inputs match. Other
supported pose types retain per-pair computation. Hand geometry, signed distances, the complete future
arc and the original 256-sample limit remain checked for every pair.

Cartesian simplification retains the original complete joint-grid check for
every proposed chord. When that grid has an odd number of subdivisions, its
missing midpoint receives an additional complete scene, self, strict-tool and
state-guard check, charged to the same sampling budget. A rejected chord splits
at an original IK knot; a linear joint midpoint is never inserted as a repair.
Even grids already check their midpoint. The original sixteen shortcut attempts,
waypoint and timing budgets remain fixed, and the final timed path still needs
complete admission. This additional sample does not prove continuous clearance.

Certified entry privately separates the complete requested reference from the
reference portion consumed by an admitted command. A shortened command consumes
only its admitted feed-forward portion; the next request retains the
remainder. Both feed-forward and the unchanged 4/s feedback use this consumed
reference, preserving the drive preload rather than counting the remainder
again as feedback. Before the common velocity/tracking scale, each active scalar
axis projects its increment onto its own remaining hard-limit room, retaining
the original four-ULP margin. The same per-axis fraction projects feed-forward
consumption; a saturated axis retains its reference debt while other axes may
move. Continuous joints retain their original short-arc increment. Every
projected candidate and admission half receives the original complete checks;
a zero common scale consumes no reference. The
complete request remains authoritative for geometry metrics, path readiness and
all command guards. Checkpoints restore both references after proven zero
application; consumption alone is neither a physical measurement nor an SDK
acknowledgment. The private remainder mode also applies to certified reference-window
withdrawal; stages without that mode retain their existing tracker behavior.

When this mode receives an active finite scalar measurement beyond a model
position bound, that axis proposes only inward feedback
`violated_bound - actual`. This exceptional per-capture correction has unit gain;
ordinary feedback retains `min(1, 4 * controller_dt)`. Its feed-forward is zero
for that proposal, preserving the unconsumed reference rather than letting
outward debt pin the drive at the bound. The complete requested reference stays
unchanged. Legal measurements, held axes, continuous joints and the default
tracker keep their previous behavior. The original remaining-position margin,
common velocity/tracking scale, measured and previous-drive paths, collision and
step checks, admission halves and ACK transactions still apply. This neither
clips the measurement nor legalizes an invalid previous drive. Existing numerical
admission and the strict timed-path following gate remain unchanged; recovery
does not advance that path, renew either deadline or shorten the quiet prediction
horizon. The common scales and admission halves may reduce the exceptional
correction. At a smaller controller period it has higher effective bandwidth than
ordinary feedback; it does not guarantee a physical joint returns inside its
planning limits in one step or at all.

Certified entry can also size its feedback proposal using the existing geometry
alignment limit. After scalar-limit projection and common velocity/tracking
scaling, at most two complete-robot endpoint-displacement measurements may
reduce the common increment. The first uses the inward-rounded limit-to-size
ratio; a second measured excess uses its squared ratio to leave correction room.
This is a bounded proposal calculation, since FK scaling need not be linear or
monotone. All original command checks and eight admission halves still run;
the complete requested reference remains unchanged and feed-forward consumption
uses the actual accepted total fraction. Invalid sizes fail explicitly. Other
phases and the default tracker do not enable this proposal calculation.

The compensated command is not an exact replay of the nominal path. The timing backend's
continuous-reference acceleration/jerk bounds do not apply to feedback commands,
tracking pauses or physical servo motion. Command acceleration/jerk, dynamic
feasibility and continuous collision avoidance are not guaranteed.

Timed transfers distinguish hard reference limits from measured-state admission.
A scalar-joint excursion in the measured model coordinates supplied to the path,
within the existing position/angular model alignment tolerance, pauses path
progress and completion, retaining the previous legal nominal reference until the
measured coordinate returns inside its hard limits.
Bounded command feedback can still act while that nominal reference is held.
This recovery does not increase the float32 roundoff allowance or clip its input.
The upstream roundoff/passive alignment and their diagnostics described above
remain in effect. The reference-to-reference segment remains strictly within model
limits; the measured-to-reference segment uses the supplied coordinates for FK,
retains its initial excursion envelope, may not increase that excursion, and still
checks scene/self-collision.
Excursions beyond the applicable SI-unit alignment tolerance, an invalid held
reference, collisions or the tracking timeout reject execution. This admission
rule is not a wider planning range or evidence that a physical drive will recover.

Route generation and rollout have explicit finite budgets. The rollout checks
integration endpoints and intermediate joint-space samples; captured-obstacle/self-collision
validation uses the configured safety distance minus model position tolerance,
bounded below by zero. Rollout projects proposed bounded scalar-joint endpoints
into their model position limits, then interpolates and checks that modified
manifold segment. This constrained integration never repairs measured input or
clips continuous-joint coordinates; actual FK residuals still decide goal arrival.
A blocked boundary therefore reaches a no-progress or step budget, not false
success. Joint-limit rejection reports the joint, offending value and bounds.
It is a local feasibility test, not a complete planner or
a proof of continuous full-robot collision avoidance. The tool-only swept-distance
checks use conservative 1-Lipschitz advancement for fixed-orientation translation
against captured static geometry. They do not prove the articulated path, jaw
opening sweep, moving-door dynamics or later tracking error safe. Live QP phases
use fresh capture and collision constraints; timed transfers use the segment
revalidation and measured tracking gates above. A successful numerical rollout
is not evidence that the physical opening succeeded. Serial capture retains the
whole captured scene without the legacy base-centered 1 m cutoff.
`RobotObstacleWindow` conservatively selects nearby obstacles from that scene at
each full-robot sample and live QP step, using every robot collision body's expanded
bounds. A mesh is kept in full whenever any part may enter that neighborhood;
bounds select original geometry and never replace it. See the obstacle windows below.

This order requires passive door stability during the unsupported interval. It
adds no brake, weld, supporting contact, hidden door actuator, or friction change.
`finish` removes angular lookahead and targets the finger at the current measured
surface; it does not add an opposing torque or a fixed target-angle stop. The
admitted inside contact has an opening lever arm. Completion therefore depends on
available passive dissipation and measured angle/contact/stillness evidence.
Zero joint-drive damping does not imply zero rigid-body damping: PhysX treats
[link damping and joint friction as distinct effects](https://nvidia-omniverse.github.io/PhysX/physx/5.3.0/docs/Articulations.html#forces-acting-on-an-articulation-link).
Without sufficient dissipation or another braking contact, this unilateral policy
may reject overshoot or exhaust its budget; it does not promise to stop every asset
at an interior joint angle. Closing against a physical joint-limit boundary is a
different stopping condition and does not establish that capability.
Before the timed-transfer revision, full Mission validation recorded
**3,136 passed, 30 skipped**; Ruff passed, and
mypy passed for **182 source files**. These results do not establish physical
opening success. The measured-pose diagnostic `serial-redesign-r8-seeded` failed
after 17.433333 simulated / 77.322839 total wall seconds. It completed release and
withdrawal using three 0.5 mm increments and a retained measured opening of
1.4537 mm. The first entry command requested base changes of -18.7/+13.8 cm over
0.1 seconds. The base lagged the arm compensation, and the withdrawn left finger
recontacted the handle; the door abruptly closed 19.069 degrees in 0.1333 seconds.
Recorded-state FK and frozen-door counterfactual checks identify that tracking
mismatch and recontact, without establishing a friction-parameter fault. This
failure motivated timed full-joint execution and the measured geometry gates
above. R9 failed before executing timed withdrawal after 11.566667 simulated /
67.876369 total wall seconds with `serial handoff withdrawal rejected: joint_limit`.
All 155 recorded measured states from 9 seconds onward were within the planning
model's joint limits. Three reconstructed CPU rollouts using the 21 refrigerator
colliders passed, so the exact failing joint and overshoot remain unverified.
The subsequent constrained-integration regression tests establish its boundary
behavior; they do not establish the numerical cause of R9 or physical opening
success. R10 (`serial-redesign-r10-seeded`) failed after 11.633333 simulated /
54.434229 total wall seconds during the first timed withdrawal segment. Its
planned references were legal, but three recorded waist-joint measurements
briefly exceeded `idx02_body_joint2`'s -0.0001 rad lower bound, by at most
6.58 microradians. The rejecting sample was -0.00010576809290796518 rad; the strict
segment check had applied reference limits to that measured start. The authored
USD lower limit converts to the URDF bound within 1e-11 rad, so their conversion
does not explain the observed excursion. The rejecting value exceeded the existing
roundoff allowance and reached the validator unchanged. The bounded measured-recovery
policy above addresses this separation of responsibilities.

R11 (`serial-redesign-r11-seeded`) failed after 18.75 simulated / 127.463494 total
wall seconds with `joint path tracking timeout`, holding withdrawal sample 5 of
29. The door remained stable, while the largest measured collider tracking error,
at a right finger, settled at 4.003694 mm, just outside the unchanged 4 mm gate.
Switching to direct nominal references had discarded the preceding controller's
load offset: the command bias of `idx65_arm_r_joint5` dropped from about
3.241 to 0.303 mrad; its later raw measured-to-reference offset was about
3.166 mrad. This motivated the preload-preserving feedback described above.
The left-finger/handle audit found minimum sampled clearance 1.618 mm and final
clearance about 3.964 mm. The minimum is positive but below the configured 2 mm
safety distance, so this trial does not establish that clearance throughout or
continuous collision avoidance.

R12 (`serial-redesign-r12-seeded`) completed release and withdrawal, then failed
after 23.383333 simulated / 80.282082841 total wall seconds during entry. Its last
published nominal reference was 2 of 217; the candidate for reference 3 was not
submitted because its new command exceeded the command-tracking bound. The exact
rejected joint and candidate value were not recorded. This was rejection of a
new-reference command, not observed integral divergence. All 776 recorded
post-release angle samples stayed at 41.2732041543 degrees. Measured-FK checks
against the original handle mesh found minimum left-finger clearance of
2.60458 mm during withdrawal and 14.25190 mm during entry. These sampled results
establish neither all-scene nor continuous collision freedom. The common-step
scaling above addresses the command-bound rejection while retaining the 0.05
command bound, 4 mm geometry gate, collision checks and hard joint limits.

R13 (`serial-redesign-r13-seeded`) completed release, withdrawal and entry, then
failed the `contact` no-progress check after 101.6 simulated / 360.044786392 total
wall seconds. All 5,413 post-release recorded angles remained at
41.347653216 degrees; the minimum sampled left-finger/handle clearance was
2.52343 mm. The remaining block was the contact declaration: the undeclared
proximal frame `op3_e_r_link14` was 1.9838 mm from the panel and retained avoidance,
while selected declared frame `op3_e_r_link16` was still about 21.1248 mm away.
The palm/base collider was 18.1847 mm away. These measured geometry results
motivated the complete finger-mechanism declaration above, while keeping the
common slider, palm and wrist excluded. They do not establish full-scene or
continuous collision freedom.

R14's last progress event was `push` at 113.783333 simulated seconds and
-0.929471 rad (about 53.25 degrees). Simulation time, control progress and FSR
output then stopped advancing while the worker continued consuming CPU. The
cause is unknown: no stack trace was obtained. SIGINT and SIGTERM did not complete
normal shutdown, so the trial's own worker was finally killed. Its original
302,717,014-byte (about 303 MB) `.incomplete` recording is preserved but lacks a
valid finalized trailer and cannot be played through the public reader; the
workspace audit is `work/r14-preserved-evidence/manifest.json`. R14 did not succeed.
R13's finalized two-camera recording remains playable. Further two-hand expansion
has stopped; these entries are retained only as experiments. The single-hand
validation described at the top is now the main plan: r1 missed the angle goal,
while r2 achieved it with the separate quiet-window limitation reported above.
Six native regression cases plus a scene-capture regression cover
frozen grasp pose, lookahead, partial-mesh admission and unchanged panel-push
behavior; they do not establish physical opening success.

### Default supported transfer

The following behavior applies to `support_then_release`; the serial policy uses
the distinct order and admission gates above.

The readiness gate uses the **measured finger-surface witness**: within model position tolerance of the selected visible inner surface and actual
panel collider, on the permitted side. Merely approaching within centimetres does
not authorize release. Each finger is admitted separately, so one inside finger
does not exempt another finger on the wrong side. The distance probe has a 1 mm radius. Full robot
geometry must clear all non-exempt scene pairs. Only the declared pushing links
are admitted against the exact push collider when approaching its inside region;
other robot parts, door frame and contents retain avoidance. QP feasibility
gates each submitted command. After the primary hand clears its handle, its
handle exemption is removed. Leaving the admitted push region fails.

If the assisting hand starts far away, the pulling hand first holds its captured
pose while the helper approaches the outside of the annotated surface. The
staging offset uses the panel's outermost extent and the complete tool branch's
support along the surface normal, plus safety and model margins. Its selected
panel-local reference stays fixed for this stage; the tool center must reach it
within model position tolerance. No bounding-sphere diameter is used as a reach
distance or completion tolerance.
A hand already in the admitted inside region skips this preparation. The phase
remains `pull`; this is not a grasp-acquisition step or a fixed door-angle gate.
Pulling ramps in over one second. The pushing-tip velocity starts at zero,
slews at 0.08 m/s², and approaches with a 0.06 m/s bound. Release and withdrawal
support references use a 0.005 m/s requested speed bound and 0.005 m/s² acceleration.
Both hands use the same QP.
After measured gripper opening, the primary hand follows a 0.15 m outward retreat
with a twelve-second quintic ramp. During withdrawal the helper follows the measured
inside surface without advancing the panel. Panel advance starts only after the
retreat reference finishes and the measured primary position reaches its endpoint
within model tolerance; elapsed time alone is insufficient. Completion also requires
measured retreat and subsequent door-opening progress. `primary_retreat_complete`
and `primary_retreat_error_m` expose this gate; measured retreat progress can refresh
the no-progress interval. After admission, normal pushing uses the full angular lookahead,
a 0.02 m/s requested speed bound and 0.08 m/s² acceleration, preserving the previous
velocity at the transition. These are local task references, not hard Cartesian speed bounds
or a certified global retreat
path; a blocked or unreachable route can still fail. Collision constraints may
change the achieved velocity. Reduce `solver.config.dt` for denser control; the
existing timeout determines the step budget, and the simulator must support that
control cadence.

Neither pulling nor switching requests, subscribes to, or tests force feedback.
A finger-surface witness within model contact tolerance permits readiness; this
is not evidence of applied force.
Before release, the helper also enters the inside half-space with all declared
finger geometry. Its entry reference uses the tool center projected onto the
region, offset by the measured outward support extent, safety margin, and model
position tolerance so the endpoint is not exactly on the avoidance boundary.
Before moving inside, all collision geometry on the terminal tool branch,
including non-contact palm/wrist geometry, must have a clear swept
translation to the entry reference against all non-exempt obstacles, including
the panel. A blocked path holds the helper's velocity at zero while the pulling
hand keeps opening the aperture. The gate uses measured geometry, not a fixed
opening angle or an asset-specific point; QP avoidance remains active. The
`assisting_inside_path_clear` diagnostic reports this geometric check.
The center must project onto the region and the finger bounds must be inside at
model precision. Once the complete entry path is clear, the primary hand holds
that measured pose while the helper enters and settles onto the panel. Pulling,
entry/contact, release/withdrawal, and pushing therefore run in successive stages.
If a fresh helper posture blocks entry again, stop the helper and resume pulling
until the path is clear; an earlier clearance check does not permanently admit it.
During this interval the helper uses an existing secondary SE3 task to retain its
prepared orientation, with translation advanced by a bounded control-period step.
An orientation-free point task cannot certify the translation-only swept path.
The ordinary surface-point task resumes once the declared fingers are inside.
The terminal branch is derived from the tool frame's parent joint; its complete
geometry also determines the outside staging envelope. While the primary pose
is held for entry, only the helper's independent arm branch moves. The shared
carrier and pulling branch retain their existing drive references. The arm
branch ends at the two tools' common kinematic ancestor, without joint-name rules.
Full-body control resumes during aperture creation and subsequent pushing.
Finger/panel avoidance remains active during entry; an edge touch cannot stand in
for an inside push. Actual finger-surface witnesses take over after entry. Helper
tracking includes the measured rigid velocity of the moving panel, so a constant
panel speed does not require a permanent position lag. After withdrawal completes,
the pushing reference removes any feedforward component opposite the requested
opening tangent. A panel recoil must not command the unilateral pusher to retreat;
the existing speed and acceleration bounds still apply.

No transition angle or force threshold is annotated. The no-progress interval is
five seconds during pulling and twenty seconds during release/pushing, allowing
the slower release and withdrawal to finish. Progress requires at least 0.005 rad of
measured opening or the stage-specific evidence below. During pulling, measured
helper approach exceeding model position tolerance also counts as progress, both
in outside preparation and the subsequent inside approach. During pushing, a
measured door advance starts a new helper-distance baseline; reducing that gap
also counts as progress while the finger reapproaches the moving panel. Increasing
the gap alone cannot restart the timer or baseline. During release, measured
movement toward the opening limit also counts. Admitted-region loss checks remain
active. Successful completion
requires the measured target angle plus measured progress during the push phase.

### Execution and diagnostics

Mission owns orchestration in `task/motions/door_execution.py`, with the default
policy in `geometric_handoff.py` and the serial policy in `serial_handoff.py`.
The numerical
backend now starts with `start()` and consumes `WholeBodyProblem(q, target,
obstacles, point_tasks, joint_targets)` in model coordinates. It only resets and
solves; it receives no Motion, door target or annotation source and never calls
FastSim. This replaces the previous `start(motion)` adapter contract. Mission
uses FastSim's existing public planning-capture and sealed-control channels;
no force service or protected runtime change is needed. Progress events include
`handoff_phase` (the selected policy's explicit phase). Serial diagnostics also
include `entry_plan_status`, `entry_plan_attempts`, and `entry_certified_angle_rad`.
Diagnostics include capture and
integration intervals, door-frame TCP drift and drive-reference displacement,
model-frame primary velocity, opposing-contact gaps, and helper preparation
state. Release diagnostics include incremental joint targets, measured release
positions, and minimum release clearances to the handle and other obstacles
(the whole terminal tool in the serial policy).
`secondary_error_m` is the distance to the selected region reference in
handoff mode; `push_region_point_world_m` records that reference and `push_contact_frame`
identifies the selected finger geometry frame. These distinguish
measurement, geometry and command tracking.

| Diagnostic | Clock or coordinate frame and measured scope |
| --- | --- |
| `capture_to_command_wall_s` | Host wall seconds from return of the revalidated capture lease to the command or preflight result. Includes state conversion, worker waiting, solver work and validation; excludes lease acquisition, event publication and control submission. |
| `handoff_policy_wall_s` | Host wall seconds spent in the handoff policy update; excludes the remaining whole-body numerical step and final command checks. |
| `capture_interval_s` | Difference between consumed observation timestamps in simulation seconds; not host processing time. |
| `withdrawal_vector_model_m` | Live complete withdrawal translation in the current solver model frame, in metres; not the remaining short unloading segment. |
| `release_unload_start_world_se3` | Fixed raw-wrist world SE3 captured when unloading starts, as a 4×4 matrix. |
| `release_unload_goal_world_se3` | Fixed world SE3 of the bounded unloading goal, as a 4×4 matrix; later captures do not reset it. |
| `prepared_candidate_model_positions`, `prepared_nominal_model_positions`, `prepared_previous_model_positions` | Complete independent C0 model coordinates for the candidate, nominal reference and previous drive. Inactive coordinates describe validation geometry; they are not additional commanded axes. |
| `prepared_world_from_model_se3` | C0 model-to-world transform for these frozen coordinates. |
| `grasp_drive_preparing`, `grasp_drive_ready`, `grasp_drive_release_transition` | Held-grasp preparation, readiness from a stable window of actual poses and verified applied body references, and the first release body-candidate transition. Neither readiness nor a transition is a force measurement. |
| `grasp_drive_applied_axes` | Body axes explicitly verified against this Run/generation/session/entity's applied-reference ledger before C0; other model coordinates are fresh captured validation geometry. |
| `grasp_drive_bias_position_m`, `grasp_drive_bias_rotation_rad`, `grasp_drive_bias_geometry_m` | Raw-to-applied-reference wrist position, rotation and maximum pulling-tool collider-corner displacement. Missing values remain `None`. |
| `grasp_drive_bias_observed_sim_time_s`, `grasp_drive_ready_observed_sim_time_s` | Simulation time of the recorded bias or derived readiness observation. Values retained across phases are not a new current-capture measurement. |
| `grasp_drive_window_start_s`, `grasp_drive_window_samples`, `grasp_drive_window_span_s` | Start, distinct sample count and span of the fixed world stability window. Confirmed planning discard restores prior bookkeeping without renewing the physical deadline. |
| `grasp_drive_original_hold_world_se3` | Original fixed pulling-wrist world target; not a new actual-pose anchor. |
| `grasp_drive_applied_model_positions`, `grasp_drive_nominal_model_positions`, `grasp_drive_candidate_model_positions` | Complete model geometry for the verified prior body reference, legal QP prediction and preparation candidate. Uncontrolled/passive/jaw coordinates follow this capture; only the named applied body axes have the recorded application provenance. A candidate is not an ACK. |
| `validated_candidate_model_positions`, `validated_world_from_model_se3` | Fresh C1 candidate geometry and model-to-world transform, only after retained-command revalidation. |
| `release_applied_kind` | Last successfully applied physical jaw admission, `hold` or `opening`; derived from the admitted target rather than the original request. |
| `release_opening_model_intervals` | Geometric proof intervals accepted by this fresh physical opening check, including subdivisions; zero before geometric proof. A failed check is not complete admission. |
| `release_opening_refinement_count` | Extra splits used by this opening check, sharing the 64-split budget; included with status in `release.checked`, without implying applied physical frames. |
| `compound_attempts` | Current whole-body compound-search candidates: `body_exit` or `body_entry`, associated exit/entry indices, exact model-frame goal matrices, geometric IK result and later timing/guard result. Successful candidates include model timed sample count and duration; these are not native execution times. A new search clears old entry readiness. |
| `entry_route_proposal` | Primary and selected geometric proposal clearance, generated and clear route counts, and whether an alignment-margin retry was used. The scene checker still requires `safe_distance`; the numeric candidate budget is unchanged. |

Wall-time diagnostics do not measure the authority's simulation-time observation
age and do not change its freshness policy. A sealed submission still binds the
exact observation, dependency and provenance from its revalidated capture.
The three geometry references are initially `None` until established. Logging
them permits later reconstruction; it does not certify an applied command or
physical clearance.

`secondary_ee.target` is required when a secondary EE is present. The former flat
`secondary_ee: {name, pose, trans}` form is rejected; migrate it by wrapping those
fields in `target`, including Blueprint numeric binding paths.

### GPU geometry option

The example profile selects `geometry_backend: cuda`; omit it or set `cpu` for
CPU-only execution. Install Mission's `wholebody-gpu` extra and the standalone
QP `gpu` extra (Warp 1.13) in `isaac6`. CUDA must be available; there is no silent
CPU fallback. GPU initialization and kernel compilation occur during backend
preparation, not on the first command. Streams and buffers persist across
Motions and are released when the backend closes.

Mission remains the only source of captured geometry, poses, velocities and
contact permissions. `WholeBodyProblem` carries those values to the numerical
backend. GPU computes conservative collision bounds and relative Jacobian rows;
CPU Coal supplies distances against the captured convex or triangle geometry, and
CPU OSQP solves the dynamically compacted QP. TRIANGLE_MESH resources retain
their original triangles; CONVEX_MESH resources retain their declared convex model. No bottom-layer interface changes
are needed. Small scenes may be slower due to transfer and launch overhead.

`config.geometry_device: cuda:1` selects a visible device; omitting it selects
Warp's current CUDA device. The selection is passed Mission → numerical config →
GPU owner, and governs allocations, streams and launches. There is no hardcoded
GPU model or device zero. `cpu` requires this field to be omitted. This is NVIDIA
CUDA acceleration; AMD/Metal GPU acceleration is not implemented. See the
[Warp 1.13 compatibility matrix](https://nvidia.github.io/warp/v1.13/user_guide/compatibility.html).
Only the current Linux/Python 3.12/RTX 5090 combination was hardware-tested.

The adapter no longer fills triangle-mesh cavities by converting them into a
single convex hull. Original geometry IDs, transforms, scale and contact
permissions are unchanged. If the capture already contains a convex hull or box,
its lost concavity cannot be restored. Triangle surfaces do not certify global
inside/outside occupancy for non-watertight assets; ambiguous normals reject the
numerical step. This is not a physical opening guarantee. The read-only
`benchmarks/fridge_cavity.py` checks source USD triangle fixtures through the real
Mission resource adapter; it does not replace a live capture integration test.

### Full-robot obstacle window for rigid-grasp tracking

For grasp mode without handoff and `release_then_enter`, ordinary scene geometry is not discarded by a base-radius
filter before conversion. `RobotObstacleWindow` compares the complete obstacle
bounds with the expanded bounds of every current robot collision body. Live QP
and numerical integration use the collision activation margin; collision checks
at the initial, intermediate and endpoint samples use their required clearance
margin. Bounds include mesh offsets and measured rotations; halfspaces use their
occupied side. Any possible intersection retains the entire original obstacle,
including its contact exemptions, mesh triangles and cavities. Centroid distance
cannot discard a partially intersecting mesh.

This selection is recomputed at every sampled robot configuration and live QP
step. Capacity overflow rejects the numerical solve instead of truncating the
selected list. The finite rollout remains sampled validation, not a proof of
continuous collision avoidance, physical grasp retention or future moving-obstacle
safety. A successful endpoint also does not prove continuous pose holding by a
weighted frame objective.

### Legacy physical-base obstacle window

For legacy supported handoff and panel-push mode, Mission admits the conservative **1 m closed ball around the current measured
physical base link**, plus the Motion's declared contact and push geometries,
to the numerical QP. Those task dependencies remain available at extended arm
reach; no particular asset IDs are hardcoded. Configure `robot.reference_link` with that physical link's authored name.
The same measured link aligns the solver model and centers the obstacle window. The center comes from that link's world pose in the revalidated
capture and is transformed into the solver model frame. Missing physical link
state rejects execution; the USD entity root or reconstructed model root is
never used as a fallback. This is a 3D radius, not a whole-robot or EE envelope.

As in cuRobo's radius policy, obstacle size participates in conservative admission:
a large collider whose center is outside 1 m can remain if its bound intersects
the ball. Halfspaces use signed distance to their surface/solid side. Bounds only
select colliders and do not fill mesh cavities. The window is recomputed each
step as the base and obstacles move; declared pair exemptions stay unchanged.
Self-collision remains part of the numerical robot model. Obstacle capacity applies
to the selected list, and overflow is rejected rather than truncating it.

The complete geometry catalog/cache is retained, but the adapter filters ordinary
far-field obstacles before conversion and the policy filters again before
constructing `WholeBodyProblem`. Required contact and push geometry bypass both
windows. Conservative bounds admit the entire collider if any portion could
intersect the ball; they never select by centroid alone. Far-field
minimum-distance diagnostics are consequently absent from the numerical result.
The legacy fixed 1 m window is not a guarantee for arbitrary arm
reach or high-speed obstacles approaching between control updates.

### Per-motion execution selection

`revolute_door.execution_mode` accepts `solver_default` (the default),
`full_trajectory`, or `incremental`. Omission preserves existing solver dispatch.
Set `full_trajectory` on a single retained-grasp opening and `incremental` on a
push closing to share one solver constructor with `full_trajectory_duration_s: 20.0`
and `full_trajectory_knots: 61`. Explicit full mode requires positive duration,
no secondary target, handoff, or external release. Explicit modes reject pipeline
and continuation settings. Incremental selection changes only this Motion's
execution dispatch; shared constructor, joint locks, limits, collision checks,
contact tolerances and physical parameters remain unchanged.
