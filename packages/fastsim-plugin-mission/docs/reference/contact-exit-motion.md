# Explicit QP contact exit

An optional `contact_exit` on a custom `kind: pose` Motion plans a short translation
away from a declared scene collider before a later ordinary arm Motion. Omission
keeps existing PoseMotion behavior. Use an explicitly admitted `wholebody_qp`
solver profile with complete robot construction and motion limits.

```yaml
kind: pose
name: leave-button
robot: g2
ee: left_gripper_center
solver_profile: contact_qp
target:
  name: retreat-target
  pose:
    source: inline
    frame: world
    data:
      - name: outward
        position: [0.50, 0.25, 0.90]
        quaternion: [1.0, 0.0, 0.0, 0.0]
contact_exit:
  object: microwave
  geometry: captured-collision-geometry-id
  robot_frames: [finger_collision_link]
  additional_contacts: # optional; defaults to []
    - geometry: captured-second-geometry-id
      robot_frames: [second_finger_collision_link]
```

The example coordinates, geometry ID and link are illustrative. Resolve the exact
collision geometry ID and its owning object from the public scene catalog, and
use collision-bearing robot model frames. A whole object, compound collider,
unmodeled frame or attached payload is not an implicit contact permission.
`geometry` and `robot_frames` keep their original single-collider behavior.
Optional `additional_contacts` selects other exact non-compound geometries owned
by the same `object`. Each entry supplies its own `geometry` and `robot_frames`;
there is no Cartesian product between selections. Duplicate geometries, another
object, or an unmodeled collision frame are rejected. Omission or an empty list
keeps the original encoding and behavior. For a button beside an appliance body,
declare each measured near-contact pair explicitly; declaring the button does
not allow contact with its body or handle. Other scene and self collisions retain
their configured checks. Every listed geometry must resolve, and an unlisted
finger on a selected geometry remains subject to ordinary clearance checks.

Admit exactly one target pose. Its displacement from the measured tool must be
nonzero and at most 100 mm, with orientation preserved within the configured
alignment tolerance. World, robot, live object/link and EE pose frames use the
ordinary target transform chain, including world offsets. A roughly 20 mm
translation along the surface outward normal is a typical task-authored target;
the executor does not infer the surface normal or change the target.

Each declared real-geometry pair must start and remain within the fixed 2 mm
penetration ceiling, and separation must not regress. Once clear, it cannot
return to contact. Missing collider identities, new attachments, changed run or
plan identity, other collisions, joint-limit/hold violations and exhausted
budgets reject execution. This does not change collision spheres, meshes,
physics drives or physical contact parameters. A sphere-proxy overlap measured
by a different planner is not the real-geometry penetration used here.

Mission first plans the entire sampled joint path, then time-parameterizes and
checks its playback segments. No failed planning prefix is executed. Velocity
limits come from the admitted motion; acceleration and jerk limits come from
the robot construction. Complete timing limits are required. A fresh revalidated
capture is required after planning and before each sealed control submission.
The first fresh execution capture establishes measured separation history;
uncommanded drift during planning is checked again against the same 2 mm ceiling
and all ordinary collision constraints. The frozen path remains certified
separately. Every proposed segment is checked from measured state and the
acknowledged reference. Reference interpolation checks separation from its own
existing start; an outward measured drift does not turn that older start into a
new measured regression. The actual-to-candidate segment retains measured best
separation, and both checks retain retired contacts, the complete collision
inventory and the 2 mm ceiling. Once measured execution starts, recapture or a rejected
unapplied reference never resets its separation history.
Applied references are tracked; only a rejection proven to have applied zero
frames permits a bounded recapture and retry. Partial or unknown application,
cancellation and changes to acknowledged references terminate this Motion.

Optional `max_measured_replans` is an integer from `0` to `3`, default `0`
(omitted when encoding the default). Nonzero values permit at most that many
complete replans to the same frozen target when a fresh measurement passes the
original contact guard but its unsent future segment would regress separation.
All previous control must have complete acknowledgements. Other collision or
limit failures, measured regression, partial/unknown application and cancellation
never trigger replanning. The original timeout, command budget, stale retry
protocol and command identities remain in force. Every replacement is planned
and timed in full, using forks of the original best-gap and retired-contact
history; it never executes a failed prefix or resets measured history.

Replacement admission also retains observed joint positions/timestamps and
acknowledged reference increments. Four distinct measured timestamps and at
least two acknowledged increments are required to check sampled velocity,
acceleration and jerk at the boundary. These finite-difference checks use the
original limits and check both measured and acknowledged entry into the first
three new timed samples. A new fresh capture and both geometric entry checks
are still required before submission. Insufficient derivative evidence or an
entry discontinuity rejects the replacement; a newly timed resting start is
not evidence that the previous robot/reference was resting. In particular, a
regression after only one acknowledged increment can still fail closed.
These sampled entry checks supplement kinematic timing; they do not certify
continuous physical derivatives or contact forces. Default `0` retains the
original frozen-path behavior.

Prepared collision identities and pair indices are reused during playback;
each sample still recomputes its world bounds and every enabled pair distance.
Only active contacts keep best-separation history. This avoids copying ordinary
scene history into each proposed branch without changing any clearance,
penetration, retirement or capture-freshness rule.

Internal playback stores each complete distance sample as immutable numeric data
over the prepared identities. Current bounds, exact declared-contact gaps and
all enabled ordinary pairs are checked again for every sample. Segment validation
uses this complete contact inventory in the planner's existing collision callback,
retaining its original intermediate samples, joint limits and held-axis checks.
This removes a duplicate geometry pass; it does not reuse a previous clearance
result or extend an observation's validity window.

Uncommanded held axes use their current captured positions for the acknowledged
reference segment's geometry, while keeping their existing physical drive
targets. A new capture refreshes those geometric holds; neither segment may
move a held axis away from that capture.

Success requires a later measured capture at the target and all declared
contacts clear. Finishing the reference path alone is insufficient. The next
ordinary cuRobo Motion must capture and plan independently; successful QP exit
does not certify its success. Sampled geometric checks and kinematic timing do
not establish continuous contact forces or the success of a complete task.

Contact exit cannot be combined with grasp declarations, stationary placement,
withdrawal, axis holds or boundary collision permissions. Use a separate
explicit custom Motion. The task planner and other solver backends must not
silently treat it as ordinary pose planning.
