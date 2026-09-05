# PosePathMotion

[English](pose-path-motion.md) | [简体中文](pose-path-motion.zh-CN.md)

`kind: pose_path` is a standalone Blueprint Motion that follows an ordered list
of tool poses with one cuRobo V2 MPC session. A waypoint list is a sequence of
references, not a set of alternative IK goals. Existing Action recipes, including
`pull_revolute`, keep their existing schemas. Place this Motion between the grasp
and release Actions in a Blueprint sequence.

See [the arc example](../../examples/blueprint/pose-path.yaml). Its coordinates
describe a hypothetical 0.5 m radius hinge at world `[0, 0, 1]`, with a fixed
tool-to-handle transform. They are not calibrated door targets. Bind `robot`,
`arm`, and `solver_profile` to the surrounding Run, supply its actual world
poses, and perform approach/grasp before this Motion.

The required fields are `kind`, `arm`, `solver_profile`, and `target`; the enclosing
node supplies the Motion name. `target` uses the existing pose-target schema and
must contain `trans: []`, `source: inline`, `frame: world`, and 1–4096 named
position/WXYZ-quaternion entries. Relative frames, external sources and sampled
transform chains are rejected. The path remains frozen throughout execution.

| Optional field | Default | Meaning |
| --- | ---: | --- |
| `position_tolerance_m` | 0.005 | Measured tool translation tolerance |
| `orientation_tolerance_rad` | 0.05 | Measured shortest quaternion-angle tolerance, at most pi |
| `terminal_joint_velocity_tolerance` | 0.01 | Absolute velocity tolerance on every granted arm joint, in SI units/s |
| `max_steps` | 1000 | Maximum capture/solve iterations, 1–100000 |

Tolerances must be finite and positive. Every iteration requires measured joint
positions and velocities, a newer state revision, and FK in the same world frame.
Intermediate references advance when both pose errors satisfy their tolerances;
the final reference additionally requires settled joint velocities. Identical
adjacent references can be consumed from one observation. An unreached reference
cannot be skipped. A predicted command or cuRobo's `success` flag never completes
the Motion by itself.

Each V2 solve returns a four-command execution window. Mission prepends the
captured joint state, retains the returned timestep, validates the short path,
and uses the existing one-shot planning seal to submit it. Intermediate chunks
finish at `ALL_FRAMES_APPLIED`, without requiring controller convergence at every
waypoint. The next solve uses a new capture. This is bounded sequential control;
capture, revalidation and scheduling can introduce gaps between windows. It does
not promise a fixed real-time control frequency or uninterrupted velocity.

The entire Motion shares `motion_timeout_s`; each solve also consumes its step
budget. Infeasible commands, changed frame/backend/path/policy, stale state,
locked-joint changes, unsupported geometry, or rejected authority fail explicitly.
Cancellation drains submitted control and closes the path's MPC session. Progress
events use `mission.pose_path.progress` with waypoint index, waypoint count,
iteration count and terminal convergence. The normal Motion completion event is
emitted only after measured terminal convergence.

The first implementation requires a cuRobo profile, one configured tool, and a
fixed planning carrier. Existing model alignment, world capture and control-rate
checks still apply. V2 uses L-BFGS (`mpc_use_mppi: false`,
`mpc_use_lbfgs: true`); V1 MPPI selection and custom V1 retry counts are rejected.
`interpolation_dt` is the MPC command timestep, with four interpolation steps.
The existing cuRobo attachment restriction also applies to MPC. This Motion does
not introduce contact exclusions, force control, moving-frame replanning, a door
angle monitor, or a guarantee about the path between references. Door success
belongs in the Action/Blueprint's evaluation logic.

The implementation has simulator-free contract tests and a real CUDA V2 test for
command-window generation, retargeting and collision-world updates. Physical door
execution and end-to-end latency require acceptance on the intended robot/scene.
