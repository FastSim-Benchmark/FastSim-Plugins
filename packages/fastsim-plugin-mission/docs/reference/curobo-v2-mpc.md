# cuRobo V2 MPC assessment

[English](curobo-v2-mpc.md) | [简体中文](curobo-v2-mpc.zh-CN.md)

Reviewed on 2026-09-05 against upstream commit
`8e734f3ced1df898990bcd92de40abce475907db` and the installed workspace fork at
`11573bfed07513c540cd1b90386333436951ea0d`. The installed distribution reports
`nvidia-curobo 0.0.post1.dev1`; the commit is the more useful version identifier.
V2 substantially changed the public API. Integration uses
`curobo.model_predictive_control`, not the removed `curobo.wrap` API.

| Capability | V2 evidence and practical boundary | Removed path executor (historical) |
| --- | --- | --- |
| Cartesian targets | Online position/orientation updates, optional IK-assisted joint targets | One tool, ordered frozen world poses |
| Joint targets | `update_goal_state`, independent tracking enable/disable | Not exposed by `pose_path` |
| Multiple tools / batches | Tool-frame goals, `max_batch_size`, `multi_env`, goal sets | Not integrated or physically validated here |
| Warm starts | Reuses the previous solution and shifts its action buffer | One retained MPC session per Motion |
| Execution outputs | Next command, short command window, and additional predicted state/action data | Submit the returned four-command window, then recapture |

These capabilities follow the [pinned MPC solver](https://github.com/NVlabs/curobo/blob/8e734f3ced1df898990bcd92de40abce475907db/curobo/_src/solver/solver_mpc.py)
and [configuration factory](https://github.com/NVlabs/curobo/blob/8e734f3ced1df898990bcd92de40abce475907db/curobo/_src/solver/solver_mpc_cfg.py).

Dynamic collision scenes and live depth/ESDF updates are supported by the library's
scene/mapping path; an application must supply current geometry and calibrated
observations. They do not infer hinge geometry or track a grasp automatically.
See the official [reactive control tutorial](https://nvlabs.github.io/curobo/latest/getting-started/reactive_control.html)
and [live mapping MPC example](https://nvlabs.github.io/curobo/latest/reference/live_volumetric_mapping_mpc.html).

The default MPC configuration uses cubic B-splines and L-BFGS. Joint-state costs
include velocity, acceleration and jerk terms. The reviewed optimizer sets its
torque-limit weight to zero; the metrics configuration is separate. Do not transfer
the library's general dynamics-aware planning claims into a claim of default MPC
torque control or door-contact enforcement. See the [optimizer configuration](https://github.com/NVlabs/curobo/blob/8e734f3ced1df898990bcd92de40abce475907db/curobo/content/configs/task/mpc/lbfgs_mpc.yml).

There is no ready-made hinge constraint, gripper-slip estimator, impedance/force
controller, friction-contact model, or door-opening success predicate in the
reviewed public MPC interface. Path sampling and measured task evaluation remain
application responsibilities. A waypoint tolerance also does not constrain the
continuous path between waypoints. `GoalToolPose` has a horizon dimension, but
this assessment does not certify arbitrary time-indexed goal trajectories through
the MPC setup/update path; the implementation uses explicit sequential retargeting.

Important observed API details:

- The local package does not export `ModelPredictiveControl` at its package root;
  import from the public `curobo.model_predictive_control` submodule.
- `setup` needs a `[batch, dof]` state. The local default state is one-dimensional.
- `interpolation_steps` must be 4. `optimization_dt` determines the command timestep.
- `optimize_next_action` can consume buffered commands before reoptimizing;
  `optimize_action_sequence` reoptimizes on each call.
- The local result sets `success` from feasibility and leaves `feasible` unset.
  Neither predicted pose error nor this flag proves measured convergence.
- Failure-deceleration generation exists, but its existence is not a certified
  physical stop or guaranteed task recovery.

Run the bounded [solver probe](../../examples/curobo_v2_mpc_probe.py):

```bash
conda run -n isaac6 python examples/curobo_v2_mpc_probe.py
```

On an RTX 5090, an empty-scene Franka probe with a 0.10 m Y target offset and 20
ideal-feedback iterations produced a `[1, 4, 7]` window at 0.02 s, approximately
10–11 ms median warm solve time across two runs, and 0.0348 m final position error. It had not
converged to 5 mm despite a true `success` field. Timing excludes initialization,
perception, scene capture, control submission and simulator dynamics; it is not
the plugin's end-to-end rate. The probe feeds commands back as ideal state and is
not physical robot or door validation.

The former PosePathMotion executor has been removed. The cuRobo MPC backend
protocols and this standalone probe remain available. Current door interaction
uses the independent [wholebody QP Motion](revolute-door-motion.md), with measured
angle completion and an optional secondary EE target. The historical integration
column above is not a description of the current door Motion.
