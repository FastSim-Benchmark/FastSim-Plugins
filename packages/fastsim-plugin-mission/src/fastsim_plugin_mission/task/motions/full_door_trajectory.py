"""Whole-horizon sparse SQP for a retained grasp, then smooth global retiming.

All free joint coordinates at all arc knots are optimized together. Native
signed-distance inequalities actively repair the whole path before unchanged
dense playback checks. This remains a kinematic, not contact-dynamics, plan.
"""

from __future__ import annotations

from dataclasses import dataclass, replace
from collections.abc import Mapping
import math
import time
import numpy as np


@dataclass
class FullDoorPlan:
    times: np.ndarray
    positions: tuple[dict[str, float], ...]
    angles: np.ndarray
    diagnostics: dict


def smooth_progress(u):
    u = np.asarray(u)
    return 10 * u**3 - 15 * u**4 + 6 * u**5


def bounded_collision_step(P, g, lo, hi, C, collision_lower):
    """Try the hard QP, then restore infeasible collision rows within the box.

    Elastic variables are confined to already violated rows and cannot exceed
    the current linearized violation. They are optimization state only: the
    outer SQP convergence and native playback validation still require clearance.
    """
    import osqp
    from scipy import sparse

    n, m = len(g), C.shape[0]
    def solve(P, q, A, lower, upper):
        qp = osqp.OSQP()
        qp.setup(P=sparse.triu(P, format='csc'), q=q, A=A, l=lower, u=upper,
                 verbose=False, eps_abs=1e-6, eps_rel=1e-6,
                 max_iter=30000, polishing=True)
        return qp.solve()

    result = solve(P, g, sparse.vstack([sparse.eye(n, format='csc'), C], format='csc'),
                   np.r_[lo, collision_lower], np.r_[hi, np.full(m, np.inf)])
    if result.info.status_val in (1, 2) and result.x is not None:
        return result.x, None
    if result.info.status_val not in (3, 4) or not m:
        raise RuntimeError('whole-horizon QP failed: ' + result.info.status)
    hard_status = result.info.status
    elastic_P = sparse.block_diag([P, 1e-4*sparse.eye(m)], format='csc')
    A = sparse.bmat([[sparse.eye(n), None], [C, sparse.eye(m)],
                     [None, sparse.eye(m)]], format='csc')
    result = solve(elastic_P, np.r_[g, np.full(m, 10.0)], A,
                   np.r_[lo, collision_lower, np.zeros(m)],
                   np.r_[hi, np.full(m, np.inf), np.maximum(collision_lower, 0.0)])
    if result.info.status_val not in (1, 2) or result.x is None:
        raise RuntimeError('whole-horizon feasibility restoration failed: ' + result.info.status)
    step, slack = result.x[:n], result.x[n:]
    if not np.isfinite(result.x).all():
        raise RuntimeError('Nonfinite whole-horizon feasibility restoration')
    return step, {'hard_status': hard_status,
                  'initial_maximum_violation_m': float(max(0.0, np.max(collision_lower))),
                  'linearized_remaining_violation_m': float(max(0.0, np.max(collision_lower-C@step))),
                  'maximum_elastic_slack_m': float(max(0.0, np.max(slack)))}


def build_full_door_plan(execution, state, swept_names, period_s, limits):
    import pinocchio as pin
    from scipy import sparse
    from scipy.interpolate import PchipInterpolator
    from .joint_policy import resolve_joint_policy
    from .bounded_frame_plan import BoundedFramePlanner
    from ..._continuation_geometry import SampleValidationContext
    from .whole_path_collision import WholePathCollision

    started = time.perf_counter()
    moving = set(swept_names)
    # These experiments plan against a captured environment snapshot. Small
    # non-door velocities are not an additional success/rejection criterion.
    # All captured obstacle meshes still participate in full-path validation.
    robot, config, motion = execution.robot, execution.config, execution.motion
    model = robot.model
    measured, _, _ = execution._captured_model_positions(state)
    baseline = dict(measured)
    if execution._initial_command_positions is not None:
        baseline.update(execution._initial_command_positions)
    baseline = {n: baseline[n] for n in robot.independent}
    q0 = robot.configuration(baseline)
    policy = resolve_joint_policy(
        baseline,
        configured_locks=tuple(config.held_joints),
        free_joints=motion.free_joints,
        unspecified_joints=motion.unspecified_joints,
    )
    held = dict(policy.held_positions)
    names = tuple(n for n in robot.independent if n not in held)
    joints = [model.joints[model.getJointId(n)] for n in names]
    if not names or any(j.nq != 1 for j in joints):
        raise ValueError("whole trajectory requires scalar free joints")
    if any(model.effortLimit[j.idx_v] <= 0 for j in joints):
        raise ValueError("whole trajectory cannot move passive joints")
    qi, vi = [j.idx_q for j in joints], [j.idx_v for j in joints]
    N, d = config.full_trajectory_knots, len(names)
    start = q0[qi].copy()
    low, high = model.lowerPositionLimit[qi], model.upperPositionLimit[qi]
    if np.any(start < low) or np.any(start > high):
        raise ValueError("whole trajectory baseline is outside joint limits")
    robot.update(q0)
    anchor = robot.pose(motion.ee)
    hinge = state.world_from_model.inverse() * state.hinge_pose
    axis = state.world_from_model.rotation.T @ state.hinge_axis
    if not np.isclose(np.linalg.norm(axis), 1):
        raise ValueError("invalid hinge axis")
    arc = motion.door.target_angle_rad - state.measured_angle
    if abs(arc) < 1e-5:
        raise ValueError("whole trajectory needs nonzero door motion")
    grid = np.linspace(0, 1, N)

    def swing(a):
        R = pin.exp3(axis * a)
        return pin.SE3(R, hinge.translation - R @ hinge.translation)

    goals = [swing(a * arc) * anchor for a in grid]
    frame = model.getFrameId(motion.ee)
    # Motion preferences and soft configuration references serve distinct roles.
    # The posture term is an average over the complete arc, independent of knot
    # count. It never locks a waist/base joint or replaces geometric validation.
    from .full_trajectory_cost import trajectory_objective
    posture_weights = config.full_trajectory_posture_weights
    unknown_posture = set(posture_weights) - set(robot.independent)
    if unknown_posture:
        raise ValueError(f"Unknown posture joints: {sorted(unknown_posture)}")
    H, posture_linear = trajectory_objective(names, start, N, config.joint_motion, posture_weights)
    planner = BoundedFramePlanner(robot, execution._prepared_solver, config)
    if not moving or not any(o.name in moving for o in state.obstacles):
        raise ValueError("full trajectory requires captured door subtree geometry")
    avoidance = WholePathCollision(planner, state.obstacles, moving, swing, arc, q0, qi, vi)
    X = np.tile(start, (N, 1))
    residual_history, collision_history = [], []
    iterations = {'nominal': 0, 'collision': 0}
    restoration_history = []
    convergence_fallbacks = []
    for phase in ['nominal', 'collision']:
        for iteration in range(80):
            blocks = []
            errors = []
            for i in range(N):
                q = q0.copy()
                q[qi] = X[i]
                pin.computeJointJacobians(model, robot.data, q)
                pin.updateFramePlacements(model, robot.data)
                current = robot.data.oMf[frame]
                delta = goals[i].inverse() * current
                error = pin.log6(delta).vector
                J = pin.Jlog6(delta) @ pin.getFrameJacobian(model, robot.data, frame, pin.LOCAL)[:, vi]
                blocks.append(sparse.csc_matrix(J))
                errors.append(error)
            err = np.asarray(errors)
            residual_history.append(float(np.max(np.abs(err))))
            # Fixed first configuration; its task equation is redundant and omitted.
            lo = np.maximum(np.tile(low, N) - X.ravel(), -0.12)
            hi = np.minimum(np.tile(high, N) - X.ravel(), 0.12)
            lo[:d] = hi[:d] = 0
            # Permit temporary task slack during trust-region steps through a high
            # penalty least-squares term, avoiding infeasible far-away initial arcs.
            J = sparse.block_diag(blocks, format="csc")[6:]
            e = err.ravel()[6:]
            penalty = 1e5
            P = H / penalty + (J.T @ J)
            g = (H @ X.ravel() + posture_linear) / penalty + (J.T @ e)
            C = sparse.csc_matrix((0, N*d)); collision_lower = np.empty(0)
            violation = 0.0
            if phase == 'collision':
                C, collision_lower, violation, closest = avoidance.linearize(X, grid)
                collision_history.append({'iteration':iteration, 'violation_m':violation, 'closest':closest, 'rows':C.shape[0]})
                if iteration == 0 and violation <= 1e-6:
                    break  # The nominal whole trajectory already has enough clearance.
            solution, restoration = bounded_collision_step(P, g, lo, hi, C, collision_lower)
            if restoration is not None:
                restoration_history.append({'iteration': iteration, **restoration})
            step = solution.reshape(N, d)
            iterations[phase] += 1
            X = np.clip(X + step, low, high)
            X[0] = start
            if residual_history[-1] < 2e-5 and np.max(np.abs(step)) < 1e-4 and violation <= 1e-6:
                break
        else:
            # Assess the updated trajectory, not the previous linearization.
            actual_errors = []
            for i in range(N):
                q = q0.copy()
                q[qi] = X[i]
                robot.update(q)
                actual_errors.append(pin.log6(goals[i].inverse()*robot.pose(motion.ee)).vector)
            if phase == 'collision':
                _, _, violation, _ = avoidance.linearize(X, grid)
            # Exhausting an optimizer budget is not proof of infeasibility.
            # Keep the current candidate trajectory and let the complete
            # interpolation, grasp, joint/rate and collision checks below decide.
            convergence_fallbacks.append({
                'phase': phase, 'reason': 'iteration_budget_reached_dense_validation_required',
                'position_residual_m': float(np.max(np.linalg.norm(np.asarray(actual_errors)[:, :3], axis=1))),
                'rotation_residual_rad': float(np.max(np.linalg.norm(np.asarray(actual_errors)[:, 3:], axis=1))),
                'clearance_violation_m': float(violation),
            })
    spline = PchipInterpolator(grid, X, axis=0)
    duration = config.full_trajectory_duration_s
    vmax = np.array(
        [
            min(
                execution._planning_velocity_limits.get(n, math.inf),
                config.joint_motion.get(n, {}).get("speed_limit", math.inf),
                model.velocityLimit[j.idx_v],
            )
            for n, j in zip(names, joints)
        ]
    )

    def bound(kind, default):
        v = limits.get(kind, default)
        return np.array([v.get(n, default) if isinstance(v, Mapping) else v for n in names], dtype=float)

    amax, jmax = bound("acceleration", 4.0), bound("jerk", 60.0)
    for _ in range(12):
        ticks = math.ceil(duration / period_s)
        duration = ticks * period_s
        t = np.arange(ticks + 1) * period_s
        progress = smooth_progress(t / duration)
        values = spline(progress)
        values[0] = start
        vel = np.diff(values, axis=0) / period_s
        acc = np.diff(vel, axis=0) / period_s
        jerk = np.diff(acc, axis=0) / period_s
        ratio = max(
            1.0,
            float(np.max(abs(vel) / vmax)),
            float(np.sqrt(np.max(abs(acc) / amax))),
            float(np.cbrt(np.max(abs(jerk) / jmax))),
        )
        if ratio <= 1.0 + 1e-6:
            break
        duration *= ratio * 1.02
    if duration > 120 or ratio > 1.0 + 1e-6:
        raise RuntimeError("full trajectory exceeds timing/derivative budget")
    position_error = rotation_error = 0.0
    checks = 0
    samples = 0
    positions = []
    # Check the actual linear playback, at every physics half-control tick and
    # further subdivide large joint/door increments. Door geometry uses an exact
    # hinge rotation, never a linear extrapolation of its translation.
    frozen_obstacles = tuple(
        replace(o, linear_velocity=np.zeros(3), angular_velocity=np.zeros(3))
        for o in state.obstacles
    )
    validation = SampleValidationContext(planner, frozen_obstacles)
    moving_indices = tuple(i for i, o in enumerate(frozen_obstacles) if o.name in moving)
    last_q = None
    last_s = 0.0
    for i, (value, s) in enumerate(zip(values, progress)):
        q = q0.copy()
        q[qi] = value
        segments = (
            1
            if last_q is None
            else max(2, math.ceil(np.max(abs(q - last_q)) / 0.005), math.ceil(abs(s - last_s) * abs(arc) / 0.005))
        )
        for part in range(1, segments + 1):
            f = part / segments
            sample = q if last_q is None else last_q + (q - last_q) * f
            ss = s if last_q is None else last_s + (s - last_s) * f
            robot.update(sample)
            tip = robot.pose(motion.ee)
            goal = swing(ss * arc) * anchor
            pe = np.linalg.norm(tip.translation - goal.translation)
            re = np.linalg.norm(pin.log3(goal.rotation.T @ tip.rotation))
            position_error = max(position_error, float(pe))
            rotation_error = max(rotation_error, float(re))
            if pe > config.alignment_tolerance_m or re > config.alignment_tolerance_rad:
                raise RuntimeError(f"whole trajectory grasp residual {pe} m, {re} rad")
            transform = swing(ss * arc)
            pose_updates = {i: transform * frozen_obstacles[i].pose for i in moving_indices}
            failure, count = validation.validate([(sample, 0.0)], held, pose_updates=pose_updates)
            checks += count
            samples += 1
            if failure:
                raise RuntimeError(
                    f"whole trajectory rejected at {ss:.6f}: {failure}; {planner._continuation_collision_detail}"
                )
        positions.append(dict(state.positions) | robot.positions(q))
        last_q = q
        last_s = s
    robot.update(q0)
    diag = {
        "method": "whole_horizon_sparse_SQP_global_quintic_retiming",
        "environment_model": "captured_obstacle_snapshot",
        "non_door_velocity_rejection": False,
        "iteration_budget_is_rejection": False,
        "optimizer_residual_stop_reference": 2e-5,
        "iteration_budget_per_phase": 80,
        "knots": N,
        "posture_reference": "opening_start",
        "posture_weights": dict(posture_weights),
        "free_joints": list(names),
        "variables": N * d,
        "sqp_iterations": sum(iterations.values()),
        "sqp_iterations_by_phase": iterations,
        "collision_optimization": "native_distance_inequalities_all_knots_and_midpoints",
        "collision_optimization_history": collision_history,
        "feasibility_restoration_history": restoration_history,
        "collision_optimization_narrow_checks": avoidance.checks,
        "horizontal_base_door_constraints": avoidance.horizontal_constraints,
        "base_door_requested_clearance_m": max(config.safe_distance, 0.02),
        "residual_history": residual_history,
        "convergence_validation_candidates": convergence_fallbacks,
        "optimization_step_converged": bool(np.max(np.abs(step)) < 1e-4),
        "duration_s": duration,
        "period_s": period_s,
        "frames": len(t),
        "collision_samples": samples,
        "narrow_phase_checks": checks,
        "max_grasp_position_residual_m": position_error,
        "max_grasp_rotation_residual_rad": rotation_error,
        "velocity_limit_ratio": float(np.max(abs(vel) / vmax)),
        "acceleration_limit_ratio": float(np.max(abs(acc) / amax)),
        "jerk_limit_ratio": float(np.max(abs(jerk) / jmax)),
        "planning_wall_s": time.perf_counter() - started,
        "collision_validation": "sampled_rejection_gate",
        "dynamic_contact_constraints": False,
    }
    return FullDoorPlan(t, tuple(positions), state.measured_angle + arc * progress, diag)
