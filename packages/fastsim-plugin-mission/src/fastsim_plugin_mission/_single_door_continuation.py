"""Finite, checked position tails with authority-verified position/velocity joins.

One active trajectory and at most one future replacement are owned here. A
replacement cannot start late or survive the loss of its named predecessor.
QP dt and its smoothing weight are unchanged; all future states remain proposals.
"""

from __future__ import annotations

import asyncio
import math
import time
from contextlib import AsyncExitStack, suppress
from copy import deepcopy
from dataclasses import dataclass
from typing import Any

import numpy as np


@dataclass
class Packet:
    validation: Any
    state: Any
    command: Any
    checkpoint: Any
    positions: tuple[dict[str, float], ...]
    velocities: tuple[Any, ...]
    diagnostics: dict[str, Any]
    resources: AsyncExitStack
    chunk: Any = None
    submission: Any = None
    start_s: float | None = None


class _ContinuationRejected(RuntimeError):
    def __init__(self, reason, checkpoint):
        super().__init__(reason)
        self.checkpoint = checkpoint


def velocity_profile(initial, target, main_steps, tail_steps):
    """First outgoing interval equals the incoming velocity; end at rest."""
    if main_steps < 2 or tail_steps < 0:
        raise ValueError("continuation needs at least two main control intervals")
    return tuple((1 - u) * initial + u * target for u in np.linspace(0.0, 1.0, main_steps)) + (
        (target.copy(),) * tail_steps + (target.copy(), 0.5 * target, np.zeros_like(target))
    )


async def run_single_door_continuation(
    host,
    *,
    execution,
    capture,
    target,
    motion,
    declaration,
    config,
    session,
    ordinal,
    attempt,
    initial_revalidation,
    initial_state,
    initial_resources,
    step_budget,
    collision_exempt_entities,
):
    import pinocchio as pin
    from fastsim.control import (
        ActuatorResource,
        ChunkExecutionPolicy,
        ChunkStartMode,
        ChunkStatus,
        ChunkTiming,
        CommandSpaceId,
        CompletionPolicy,
        ControlChunk,
        ControlFrame,
        ControllerId,
        ControlProvenance,
        ControlTrack,
        InterpolationMode,
        ResourceGroupId,
    )

    from . import plugin as p
    from .task.motions.bounded_frame_plan import BoundedFramePlanner
    from .task.unisolver.wholebody import WholeBodyCommand

    if not execution.single_grasp_tracking or motion.secondary_ee is not None or host._external_door_release(motion):
        raise p.PluginContractError("short continuation requires one retained grasp")
    clock = host._physical_joint_clock()
    hz = clock.physics_hz
    rate = target.descriptor.max_command_rate_hz
    if hz is None or clock.rate_policy != "exact":
        raise p.PluginContractError("short continuation requires the exact physical clock")
    tick_stride = math.ceil(hz / rate - 1e-12)
    period = tick_stride / hz
    main_steps = round(config.dt / period)
    tail_steps = round(config.continuation_horizon_s / period)
    if (
        main_steps < 2
        or tail_steps < 1
        or not math.isclose(main_steps * period, config.dt, abs_tol=1e-10)
        or not math.isclose(tail_steps * period, config.continuation_horizon_s, abs_tol=1e-10)
    ):
        raise p.PluginContractError("continuation dt and horizon must fit the unchanged control grid")
    cut_index = main_steps + tail_steps
    identity = (
        initial_revalidation.validated_at.run_id,
        initial_revalidation.validated_at.generation,
        initial_revalidation.validated_at.plan_digest,
    )
    planner = BoundedFramePlanner(execution.robot, execution._prepared_solver, config)
    active = None
    candidate = None
    sequence = 0
    recoveries = 0
    prefetched_capture = None
    owned = []

    def check(view):
        if (
            host._session is not session
            or (host._run_id, host._plan_digest) != (view.run_id, view.plan_digest)
            or (view.run_id, view.generation, view.plan_digest) != identity
            or target.descriptor not in view.targets
        ):
            raise p.PluginContractError("continuation lost Run/session/generation/target identity")

    def build(state, start, velocity):
        checkpoint = execution._checkpoint_single_command()
        if start is not None:
            execution.command_q = execution.robot.configuration(start)
            execution.solver.restore_command_history(velocity)
        previous = dict(start or execution._initial_command_positions or state.positions)
        command = execution.step(state, close_on_done=False)
        if not isinstance(command, WholeBodyCommand):
            raise p.PluginContractError("unsupported continuation outcome")
        if command.done:
            return command, checkpoint, (), (), deepcopy(execution.diagnostics)
        model_positions = execution._captured_model_positions(state)[0]
        for name in execution._passive_joints:
            previous[name] = model_positions[name]
        q0 = execution.robot.configuration(previous)
        q1 = execution.robot.configuration(command.positions)
        desired = pin.difference(execution.robot.model, q0, q1) / config.dt
        initial = np.zeros_like(desired) if velocity is None else velocity.copy()
        for name in execution._held_positions:
            joint = execution.robot.model.joints[execution.robot.model.getJointId(name)]
            initial[joint.idx_v : joint.idx_v + joint.nv] = 0.0
            desired[joint.idx_v : joint.idx_v + joint.nv] = 0.0
        # Extra progression stops near the existing terminal zone. The QP and
        # its original measured completion tolerance still own the actual goal.
        hold = bool(execution.diagnostics.get("single_terminal_hold"))
        remaining = abs(motion.door.target_angle_rad - state.measured_angle)
        speeds = list(velocity_profile(initial, desired, main_steps, 0)[:main_steps])
        main_q = q0.copy()
        for velocity_step in speeds:
            main_q = pin.integrate(execution.robot.model, main_q, velocity_step * period)
        execution.robot.update(main_q)
        main_pose = execution.robot.pose(motion.ee).copy()
        trial = pin.integrate(execution.robot.model, main_q, desired * config.continuation_horizon_s)
        execution.robot.update(trial)
        trial_pose = execution.robot.pose(motion.ee).copy()
        axis = state.world_from_model.rotation.T @ state.hinge_axis
        origin = (state.world_from_model.inverse() * state.hinge_pose).translation
        a = main_pose.translation - origin
        b = trial_pose.translation - origin
        ar = a - axis * float(axis @ a)
        br = b - axis * float(axis @ b)
        angle = math.atan2(float(axis @ np.cross(ar, br)), float(ar @ br))
        tail_allowed = (
            not hold
            and remaining > math.radians(1.0)
            and execution.goal.direction * angle >= -1e-9
            and abs(np.linalg.norm(ar) - np.linalg.norm(br)) <= config.alignment_tolerance_m
            and abs(float(axis @ (b - a))) <= config.alignment_tolerance_m
            and np.linalg.norm(pin.log3(main_pose.rotation.T @ trial_pose.rotation)) <= config.alignment_tolerance_rad
        )
        tail_target = desired if tail_allowed else np.zeros_like(desired)
        if tail_allowed:
            speeds.extend(desired.copy() for _ in range(tail_steps))
        else:
            speeds.extend(0.5 * desired if i == 0 else np.zeros_like(desired) for i in range(tail_steps))
        speeds.extend((tail_target.copy(), 0.5 * tail_target, np.zeros_like(desired)))
        # Reserve enough room to brake at the named cut. New QP velocity may
        # be reduced to preserve existing joint limits; incoming velocity cannot
        # be rewritten because it is owned by the predecessor.
        original_desired = desired.copy()
        for scale in (1.0, 0.5, 0.25, 0.125, 0.0625, 0.0):
            candidate_desired = scale * original_desired
            trial_speeds = list(velocity_profile(initial, candidate_desired, main_steps, 0)[:main_steps])
            if tail_allowed:
                trial_speeds.extend(candidate_desired.copy() for _ in range(tail_steps))
            else:
                trial_speeds.extend(
                    0.5 * candidate_desired if i == 0 else np.zeros_like(desired) for i in range(tail_steps)
                )
            braking_target = candidate_desired if tail_allowed else np.zeros_like(desired)
            trial_speeds.extend((braking_target.copy(), 0.5 * braking_target, np.zeros_like(desired)))
            q = q0.copy()
            knots = [q.copy()]
            failure = None
            for v in trial_speeds:
                q = pin.integrate(execution.robot.model, q, v * period)
                knots.append(q.copy())
                failure = planner.joint_limit_status(q)
                if failure:
                    break
            if failure is None:
                speeds = trial_speeds
                break
        else:
            raise _ContinuationRejected(
                "continuation has no joint-limit-safe braking path: " + str(failure), checkpoint
            )
        positions = [execution._command_positions(q, state) for q in knots]
        held = {n: positions[0][n] for n in execution._held_positions}
        base = execution.robot.configuration(model_positions)
        future_delay = 0.0 if active is None else max(0.0, active.start_s + cut_index * period - state.timestamp)
        try:
            from ._continuation_geometry import path_samples, validate_samples

            if any(np.any(np.abs(v) > execution.solver.solver.vmax + 1e-8) for v in speeds):
                raise p.PluginContractError("continuation exceeds an existing joint velocity limit")
            samples = path_samples(execution.robot, knots, speeds, period, future_delay, planner.collision_joint_step)
            checked = len(samples)
            failure, narrow_checks = validate_samples(planner, samples, state.obstacles, held)
            if failure:
                raise _ContinuationRejected(
                    "continuation path rejected: " + failure + " " + str(planner._continuation_collision_detail),
                    checkpoint,
                )
        finally:
            execution.robot.update(base)
        diagnostics = deepcopy(execution.diagnostics)
        diagnostics.update(
            execution_mode="short_continuation",
            continuation_horizon_s=config.continuation_horizon_s,
            continuation_velocity_scale=scale,
            continuation_tail_allowed=bool(tail_allowed),
            continuation_collision_samples=checked,
            continuation_narrow_checks=narrow_checks,
            continuation_period_s=period,
        )
        return command, checkpoint, tuple(positions), tuple(speeds), diagnostics

    async def capture_next():
        resources = AsyncExitStack()
        try:
            validation = await host._capture_wholebody_step(
                capture=capture,
                target_entity_id=target.entity_id,
                door_entity_id=host._pose_entity_ids[motion.door.object],
                resources=resources,
                robot_collision_exempt_entities=collision_exempt_entities,
            )
            check(validation.validated_at)
            host._validate_tree_holds(validation.validated_at, target.entity_id, declaration.motion.lock_joints)
            state = await host._run_retained_thread("continuation-state", capture.state, validation.validated_at)
            return validation, state, resources
        except BaseException:
            await resources.aclose()
            raise

    async def discard_prefetch():
        nonlocal prefetched_capture
        task = prefetched_capture
        prefetched_capture = None
        if task is not None:
            task.cancel()
            try:
                _, _, resources = await task
            except asyncio.CancelledError:
                return
            await resources.aclose()

    async def prepare(start=None, velocity=None, *, initial=False):
        nonlocal prefetched_capture
        resources = initial_resources if initial else None
        try:
            started = time.perf_counter()
            if initial:
                validation, state = initial_revalidation, initial_state
            else:
                if prefetched_capture is None:
                    validation, state, resources = await capture_next()
                else:
                    task = prefetched_capture
                    prefetched_capture = None
                    validation, state, resources = await task
            check(validation.validated_at)
            def numerical_proposal():
                try:
                    return build(state, start, velocity)
                except _ContinuationRejected as rejection:
                    # A rejected proposal is an ordinary result. Letting it
                    # escape a supervised worker would revoke the plugin
                    # before the owner could finish the checked brake.
                    return rejection

            prepared = await host._run_retained_thread("continuation-prepare", numerical_proposal)
            if isinstance(prepared, _ContinuationRejected):
                raise prepared
            command, checkpoint, positions, velocities, diagnostics = prepared
            diagnostics["continuation_prepare_wall_s"] = time.perf_counter() - started
            host._publish(
                "mission.revolute_door.continuation_prepared",
                {"ordinal": ordinal, "wall_s": diagnostics["continuation_prepare_wall_s"], "done": command.done},
            )
            return Packet(validation, state, command, checkpoint, positions, velocities, diagnostics, resources)
        except BaseException:
            if resources is not None:
                await resources.aclose()
            raise

    async def admit(packet, predecessor=None):
        nonlocal sequence, prefetched_capture
        sequence += 1
        view = packet.validation.validated_at
        check(view)
        suffix = f"{ordinal:08d}-{attempt:04d}-{sequence:08d}-continuation"
        physical = [capture.physical_positions(q) for q in packet.positions]
        packet.chunk = ControlChunk(
            run_id=view.run_id,
            chunk_id="mission-wholebody-chunk-" + suffix,
            session_id=session.session_id,
            generation=view.generation,
            dependency=packet.validation.result.dependency,
            observation=view.observation_ref,
            continuation_of=None if predecessor is None else predecessor.chunk.chunk_id,
            timing=ChunkTiming()
            if predecessor is None
            else ChunkTiming(ChunkStartMode.ABSOLUTE_SIM_TIME, predecessor.start_s + cut_index * period),
            tracks=(
                ControlTrack(
                    track_id="mission-wholebody-track-" + suffix,
                    resource=ActuatorResource(p.EntityId(target.entity_id), ResourceGroupId(target.group)),
                    controller=ControllerId(target.controller_id),
                    command_space=CommandSpaceId(target.command_space_id),
                    frames=tuple(
                        ControlFrame(
                            i * period, target.joint_ids, tuple(q[n] for n in target.joint_ids), target.position_units
                        )
                        for i, q in enumerate(physical)
                    ),
                    interpolation=InterpolationMode.LINEAR,
                ),
            ),
            execution=ChunkExecutionPolicy(completion=CompletionPolicy.ALL_FRAMES_APPLIED),
            provenance=ControlProvenance(
                p.PLUGIN_ID,
                p.PLUGIN_VERSION,
                "mission-wholebody-" + suffix,
                {
                    "execution_mode": "short_continuation",
                    "fastsim.planning_dependency": packet.validation.provenance_details,
                    "solver_profile": motion.solver_profile,
                    "nominal_dt_s": config.dt,
                    "continuation_horizon_s": config.continuation_horizon_s,
                },
            ),
        )
        task = asyncio.create_task(session.submit(packet.chunk, planning_submission=packet.validation.submission))
        try:
            packet.submission = await asyncio.shield(task)
        except asyncio.CancelledError:
            with suppress(Exception):
                packet.submission = await task
                await host._cancel_and_drain_submission(session, packet.submission)
            raise
        owned.append(packet)
        try:
            await packet.submission.wait_admitted_async(host._motion_timeout_s)
        except Exception as error:
            result = await host._drain_failed_admission(packet.submission)
            if host._is_safe_freshness_retry(error, result):
                return False
            raise
        # Observation acquisition may overlap the first applied-frame receipt.
        # Numerical planning waits for that receipt and its authoritative time.
        prefetched_capture = asyncio.create_task(capture_next())
        progress = await packet.submission.execution.wait_for_applied_frames_async(1, host._motion_timeout_s)
        if progress.applied_frames == 0:
            result = await packet.submission.wait_result_async(host._motion_timeout_s)
            if result.status in {ChunkStatus.EXPIRED, ChunkStatus.REJECTED}:
                await discard_prefetch()
                return False
            raise p.PluginContractError("continuation failed before its first applied frame")
        packet.start_s = progress.started_tick / hz
        return True

    async def finish(packet):
        result = await packet.submission.wait_result_async(host._motion_timeout_s)
        if result.status is not ChunkStatus.SUCCEEDED or result.applied_frames != result.planned_frames:
            raise p.PluginContractError("continuation did not end at its checked stopped endpoint")
        host._control_references.record(packet.chunk, result)
        await packet.resources.aclose()
        owned[:] = [item for item in owned if item is not packet]
        return result

    def publish(packet, done=None):
        cmd = packet.command
        host._publish(
            "mission.revolute_door.progress",
            {
                "ordinal": ordinal,
                "motion": motion.name,
                "control_steps": sequence,
                "measured_angle_rad": cmd.measured_angle,
                "target_angle_rad": motion.door.target_angle_rad,
                "angle_goal_reached": cmd.done if done is None else done,
                "grasp_error_m": cmd.grasp_error_m,
                "minimum_distance_m": cmd.minimum_distance if math.isfinite(cmd.minimum_distance) else None,
                "secondary_error_m": cmd.secondary_error_m,
                "secondary_goal_index": cmd.secondary_goal_index,
                "handoff_phase": cmd.phase,
                "diagnostics": packet.diagnostics,
            },
        )

    host._publish(
        "mission.revolute_door.execution_selected",
        {
            "ordinal": ordinal,
            "mode": "short_continuation",
            "dt": config.dt,
            "velocity_smoothing_scale": config.velocity_smoothing_scale,
            "control_period_s": period,
            "continuation_horizon_s": config.continuation_horizon_s,
            "brake_duration_s": 3 * period,
        },
    )
    try:
        candidate = await prepare(initial=True)
        for _ in range(step_budget):
            if candidate.command.done:
                if active is not None:
                    await finish(active)
                    execution._restore_single_command(candidate.checkpoint)
                    start = active.positions[-1]
                    active = None
                    await candidate.resources.aclose()
                    candidate = await prepare(start, np.zeros(execution.robot.model.nv))
                    continue
                publish(candidate)
                physical = capture.physical_positions(candidate.state.positions)
                cmd = candidate.command
                return p._CapturedMotionOutcome(
                    tuple(physical[n] for n in target.joint_ids),
                    candidate.validation.validated_at.observation_ref,
                    postprocess_payload={
                        "verification_mode": "measured_door_joint_angle",
                        "measured_angle_rad": cmd.measured_angle,
                        "target_angle_rad": motion.door.target_angle_rad,
                        "secondary_error_m": cmd.secondary_error_m,
                        "secondary_goal_index": cmd.secondary_goal_index,
                        "handoff_phase": cmd.phase,
                    },
                )
            previous = active
            if not await admit(candidate, previous):
                recoveries += 1
                if candidate.checkpoint is None:
                    raise p._WholeBodyStartStale(p.PlanningCaptureError("CAPTURE_STALE", "continuation start stale"))
                if recoveries > p._CAPTURE_STALE_RETRY_LIMIT:
                    raise p.PluginContractError("continuation retry budget exhausted")
                if previous is not None:
                    await finish(previous)
                execution._restore_single_command(candidate.checkpoint)
                start = previous.positions[-1] if previous is not None else candidate.positions[0]
                active = None
                host._publish(
                    "mission.revolute_door.continuation_fallback",
                    {
                        "ordinal": ordinal,
                        "reason": "new_chunk_zero_applied",
                        "recovery": recoveries,
                        "next": "checked_brake_then_fresh_capture",
                    },
                )
                owned[:] = [item for item in owned if item is not candidate]
                await candidate.resources.aclose()
                candidate = None
                candidate = await prepare(start, np.zeros(execution.robot.model.nv))
                continue
            if previous is not None:
                result = await previous.submission.wait_result_async(host._motion_timeout_s)
                if (
                    result.status is not ChunkStatus.PREEMPTED
                    or result.diagnostics.get("by_chunk_id") != candidate.chunk.chunk_id
                ):
                    raise p.PluginContractError("continuation predecessor lacks exact replacement acknowledgment")
                host._publish(
                    "mission.revolute_door.continuation_join",
                    {
                        "ordinal": ordinal,
                        "previous_chunk": previous.chunk.chunk_id,
                        "next_chunk": candidate.chunk.chunk_id,
                        "start_sim_time_s": candidate.start_s,
                        "position_velocity_verified_by_authority": True,
                    },
                )
                await previous.resources.aclose()
                owned[:] = [item for item in owned if item is not previous]
            active = candidate
            candidate = None
            recoveries = 0
            publish(active, False)
            try:
                candidate = await prepare(active.positions[cut_index], active.velocities[cut_index - 1])
            except _ContinuationRejected as error:
                # No candidate was submitted; retain the already checked old
                # braking endpoint and obtain a fresh observation from rest.
                await finish(active)
                execution._restore_single_command(error.checkpoint)
                start = active.positions[-1]
                active = None
                host._publish(
                    "mission.revolute_door.continuation_fallback",
                    {"ordinal": ordinal, "reason": str(error), "next": "checked_brake_then_fresh_capture"},
                )
                candidate = await prepare(start, np.zeros(execution.robot.model.nv))
        raise p.PluginContractError("continuation exhausted its original command budget")
    finally:
        try:
            await discard_prefetch()
        finally:
            for packet in reversed(owned):
                if packet.submission is not None and not packet.submission.execution.done:
                    await host._cancel_and_drain_submission(session, packet.submission)
                    host._control_references.invalidate(packet.chunk)
                await packet.resources.aclose()
            if candidate is not None:
                await candidate.resources.aclose()
