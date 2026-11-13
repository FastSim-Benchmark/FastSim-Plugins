"""Plan the complete retained-grasp opening before one continuous submission."""

import asyncio
from contextlib import AsyncExitStack
from dataclasses import replace
import math
import numpy as np


async def run_single_door_full_trajectory(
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
    from . import plugin as p
    from .task.motions.full_door_trajectory import build_full_door_plan

    if not execution.single_grasp_tracking or motion.secondary_ee is not None:
        raise p.PluginContractError("whole trajectory requires one retained grasp")
    if host._external_door_release(motion) is not None:
        raise p.PluginContractError("whole trajectory does not support external release")
    clock = host._physical_joint_clock()
    period = host._select_continuous_entry_reference_period(
        1.0 / 30.0,
        physics_hz=clock.physics_hz,
        rate_policy=clock.rate_policy,
        max_command_rate_hz=target.descriptor.max_command_rate_hz,
    )
    limits = {} if declaration.robot_model is None else declaration.robot_model.limits
    basis = initial_state
    from .task.motions.single_grasp_acceptance import SingleGraspMonitor
    from ._door_observed_submission import observed_submission
    monitor = await host._run_retained_thread(
        f"whole-door-guard-start:{ordinal}", SingleGraspMonitor, execution, basis)
    view0 = initial_revalidation.validated_at
    identity = (view0.run_id, view0.generation, view0.plan_digest)
    host._publish(
        "mission.revolute_door.execution_selected",
        {
            "ordinal": ordinal,
            "mode": "full_trajectory",
            "requested_duration_s": config.full_trajectory_duration_s,
            "knots": config.full_trajectory_knots,
        },
    )
    plan = await host._run_retained_thread(
        f"whole-door-plan:{ordinal}",
        build_full_door_plan,
        execution,
        basis,
        capture.swept_obstacle_names,
        period,
        limits,
    )
    host._publish("mission.revolute_door.full_plan", {"ordinal": ordinal, **plan.diagnostics})
    door_entity = host._pose_entity_ids[motion.door.object]
    # Planning may take seconds: fresh authority is mandatory after it finishes.
    async with AsyncExitStack() as resources:
        fresh = await host._capture_wholebody_step(
            capture=capture,
            target_entity_id=target.entity_id,
            door_entity_id=door_entity,
            resources=resources,
            robot_collision_exempt_entities=collision_exempt_entities,
        )
        view = fresh.validated_at
        if (
            (view.run_id, view.generation, view.plan_digest) != identity
            or host._session is not session
            or target.descriptor not in view.targets
            or fresh.submission is None
        ):
            raise p.PluginContractError("whole trajectory lost run/session/target authority")
        host._validate_tree_holds(view, target.entity_id, declaration.motion.lock_joints)
        state = await host._run_retained_thread(f"whole-door-fresh:{ordinal}", capture.state, view)
        if (
            abs(state.measured_angle - basis.measured_angle) > 0.002
            or max(abs(state.positions[n] - basis.positions[n]) for n in execution.robot.independent) > 0.005
        ):
            raise p.PluginContractError("robot or door moved during full trajectory planning; discard plan")
        import pinocchio as pin

        root_drift = pin.log6(basis.world_from_model.inverse() * state.world_from_model).vector
        if (
            np.linalg.norm(root_drift[:3]) > config.alignment_tolerance_m / 10
            or np.linalg.norm(root_drift[3:]) > config.alignment_tolerance_rad / 10
        ):
            raise p.PluginContractError(f"whole trajectory model frame drift exceeds budget: {root_drift.tolist()}")
        old = {o.name: o for o in basis.obstacles}
        new = {o.name: o for o in state.obstacles}
        if old.keys() != new.keys() or any(
            np.max(abs(new[n].pose.homogeneous - old[n].pose.homogeneous)) > 0.002 for n in old
        ):
            raise p.PluginContractError("scene changed during full trajectory planning; discard plan")
        references = host._control_references.positions(
            view.run_id, view.generation, session.session_id, target.entity_id
        )
        frames = []
        for t, positions in zip(plan.times, plan.positions):
            physical = capture.physical_positions(positions)
            frames.append(
                p.ControlFrame(
                    float(t), target.joint_ids, tuple(physical[n] for n in target.joint_ids), target.position_units
                )
            )
        if any(
            n in references and not math.isclose(references[n], v, abs_tol=1e-9, rel_tol=0)
            for n, v in zip(target.joint_ids, frames[0].values)
        ):
            raise p.PluginContractError("whole trajectory lost acknowledged drive baseline")
        # One final settle, never a hold between path knots.
        frames.append(
            p.ControlFrame(float(plan.times[-1] + 1.0), target.joint_ids, frames[-1].values, target.position_units)
        )
        suffix = f"{ordinal:08d}-{attempt:04d}-full"
        chunk = p.ControlChunk(
            run_id=view.run_id,
            chunk_id=f"mission-wholebody-chunk-{suffix}",
            session_id=session.session_id,
            generation=view.generation,
            dependency=fresh.result.dependency,
            observation=view.observation_ref,
            tracks=(
                p.ControlTrack(
                    track_id=f"mission-wholebody-track-{suffix}",
                    resource=p.ActuatorResource(p.EntityId(target.entity_id), p.ResourceGroupId(target.group)),
                    controller=p.ControllerId(target.controller_id),
                    command_space=p.CommandSpaceId(target.command_space_id),
                    frames=tuple(frames),
                    interpolation=p.InterpolationMode.LINEAR,
                ),
            ),
            execution=p.ChunkExecutionPolicy(completion=p.CompletionPolicy.ALL_FRAMES_APPLIED),
            provenance=p.ControlProvenance(
                producer=p.PLUGIN_ID,
                producer_version=p.PLUGIN_VERSION,
                trace_id=f"mission-wholebody-{suffix}",
                details={
                    "fastsim.mission_schema": "fastsim-mission-wholebody-control/1",
                    "fastsim.planning_dependency": fresh.provenance_details,
                    "solver_profile": motion.solver_profile,
                    "execution_mode": "full_trajectory",
                },
            ),
        )
        async def observe():
            async with AsyncExitStack() as observed_resources:
                # The guard only reads one coherent capture. Sealing a new
                # submission here would require the moving robot and door to
                # remain unchanged between two captures.
                planning = host._planning
                if planning is None or host._session is not session:
                    raise p.PluginContractError("whole trajectory guard lost planning or session authority")
                lease = await planning.capture(session_id=session.session_id, geometry=True,
                                               timeout=host._motion_timeout_s)
                heartbeat = asyncio.create_task(host._heartbeat_planning_lease(lease))
                observed_resources.push_async_callback(host._close_planning_lease, heartbeat, lease)
                observed_view = lease.view
                if ((observed_view.run_id, observed_view.generation, observed_view.plan_digest) != identity
                        or host._session is not session or target.descriptor not in observed_view.targets):
                    raise p.PluginContractError("whole trajectory guard lost run/session/target authority")
                await capture.prepare(lease)
                host._validate_tree_holds(observed_view, target.entity_id, declaration.motion.lock_joints)
                measured = await host._run_retained_thread(
                    f"whole-door-guard-state:{ordinal}", capture.grasp_observation, observed_view)
                try:
                    check = await host._run_retained_thread(
                        f"whole-door-guard:{ordinal}", monitor.observe_grasp, measured)
                except Exception as error:
                    host._publish("mission.revolute_door.full_guard_failed", {
                        "ordinal":ordinal, "sim_time_s":measured.timestamp, "error":str(error)})
                    raise
                if check is not None:
                    host._publish("mission.revolute_door.full_guard", {"ordinal":ordinal, **check})
        result = await observed_submission(
            lambda admitted: host._submit_sealed_arm_control(
                session, chunk, planning_submission=fresh.submission,
                motion_name=motion.name, on_admitted=admitted),
            observe, period / 2)

        if result.status is not p.ChunkStatus.SUCCEEDED or result.applied_frames != result.planned_frames:
            raise p.PluginContractError("whole trajectory did not apply completely")
    settle_deadline = None
    extra_holds = 0
    endpoint_hold_chunks = 0
    terminal_servo = None
    previous_positions = dict(plan.positions[-1])
    endpoint_values = frames[-1].values
    while True:
        async with AsyncExitStack() as resources:
            final = await host._capture_wholebody_step(
                capture=capture,
                target_entity_id=target.entity_id,
                door_entity_id=door_entity,
                resources=resources,
                robot_collision_exempt_entities=collision_exempt_entities,
            )
            end = await host._run_retained_thread(f"whole-door-end:{ordinal}", capture.state, final.validated_at)
            error = abs(end.measured_angle - motion.door.target_angle_rad)
            await host._run_retained_thread(f"whole-door-final-guard:{ordinal}", monitor.observe, end)
            if ((monitor.last and monitor.last["terminal_ready"])
                    or (settle_deadline is not None and end.timestamp >= settle_deadline)):
                host._publish(
                    "mission.revolute_door.full_result",
                    {
                        "ordinal": ordinal,
                        "measured_angle_rad": end.measured_angle,
                        "target_angle_rad": motion.door.target_angle_rad,
                        "error_rad": error,
                        "single_chunk": extra_holds == 0,
                        "terminal_hold_chunks": endpoint_hold_chunks,
                        "terminal_correction_chunks": extra_holds-endpoint_hold_chunks,
                        "acceptance": monitor.last,
                    },
                )
            if not monitor.last or not monitor.last["terminal_ready"]:
                if settle_deadline is None:
                    settle_deadline = end.timestamp + 10.0
                if end.timestamp >= settle_deadline:
                    raise p.PluginContractError(
                        f"full trajectory failed shared grasp/terminal acceptance after terminal feedback: {monitor.last}")
                view = final.validated_at
                if ((view.run_id, view.generation, view.plan_digest) != identity
                        or host._session is not session or target.descriptor not in view.targets
                        or final.submission is None):
                    raise p.PluginContractError("terminal hold lost run/session/target authority")
                host._validate_tree_holds(view, target.entity_id, declaration.motion.lock_joints)
                references = host._control_references.positions(
                    view.run_id, view.generation, session.session_id, target.entity_id)
                if any(n not in references or not math.isclose(references[n], v, abs_tol=1e-9, rel_tol=0)
                       for n, v in zip(target.joint_ids, endpoint_values)):
                    raise p.PluginContractError("terminal hold lost acknowledged drive endpoint")
                # The global path is complete. Only a small, freshly checked
                # terminal servo is permitted; never replan the opening arc.
                from .task.motions.full_door_terminal import FullDoorTerminalServo
                if terminal_servo is None:
                    terminal_servo = FullDoorTerminalServo(execution, previous_positions,
                                                          capture.swept_obstacle_names)
                holding = terminal_servo.should_hold_endpoint(end)
                terminal_kind = 'hold' if holding else 'servo'
                try:
                    command, correction = await host._run_retained_thread(
                        f"whole-door-terminal-{terminal_kind}:{ordinal}:{extra_holds}",
                        terminal_servo.hold_endpoint if holding else terminal_servo.step, end, previous_positions)
                except RuntimeError as hold_error:
                    if not holding or not str(hold_error).startswith((
                        'terminal correction collision validation failed:',
                        'terminal correction base/door clearance failed:',
                    )):
                        raise
                    # Reject the stationary proposal, not a potentially valid
                    # avoidance command. No rejected hold has been submitted.
                    terminal_servo.dwell_finished = True
                    holding = False
                    host._publish('mission.revolute_door.full_terminal_hold_rejected', {
                        'ordinal':ordinal, 'sim_time_s':end.timestamp, 'reason':str(hold_error)})
                    command, correction = await host._run_retained_thread(
                        f"whole-door-terminal-servo:{ordinal}:{extra_holds}",
                        terminal_servo.step, end, previous_positions)
                endpoint_hold_chunks += int(holding)
                physical = capture.physical_positions(command.positions)
                next_values = tuple(physical[n] for n in target.joint_ids)
                extra_holds += 1
                hold_frames = (
                    p.ControlFrame(0., target.joint_ids, endpoint_values, target.position_units),
                    p.ControlFrame(config.dt, target.joint_ids, next_values, target.position_units),
                )
                hold_chunk = replace(
                    chunk, chunk_id=f"{chunk.chunk_id}-settle-{extra_holds}",
                    dependency=final.result.dependency, observation=view.observation_ref,
                    tracks=(replace(chunk.tracks[0],
                                    track_id=f"{chunk.tracks[0].track_id}-settle-{extra_holds}",
                                    frames=hold_frames),),
                    provenance=replace(chunk.provenance, details={**chunk.provenance.details,
                        "fastsim.planning_dependency": final.provenance_details,
                        "terminal_correction": extra_holds}),
                )
                host._publish("mission.revolute_door.full_terminal_correction", {
                    "ordinal": ordinal, "correction": extra_holds, "sim_time_s": end.timestamp,
                    "servo": correction,
                    "acceptance": monitor.last, "deadline_sim_s": settle_deadline})
                result = await observed_submission(
                    lambda admitted: host._submit_sealed_arm_control(
                        session, hold_chunk, planning_submission=final.submission,
                        motion_name=motion.name, on_admitted=admitted), observe, period/2)
                if result.status is not p.ChunkStatus.SUCCEEDED or result.applied_frames != result.planned_frames:
                    raise p.PluginContractError("terminal hold did not apply completely")
                endpoint_values = next_values
                previous_positions = dict(command.positions)
                continue
            values = capture.physical_positions(end.positions)
            return p._CapturedMotionOutcome(
                tuple(values[n] for n in target.joint_ids),
                final.validated_at.observation_ref,
                postprocess_payload={
                    "verification_mode": "shared_measured_grasp_angle_and_stationary_window",
                    "measured_angle_rad": end.measured_angle,
                    "target_angle_rad": motion.door.target_angle_rad,
                    "handoff_phase": "pull",
                    "secondary_error_m": None,
                    "secondary_goal_index": None,
                },
            )
