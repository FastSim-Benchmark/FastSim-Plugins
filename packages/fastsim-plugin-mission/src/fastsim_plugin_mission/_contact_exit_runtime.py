"""Owned Host execution of a completely planned, explicitly declared contact exit."""
from __future__ import annotations

import asyncio
import math
from contextlib import AsyncExitStack
from dataclasses import replace
from functools import partial
from typing import Any

from fastsim.control import (
    ActuatorResource,
    ChunkExecutionPolicy,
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
from fastsim.plugins import PluginContractError
from fastsim.runtime import EntityId

from ._contact_exit_capture import ContactExitCapture
from ._contract import PLUGIN_ID, PLUGIN_VERSION
from ._wholebody_fastsim import model_transform
from .task.motions.contact_exit_entry import ContactExitEntryHistory
from .task.motions.contact_exit_plan import build_contact_exit_plan
from .task.motions.contact_exit_playback import ContactExitPlayback, MeasuredReplanRequired
from .task.unisolver import Err as SolverErr
from .task.unisolver import FrameId, RobotRootState
from .task.unisolver import Pose as SolverPose
from .task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig


def physical_command(capture: Any, q: Any, state: Any) -> dict[str, float]:
    """Keep the measured winding before converting the local planar anchor."""
    values = capture.robot.positions(q)
    for name in capture.robot.independent:
        joint = capture.robot.model.joints[capture.robot.model.getJointId(name)]
        if joint.nq == 2:
            values[name] += 2*math.pi*round((state.positions[name]-values[name])/(2*math.pi))
    return dict(capture.physical_positions(values))


async def run_contact_exit(host: Any, *, target: Any, motion: Any, ordinal: int,
                           pose_candidates: tuple[Any, ...]) -> Any:
    # Import the Host-owned constructors only here; numerical modules never
    # receive a control session, sealed submission or backend-native handle.
    import numpy as np
    import pinocchio as pin

    from .plugin import _CAPTURE_STALE_RETRY_LIMIT, _CapturedMotionOutcome, _UnappliedSealedCaptureStale


    planning, session, solvers = host._planning, host._session, host._solver_session
    if planning is None or session is None or solvers is None or motion.contact_exit is None:
        raise PluginContractError("contact exit requires owned planning, control and numerical services")
    if len(pose_candidates) != 1:
        raise PluginContractError("contact exit requires exactly one frozen pose candidate")
    declaration = host._motion_solver(motion)
    if (not isinstance(declaration.config, WholeBodyQPConfig) or declaration.motion is None
            or declaration.robot_model is None or declaration.robot_reference_link is None):
        raise PluginContractError("contact exit requires a complete QP robot and motion declaration")
    backend = solvers.wholebody_backend(motion.solver_profile)
    if isinstance(backend, SolverErr):
        raise PluginContractError(backend.error.message)
    config = replace(
        declaration.config, held_joints=declaration.motion.lock_joints,
        joint_motion={name: {**dict(declaration.config.joint_motion.get(name, {})), "speed_limit": speed}
                      for name, speed in declaration.motion.limits['velocity'].items()},
    )
    contact_entity = host._pose_entity_ids[motion.contact_exit.object]
    capture = await host._run_retained_thread(
        f"contact-exit-model:{ordinal}", ContactExitCapture, config, motion.contact_exit,
        target.entity_id, contact_entity, declaration.robot_reference_link,
        host._solver_carrier_for(motion.solver_profile, target),
    )
    numerical = None
    playback = None
    held = None
    identity = None
    previous_references = None
    stale_retries = 0
    measured_replans = 0
    max_measured_replans = motion.contact_exit.max_measured_replans
    entry_history = None
    replan_entry_pending = False
    began = asyncio.get_running_loop().time()
    budget = max(1, math.ceil(host._motion_timeout_s/config.dt))
    try:
        async with asyncio.timeout(host._motion_timeout_s):
            for step in range(budget+1):
                async with AsyncExitStack() as resources:
                    lease = await host._capture_robot_world_step(
                        capture=capture, target_entity_id=target.entity_id,
                        scene_entity_id=contact_entity, resources=resources,
                    )
                    view = lease.validated_at
                    current_identity = (view.run_id, view.generation, view.plan_digest,
                                        session.session_id, target.entity_id, target.joint_ids)
                    if (host._session is not session or target.descriptor not in view.targets
                            or lease.submission is None
                            or (host._run_id, host._plan_digest) != (view.run_id, view.plan_digest)):
                        raise PluginContractError("contact exit lost its exact Run, plan, grant or sealed submission")
                    if identity is None:
                        identity = current_identity
                    elif identity != current_identity:
                        raise PluginContractError("contact exit control identity changed")
                    host._validate_tree_holds(view, target.entity_id, declaration.motion.lock_joints)
                    state = await host._run_retained_thread(f"contact-exit-state:{ordinal}:{step}", capture.state, view)
                    if entry_history is not None:
                        entry_history.observe(state.q, state.sim_time_s)
                    references = host._control_references.positions(
                        view.run_id, view.generation, session.session_id, target.entity_id,
                    )
                    if previous_references is not None and any(
                        name not in references or references[name] != value
                        for name, value in previous_references.items()
                    ):
                        raise PluginContractError("contact exit lost its acknowledged drive references")
                    if playback is None:
                        numeric = declaration.motion.capture(state.positions)
                        applied = solvers.configure_motion(motion.solver_profile, numeric)
                        if isinstance(applied, SolverErr):
                            raise PluginContractError("contact exit motion admission failed: "+applied.error.message)
                        numerical = await host._run_retained_thread(
                            f"contact-exit-start:{ordinal}", backend.value.start,
                            on_cancel_result=lambda execution: execution.close(),
                        )
                        held = numeric.held_positions
                        frame = FrameId.world()
                        root = model_transform(state.root)
                        capture.robot.update(state.q)
                        ee_world = model_transform(state.root*capture.robot.pose(motion.ee))
                        goals = host._captured_world_pose_goals(
                            view, ee_world, target, motion, pose_candidates, frame,
                            RobotRootState(target.entity_id, SolverPose(frame, root.position, root.quaternion)),
                        )
                        goal = goals[0].poses[motion.ee]
                        w, x, y, z = goal.quaternion
                        world_goal = pin.SE3(pin.Quaternion(w, x, y, z).matrix(), np.asarray(goal.position))
                        limits = {**declaration.robot_model.limits, 'velocity': numeric.velocity_limits}
                        plan = await host._run_retained_thread(
                            f"contact-exit-plan:{ordinal}",
                            partial(build_contact_exit_plan, max_duration_s=host._motion_timeout_s,
                                    contact_bindings=state.contact_bindings),
                            capture.robot, numerical, config, state.q, motion.ee, state.root.inverse()*world_goal,
                            state.obstacles, state.contact_obstacle_names, motion.contact_exit.robot_frames,
                            held, limits,
                        )
                        playback = ContactExitPlayback(plan, config, held,
                                                       allow_measured_replan=max_measured_replans > 0)
                        if max_measured_replans:
                            entry_history = ContactExitEntryHistory(capture.robot, config.dt, limits, held)
                            entry_history.observe(state.q, state.sim_time_s)
                        host._publish('mission.contact_exit.planned', {
                            'ordinal': ordinal, 'motion': motion.name, 'capture_id': view.capture_id,
                            'collision_samples': plan.rollout.collision_samples,
                            'full_path_planned': True, 'maximum_penetration_m': .002,
                        })
                        # Planning may have taken time. No C0 reference is ever
                        # sent with this old lease; next loop acquires fresh C1.
                        previous_references = {n: references[n] for n in target.joint_ids if n in references}
                        continue
                    try:
                        command = await host._run_retained_thread(
                            f"contact-exit-propose:{ordinal}:{step}", playback.propose, state,
                        )
                    except MeasuredReplanRequired:
                        if measured_replans >= max_measured_replans:
                            raise
                        if entry_history is None or held is None:
                            raise PluginContractError('contact exit replan omitted its entry history') from None
                        measured_replans += 1
                        remaining = host._motion_timeout_s-(asyncio.get_running_loop().time()-began)
                        if remaining <= 0.:
                            raise PluginContractError('contact exit replan exhausted its time budget') from None
                        # propose restored its unsent transaction. The persistent
                        # measured guard already accepted this exact capture;
                        # all previous submitted chunks have complete ACKs.
                        measured_positions = capture.robot.positions(state.q)
                        replan_held = {name: measured_positions[name] for name in held}
                        replacement = await host._run_retained_thread(
                            f"contact-exit-replan:{ordinal}:{step}",
                            partial(build_contact_exit_plan, max_duration_s=remaining,
                                    contact_bindings=state.contact_bindings,
                                    measured_guard=playback.measured_guard),
                            capture.robot, numerical, config, state.q, motion.ee,
                            state.root.inverse()*world_goal, state.obstacles, state.contact_obstacle_names,
                            motion.contact_exit.robot_frames, replan_held, limits,
                        )
                        entry_history.validate(replacement.timed)
                        playback.replace_measured_plan(replacement)
                        replan_entry_pending = True
                        host._publish('mission.contact_exit.replanned', {
                            'ordinal': ordinal, 'motion': motion.name, 'capture_id': view.capture_id,
                            'measured_replans': measured_replans, 'full_path_planned': True,
                        })
                        # Replanning never authorizes a command with this old
                        # lease. Next iteration recaptures, checks identity,
                        # history and reference continuity, and seals anew.
                        continue
                    physical_state = capture.physical_positions(state.positions)
                    if command is None:
                        return _CapturedMotionOutcome(
                            tuple(physical_state[name] for name in target.joint_ids), view.observation_ref,
                            postprocess_payload={'verification_mode': 'measured_contact_exit',
                                                 'position_error_m': playback.position_error_m,
                                                 'rotation_error_rad': playback.rotation_error_rad,
                                                 'all_declared_contacts_clear': True},
                        )
                    if step == budget:
                        raise PluginContractError("contact exit exhausted its command budget")
                    positions = physical_command(capture, command, state)
                    reference_values = {n: references.get(n, physical_state[n]) for n in target.joint_ids}
                    if any(abs(positions[n]-reference_values[n]) > numeric.velocity_limits[n]*config.dt+1e-10
                           for n in target.joint_ids if n in numeric.velocity_limits):
                        raise PluginContractError("contact exit reference increment exceeds its admitted velocity")
                    reference_q = capture.robot.configuration(capture.solver_positions(
                        {**physical_state, **reference_values},
                    ))
                    if replan_entry_pending:
                        if entry_history is None:
                            raise PluginContractError('contact exit replan lost its entry history')
                        entry_history.validate(playback.plan.timed)
                    measured_positions = capture.robot.positions(state.q)
                    if held is None:
                        raise PluginContractError('contact exit omitted its admitted held joints')
                    reference_holds = {name: measured_positions[name] for name in held}
                    rejected = await host._run_retained_thread(
                        f"contact-exit-reference:{ordinal}:{step}", playback._segment,
                        reference_q, command, state.obstacles, reference_holds,
                    )
                    if rejected:
                        raise PluginContractError("contact exit acknowledged reference segment rejected: "+rejected)
                    suffix = f"{ordinal:08d}-{step:08d}"
                    chunk = ControlChunk(
                        run_id=view.run_id, chunk_id='mission-contact-exit-chunk-'+suffix,
                        session_id=session.session_id, generation=view.generation,
                        dependency=lease.result.dependency, observation=view.observation_ref,
                        tracks=(ControlTrack(
                            track_id='mission-contact-exit-track-'+suffix,
                            resource=ActuatorResource(EntityId(target.entity_id), ResourceGroupId(target.group)),
                            controller=ControllerId(target.controller_id),
                            command_space=CommandSpaceId(target.command_space_id),
                            frames=(ControlFrame(0., target.joint_ids,
                                                 tuple(references.get(n, physical_state[n]) for n in target.joint_ids),
                                                 target.position_units),
                                    ControlFrame(config.dt, target.joint_ids,
                                                 tuple(positions[n] for n in target.joint_ids), target.position_units)),
                            interpolation=InterpolationMode.LINEAR,
                        ),),
                        execution=ChunkExecutionPolicy(completion=CompletionPolicy.ALL_FRAMES_APPLIED),
                        provenance=ControlProvenance(
                            producer=PLUGIN_ID, producer_version=PLUGIN_VERSION,
                            trace_id='mission-contact-exit-'+suffix,
                            details={'fastsim.mission_schema': 'fastsim-mission-contact-exit-control/1',
                                     'fastsim.planning_dependency': lease.provenance_details,
                                     'solver_profile': motion.solver_profile},
                        ),
                    )
                    try:
                        await host._submit_sealed_arm_control(session, chunk, planning_submission=lease.submission,
                                                             motion_name=motion.name)
                    except _UnappliedSealedCaptureStale:
                        # Only this Host exception proves zero applied frames.
                        # Other failures/cancellation must drain and terminate;
                        # there is no replanning fallback after partial control.
                        await host._run_retained_thread(f"contact-exit-discard:{ordinal}:{step}",
                                                        playback.discard_unapplied)
                        stale_retries += 1
                        if stale_retries > _CAPTURE_STALE_RETRY_LIMIT:
                            raise
                        previous_references = {n: references[n] for n in target.joint_ids if n in references}
                        continue
                    await host._run_retained_thread(f"contact-exit-ack:{ordinal}:{step}", playback.acknowledge)
                    if entry_history is not None:
                        entry_history.acknowledge(reference_q, command)
                    replan_entry_pending = False
                    previous_references = {n: positions[n] for n in target.joint_ids}
                    stale_retries = 0
                    host._publish('mission.contact_exit.progress', {
                        'ordinal': ordinal, 'motion': motion.name, 'control_steps': step,
                        'position_error_m': playback.position_error_m,
                        'rotation_error_rad': playback.rotation_error_rad,
                    })
    finally:
        if numerical is not None:
            numerical.close()
    raise PluginContractError("contact exit exhausted its bounded execution")
