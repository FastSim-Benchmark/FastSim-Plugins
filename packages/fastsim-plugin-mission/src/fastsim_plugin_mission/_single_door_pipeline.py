"""Overlap one fresh single-grasp QP proposal with acknowledged control playback.

There is at most one physical submission and one unpublished proposal. A proposal
never authorizes its predecessor: the previous terminal ACK must prove its exact
endpoint before the proposal can be submitted. All control/freshness policies,
QP dt, geometry checks and interpolation remain the same as the serial host.
"""

from __future__ import annotations

import asyncio
import math
import time
from contextlib import AsyncExitStack, suppress
from copy import deepcopy
from dataclasses import dataclass
from typing import Any


@dataclass
class _Prepared:
    revalidation: Any
    state: Any
    command: Any
    checkpoint: Any
    previous_positions: dict[str, float]
    diagnostics: dict[str, Any]
    resources: AsyncExitStack


async def run_single_door_pipeline(
    host: Any, *, execution: Any, capture: Any, target: Any, motion: Any,
    declaration: Any, config: Any, session: Any, ordinal: int, attempt: int,
    initial_revalidation: Any, initial_state: Any, initial_resources: AsyncExitStack,
    step_budget: int, collision_exempt_entities: tuple[str, ...],
) -> Any:
    # Imported after plugin initialization, avoiding a module initialization cycle.
    from . import plugin as p
    from .task.motions.door_execution import WholeBodyCommand

    if (not execution.single_grasp_tracking or motion.handoff is not None
            or motion.secondary_ee is not None or host._external_door_release(motion) is not None):
        raise p.PluginContractError("pipelined execution currently requires a single retained grasp")
    identity = (initial_revalidation.validated_at.run_id,
                initial_revalidation.validated_at.generation,
                initial_revalidation.validated_at.plan_digest)
    door_entity = host._pose_entity_ids[motion.door.object]
    pending: asyncio.Task[_Prepared] | None = None
    current: _Prepared | None = None
    stale_retries = 0
    last_finished_tick: int | None = None
    preparation_sequence = 0

    def check_identity(view: Any) -> None:
        if (host._session is not session
                or (view.run_id, view.generation, view.plan_digest) != identity
                or (host._run_id, host._plan_digest) != (view.run_id, view.plan_digest)
                or target.descriptor not in view.targets):
            raise p.PluginContractError("pipelined door lost its exact Run, session, plan or target grant")

    async def prepare(*, initial: bool = False) -> _Prepared:
        nonlocal preparation_sequence
        preparation_sequence += 1
        label = f"wholebody-pipeline:{ordinal}:{preparation_sequence}"
        resources = initial_resources if initial else AsyncExitStack()
        try:
            started = time.perf_counter()
            if initial:
                revalidation, state = initial_revalidation, initial_state
            else:
                revalidation = await host._capture_wholebody_step(
                    capture=capture, target_entity_id=target.entity_id, door_entity_id=door_entity,
                    resources=resources, robot_collision_exempt_entities=collision_exempt_entities,
                )
                view = revalidation.validated_at
                check_identity(view)
                host._validate_tree_holds(view, target.entity_id, declaration.motion.lock_joints)
                state = await host._run_retained_thread(label + ":state", capture.state, view)
            check_identity(revalidation.validated_at)
            if revalidation.submission is None:
                raise p.PluginContractError("pipelined capture has no sealed submission")

            def advance() -> tuple[Any, Any, dict[str, float], dict[str, Any]]:
                checkpoint = execution._checkpoint_single_command()
                if checkpoint is None and not initial:
                    raise p.PluginContractError("pipelined single grasp lost its numerical checkpoint")
                previous_positions = (
                    dict(execution._initial_command_positions or state.positions) if checkpoint is None else
                    execution._command_positions(checkpoint.values["command_q"], state)
                )
                command = execution.step(state, close_on_done=False)
                if not isinstance(command, WholeBodyCommand):
                    raise p.PluginContractError("pipelined single grasp returned an unsupported planning outcome")
                return command, checkpoint, previous_positions, deepcopy(execution.diagnostics)

            command, checkpoint, previous_positions, diagnostics = await host._run_retained_thread(label + ":step", advance)
            diagnostics.update({"execution_mode": "pipelined", "pipeline_prepare_wall_s": time.perf_counter()-started})
            return _Prepared(revalidation, state, command, checkpoint, previous_positions, diagnostics, resources)
        except BaseException:
            await resources.aclose()
            raise

    def start_prefetch() -> None:
        nonlocal pending
        if pending is not None:
            raise p.PluginContractError("pipelined door already owns a future proposal")
        pending = asyncio.create_task(prepare(), name=f"single-door-next:{ordinal}")

    async def restore(proposal: _Prepared) -> None:
        await host._run_retained_thread(
            f"wholebody-pipeline-restore:{ordinal}", execution._restore_single_command, proposal.checkpoint,
        )

    host._publish("mission.revolute_door.execution_selected", {
        "ordinal": ordinal, "mode": "pipelined", "dt": config.dt,
        "velocity_smoothing_scale": config.velocity_smoothing_scale,
        "max_in_flight_commands": 1, "max_unpublished_proposals": 1,
    })
    try:
        current = await prepare(initial=True)
        for step in range(step_budget + 1):
            proposal = current
            view = proposal.revalidation.validated_at
            command, state = proposal.command, proposal.state
            check_identity(view)
            references = host._control_references.positions(
                view.run_id, view.generation, session.session_id, target.entity_id,
            )
            previous = capture.physical_positions(proposal.previous_positions)
            # At entry the approach/gripper may only have authored a subset
            # of the whole-body axes. As in the serial path, measured values
            # seed those previously unauthored axes. Every later proposal
            # must match a fully acknowledged whole-body endpoint.
            if any((name not in references and proposal.checkpoint is not None) or
                   (name in references and not math.isclose(
                       references[name], previous[name], rel_tol=0., abs_tol=1e-10,
                   )) for name in target.joint_ids):
                raise p.PluginContractError("pipelined proposal lost its predecessor's acknowledged endpoint")

            # Completion must be observed after all physical commands have ended.
            # A prefetched observation may precede that final endpoint.
            if command.done and last_finished_tick is not None and view.publication.sim_tick <= last_finished_tick:
                await restore(proposal)
                await proposal.resources.aclose()
                current = None
                current = await prepare()
                continue
            physical_state = capture.physical_positions(state.positions)
            physical_command = capture.physical_positions(command.positions)
            host._publish("mission.revolute_door.progress", {
                "ordinal": ordinal, "motion": motion.name, "control_steps": step,
                "measured_angle_rad": command.measured_angle,
                "target_angle_rad": motion.door.target_angle_rad, "angle_goal_reached": command.done,
                "grasp_error_m": command.grasp_error_m,
                "minimum_distance_m": command.minimum_distance if math.isfinite(command.minimum_distance) else None,
                "maximum_joint_command_delta": max(abs(physical_command[n]-physical_state[n]) for n in target.joint_ids),
                "secondary_error_m": command.secondary_error_m,
                "secondary_goal_index": command.secondary_goal_index,
                "handoff_phase": command.phase, "diagnostics": proposal.diagnostics,
            })
            if command.done:
                return p._CapturedMotionOutcome(
                    tuple(physical_state[n] for n in target.joint_ids), view.observation_ref,
                    postprocess_payload={"verification_mode": "measured_door_joint_angle",
                                         "measured_angle_rad": command.measured_angle,
                                         "target_angle_rad": motion.door.target_angle_rad,
                                         "secondary_error_m": command.secondary_error_m,
                                         "secondary_goal_index": command.secondary_goal_index,
                                         "handoff_phase": command.phase},
                )
            if step == step_budget:
                raise p.PluginContractError("pipelined door exhausted its command budget")
            suffix = f"{ordinal:08d}-{attempt:04d}-{step:08d}-pipeline"
            chunk = p.ControlChunk(
                run_id=view.run_id, chunk_id=f"mission-wholebody-chunk-{suffix}",
                session_id=session.session_id, generation=view.generation,
                dependency=proposal.revalidation.result.dependency, observation=view.observation_ref,
                tracks=(p.ControlTrack(
                    track_id=f"mission-wholebody-track-{suffix}",
                    resource=p.ActuatorResource(p.EntityId(target.entity_id), p.ResourceGroupId(target.group)),
                    controller=p.ControllerId(target.controller_id),
                    command_space=p.CommandSpaceId(target.command_space_id),
                    frames=(p.ControlFrame(0., target.joint_ids,
                                           tuple(references.get(n, physical_state[n]) for n in target.joint_ids),
                                           target.position_units),
                            p.ControlFrame(config.dt, target.joint_ids,
                                           tuple(physical_command[n] for n in target.joint_ids), target.position_units)),
                    interpolation=p.InterpolationMode.LINEAR,
                ),),
                execution=p.ChunkExecutionPolicy(completion=p.CompletionPolicy.ALL_FRAMES_APPLIED),
                provenance=p.ControlProvenance(producer=p.PLUGIN_ID, producer_version=p.PLUGIN_VERSION,
                    trace_id=f"mission-wholebody-{suffix}", details={
                        "fastsim.mission_schema": "fastsim-mission-wholebody-control/1",
                        "fastsim.planning_dependency": proposal.revalidation.provenance_details,
                        "solver_profile": motion.solver_profile, "execution_mode": "pipelined",
                    }),
            )
            try:
                result = await host._submit_sealed_arm_control(
                    session, chunk, planning_submission=proposal.revalidation.submission,
                    motion_name=motion.name, on_admitted=start_prefetch,
                )
            except p._UnappliedSealedCaptureStale as error:
                if proposal.checkpoint is None:
                    raise p._WholeBodyStartStale(error) from error
                if pending is not None or stale_retries >= p._CAPTURE_STALE_RETRY_LIMIT:
                    raise
                # The standard submit helper proves rejected / zero applied / drained.
                await restore(proposal)
                stale_retries += 1
                host._publish("mission.revolute_door.command_discarded", {
                    "ordinal": ordinal, "motion": motion.name, "control_steps": step,
                    "reason": "unapplied_sealed_capture_stale", "sdk_zero_applied": True,
                    "next": "fresh_capture_and_solve", "consecutive_retries": stale_retries,
                })
                await proposal.resources.aclose()
                current = None
                current = await prepare()
                continue
            if (result.status is not p.ChunkStatus.SUCCEEDED
                    or result.applied_frames != result.planned_frames
                    or not isinstance(result.final_observation, p.ControlObservationRef)):
                raise p.PluginContractError("pipelined predecessor did not fully apply with a measured ACK")
            last_finished_tick = result.final_observation.sim_tick
            stale_retries = 0
            await proposal.resources.aclose()
            current = None
            assert pending is not None
            current = await asyncio.shield(pending)
            pending = None
        raise p.PluginContractError("pipelined door exhausted its command budget before completion")
    finally:
        if pending is not None:
            if not pending.done():
                pending.cancel()
            with suppress(asyncio.CancelledError, Exception):
                unpublished = await pending
                await unpublished.resources.aclose()
        if current is not None:
            await current.resources.aclose()
