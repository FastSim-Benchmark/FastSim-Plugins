"""RPL G2 hybrid actions exposed through the standard FastSim Model callable.

Uses published RPL model/kinematics modules without editing that repository.
Scene names, task counts and scoring never enter this backend.
"""

from __future__ import annotations

import hashlib
import importlib.util
import json
import os
import time
from pathlib import Path

import numpy as np
import yaml

from .solver_inputs import prepare_kinematics_only_solver_inputs


def _module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    if spec is None or spec.loader is None:
        raise ImportError(str(path))
    value = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(value)
    return value


def _digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def _active_sides(settings):
    hold_left = settings.get("hold_left", False)
    if type(hold_left) is not bool:
        raise ValueError("RPL hold_left must be a boolean")
    return ("right",) if hold_left else ("left", "right")


def _contract_settings(config, base):
    """Read generated RPL execution settings without a second override layer."""
    if not config.get("rpl_contract"):
        return None
    duplicated = {
        "inference_yaml", "execution_yaml", "inference_yaml_sha256", "execution_yaml_sha256",
        "predicted_rows", "executed_rows", "ticks_per_row", "physics_hz", "seed",
    } & set(config)
    if duplicated:
        raise ValueError("Unified RPL model parameters must come only from rpl_contract: " + ", ".join(sorted(duplicated)))
    path = (Path(base) / Path(config["rpl_contract"]).expanduser()).resolve()
    if not config.get("rpl_contract_sha256") or _digest(path) != config["rpl_contract_sha256"]:
        raise ValueError("RPL inference contract SHA256 mismatch")
    contract = json.loads(path.read_text())
    if contract.get("schema") != "fastsim-rpl-inference-contract/1":
        raise ValueError("Expected fastsim-rpl-inference-contract/1")
    settings, timing = dict(contract["effective_execution"]), dict(contract["timing"])
    if contract["model"] != "pi05":
        raise ValueError("This native RPL hybrid service supports pi05 checkpoints")
    from robot_policy_lab.ee.hybrid_v2 import PROFILE_V3, PROFILE_V31, validate_manifest

    if settings.get("action_profile") not in {PROFILE_V3, PROFILE_V31}:
        raise ValueError("RPL hybrid service requires the published rc_v3/rc_v3_1 action contract")
    _, reference = validate_manifest(settings)
    settings["arm_reference"] = reference
    reanchor = settings.get("desired_reanchor_enabled", reference == "desired")
    if not isinstance(reanchor, bool) or (reference != "desired" and reanchor):
        raise ValueError("Desired reanchor is supported only by the desired-reference action profile")
    if (settings.get("state_dim"), settings.get("action_dim")) != (23, 24):
        raise ValueError("RPL hybrid service requires state23/action24")
    if (timing["physics_hz"], timing["source_hz"], timing["ticks_per_row"]) != (60, 30, 2):
        raise ValueError("RPL hybrid service requires the published 30Hz actions and 60Hz physics")
    if settings.get("physics_hz") != timing["physics_hz"] or settings.get("source_hz") != timing["source_hz"]:
        raise ValueError("RPL timing contradicts effective execution")
    for key, expected in {"mode_threshold": 0.0, "gripper_threshold": 0.0,
                          "reset_desired_on_chunk": False, "gate_arm_base_actions": False,
                          "arm_integral_enabled": False}.items():
        if settings.get(key, expected) != expected:
            raise ValueError("Unsupported RPL hybrid execution option: " + key)
    if type(settings.get("joint_interpolation")) is not bool:
        raise ValueError("RPL joint_interpolation must be a boolean")
    _active_sides(settings)
    return contract, settings, timing, path


class _FrozenPlanner:
    def __init__(self, planner, initial, *, ik_candidate_selector=None):
        self.inner, self.initial = planner, dict(initial)
        self.names = planner.names
        self._ik_candidate_selector_code = getattr(ik_candidate_selector, "__code__", None)

    def _joints(self, measured):
        return {**measured, **{n: v for n, v in self.initial.items() if n not in self.names}}

    def begin_chunk(self, measured, targets, commit):
        return self.inner.begin_chunk(self._joints(measured), targets, commit)

    def goal(self, k, measured):
        try:
            return self.inner.goal(k, self._joints(measured))
        except RuntimeError as error:
            from robot_policy_lab.rollout.planners import IKFailure

            # Newer RPL wraps a bare solver RuntimeError in IKFailure. Keep the
            # same narrow origin check across both versions: a driver/system
            # exception must not become a scored controller failure merely
            # because an upstream wrapper changed its exception class.
            original = error.__cause__ if isinstance(error, IKFailure) and isinstance(error.__cause__, RuntimeError) else error
            # RPL's numerical solver reports this specific control rejection
            # before PerTargetPlanner can wrap it. Do not classify arbitrary
            # RuntimeError messages, CUDA errors or failures from other code.
            trace = original.__traceback__
            expected_origin = False
            while trace is not None:
                expected_origin |= trace.tb_frame.f_code is self._ik_candidate_selector_code
                trace = trace.tb_next
            if not (
                type(original) is RuntimeError
                and str(original) == "No converged IK candidate within joint limits"
                and self._ik_candidate_selector_code is not None
                and expected_origin
            ):
                if original is not error:
                    raise original.with_traceback(original.__traceback__) from None
                raise

            info = dict(self.inner.solver.last_info)
            info.update(
                reason="no_converged_ik_candidate_within_joint_limits",
                original_error_type="RuntimeError",
                original_error_message=str(original),
                origin="robot_policy_lab.integrations.fastsim_models.mobile_ik.choose_solution",
            )
            raise IKFailure(self.inner.side, "IK has no feasible candidate within joint limits", info) from original

    def command(self, goal, measured, dt):
        return self.inner.command(goal, measured, dt)

    def end_target(self, goal):
        return self.inner.end_target(goal)


class RPLHybridBackend:
    def __init__(self, config, *, base):
        from robot_policy_lab.ee.fk import URDFKinematics

        self.config = dict(config)
        self.base = Path(base)
        resolved = _contract_settings(config, self.base)
        self.contract = resolved[0] if resolved else None
        self.paths = {}
        keys = (
            "repository_root",
            "urdf",
            "ik_config_directory",
            "output_directory",
        ) + (() if resolved else ("inference_yaml", "execution_yaml"))
        for key in keys:
            value = (self.base / Path(config[key]).expanduser()).resolve()
            self.paths[key] = value
        root = self.paths["repository_root"]
        self.paths["solver_input_directory"] = prepare_kinematics_only_solver_inputs(
            self.paths["ik_config_directory"], self.paths["output_directory"], collision_check=False
        )
        os.environ["RPL_IK_CONFIG_DIR"] = str(self.paths["solver_input_directory"])
        self.mobile = _module("fastsim_eval_rpl_mobile_ik", root / "integrations/fastsim_models/mobile_ik.py")
        self.client_module = _module(
            "fastsim_eval_rpl_model_client", root / "integrations/fastsim_models/model_client.py"
        )
        for key in ("urdf",) + (() if resolved else ("inference_yaml", "execution_yaml")):
            if config.get(key + "_sha256") and _digest(self.paths[key]) != config[key + "_sha256"]:
                raise ValueError("Model resource SHA256 mismatch: " + key)
        if resolved:
            _, self.settings, timing, contract_path = resolved
            self.paths["rpl_contract"] = contract_path
            self.rows, self.horizon = int(timing["executed_rows"]), int(timing["predicted_rows"])
            self.ticks, self.dt = int(timing["ticks_per_row"]), 1.0 / float(timing["physics_hz"])
            self.model, self.seed = self.contract["model"], int(self.contract["seed"])
        else:
            self.settings = yaml.safe_load(self.paths["inference_yaml"].read_text())
            execution = yaml.safe_load(self.paths["execution_yaml"].read_text())
            keys = ("hold_left", "hold_base_motion", "execution_preset", "latch_left_state",
                    "arm_deadband_mm", "arm_deadband_deg", "rendering_visibility_policy")
            self.settings.update({key: execution[key] for key in keys})
            self.rows = int(config.get("executed_rows", 32))
            self.horizon = int(config.get("predicted_rows", 50))
            self.ticks = int(config.get("ticks_per_row", 2))
            self.dt = 1.0 / float(config.get("physics_hz", 60))
            self.model, self.seed = "pi05", int(config.get("seed", 42))
        if not 0 < self.rows <= self.horizon or self.ticks < 1 or not np.isfinite(self.dt) or self.dt <= 0:
            raise ValueError("Invalid hybrid action timing")
        _active_sides(self.settings)
        if not (
            self.settings["execution_preset"] == "simple-ik-frozen-32"
            and self.settings["hold_base_motion"]
            and self.settings["latch_left_state"] == "none"
            and self.settings["arm_reference"] in {"measured", "desired"}
        ):
            raise ValueError("RPL hybrid backend requires an explicit held-base hybrid reference profile")
        # Contracts were validated before binding machine resources; the legacy
        # explicit inference-file mode must obey the same published label rules.
        from robot_policy_lab.ee.hybrid_v2 import PROFILE_V3, PROFILE_V31, validate_manifest

        if self.settings.get("action_profile") not in {PROFILE_V3, PROFILE_V31}:
            raise ValueError("RPL hybrid service requires the published rc_v3/rc_v3_1 action contract")
        validate_manifest(self.settings)
        if self.settings["arm_reference"] != "desired" and self.settings.get("desired_reanchor_enabled", False):
            raise ValueError("Desired reanchor is supported only by the desired-reference action profile")
        self.cameras = tuple(
            config.get(
                "camera_channels",
                ("sensors.head.camera.rgb", "sensors.left_hand.camera.rgb", "sensors.right_hand.camera.rgb"),
            )
        )
        if len(self.cameras) != 3:
            raise ValueError("RPL hybrid model expects three ordered camera channels")
        self.targets = dict(config.get("targets", {"left": "left", "right": "right"}))
        self.output = self.paths["output_directory"]
        self.output.mkdir(parents=True, exist_ok=True)
        self.fk = URDFKinematics(self.paths["urdf"])
        self.session = None
        self._log(
            dict(
                event="service_loaded",
                config=self.config,
                effective_execution=self.settings,
                active_sides=list(_active_sides(self.settings)),
                left_hold_policy=("first_live_observation_position_targets_every_tick"
                                  if self.settings.get("hold_left", False) else None),
                inference_contract=self.contract,
                urdf_sha256=_digest(self.paths["urdf"]),
                solver_input_audit=str(self.paths["solver_input_directory"] / "projection-audit.json"),
            )
        )

    def _log(self, value):
        with (self.output / "requests.jsonl").open("a") as stream:
            stream.write(json.dumps(value, ensure_ascii=False, allow_nan=False) + "\n")

    def _state(self, q):
        from robot_policy_lab.ee.mobile_dual import BASE_JOINTS, local_ee

        base = self.fk.pose("mobile_base_link", q)
        return np.r_[
            [q[n] for n in BASE_JOINTS],
            local_ee(base, self.fk.pose("left_gripper_center", q)),
            q["op3_e_joint1"],
            local_ee(base, self.fk.pose("right_gripper_center", q)),
            q["op3_e_r_joint1"],
        ].astype(np.float32)

    def reset(self):
        session, self.session = self.session, None
        errors = []
        if session is not None:
            for resource in (session["client"], *session["solvers"]):
                close = getattr(resource, "close", None)
                if close:
                    try:
                        close()
                    except BaseException as error:
                        errors.append(error)
        self._log(dict(event="reset", wall_time_s=time.time()))
        if errors:
            raise errors[0]

    def _initialize(self, q, observation, images):
        from PIL import Image
        from robot_policy_lab.ee.hybrid_v2 import GripperRamp, HybridDecoderV2
        from robot_policy_lab.rollout.config import Tolerances
        from robot_policy_lab.rollout.planners import PerTargetPlanner

        tolerance = Tolerances()
        options = dict(
            position_tolerance=tolerance.ee_position_m,
            rotation_tolerance=tolerance.ee_rotation_rad,
            position_weight=tolerance.ee_rotation_rad / tolerance.ee_position_m,
        )
        sides = _active_sides(self.settings)
        held_left = None
        if sides == ("right",):
            names = (*self.mobile.ARMS["left"], "op3_e_joint1")
            positions = [float(q[name]) for name in names]
            if not np.isfinite(positions).all():
                raise ValueError("Held left joints require finite initial observations")
            held_left = dict(
                joint_names=list(names), positions=positions,
                source="first_live_observation_of_session", observation_id=observation.observation_id,
                sim_tick=observation.sim_tick, sim_time_s=observation.sim_time_s,
                policy="repeat_initial_position_targets_every_physics_tick",
                scope="position targets only; finite-stiffness physical motion remains measured",
            )
        created, client = [], None
        try:
            right = self.mobile.ContinuousPoseIK(q, self.paths["urdf"], "decoupled", **options)
            created.append(right)
            solvers = {"right": right}
            if "left" in sides:
                left = self.mobile.NumericalPoseIK(
                    q, self.paths["urdf"], "decoupled", regularization=0.001, side="left", **options
                )
                created.append(left)
                solvers["left"] = left
            planners = {
                side: _FrozenPlanner(
                    PerTargetPlanner(side, solvers[side], q,
                                     integral_enabled=self.settings.get("arm_integral_enabled", False)),
                    q, ik_candidate_selector=self.mobile.choose_solution,
                ) for side in sides
            }
            folder = self.output / "initial-inputs" / observation.run_id
            folder.mkdir(parents=True, exist_ok=True)
            for index, image in enumerate(images):
                Image.fromarray(image).save(folder / f"camera-{index}.png")
            client = self.client_module.ModelClient(
                getattr(self, "model", "pi05"), self.config["model_endpoint"],
                mobile_dual=True, hybrid=True, horizon=self.horizon,
                inference_seed=getattr(self, "seed", int(self.config.get("seed", 42))),
            )
            session = dict(
                client=client, solvers=tuple(solvers[side] for side in sides), planners=planners,
                chunk=None, row=self.rows,
                decoder=HybridDecoderV2(self._state(q), self.settings["arm_reference"]),
                grippers={side: GripperRamp(q["op3_e_joint1" if side == "left" else "op3_e_r_joint1"],
                                           self.settings["gripper_speed"]) for side in sides},
                previous={side: np.array([q[name] for name in planner.names])
                          for side, planner in planners.items()},
                held_left=held_left, run_id=observation.run_id, generation=observation.generation,
            )
            if held_left is not None:
                self._log(dict(event="execution_initialized", run_id=observation.run_id,
                               generation=observation.generation, active_sides=list(sides), held_left=held_left))
            return session
        except BaseException:
            # Initialization may fail after creating only one solver/client.
            # Release every owned resource while preserving the original error.
            for resource in ([client] if client is not None else []) + list(reversed(created)):
                close = getattr(resource, "close", None)
                if close:
                    try:
                        close()
                    except BaseException:
                        pass
            raise

    def _deadband(self, raw):
        from robot_policy_lab.ee.geometry import rotation_from_6d

        chunk = np.asarray(raw, dtype=np.float32).copy()
        for start in (3, 13):
            rotation = rotation_from_6d(chunk[:, start + 3 : start + 9].astype(np.float64))
            angle = np.degrees(np.arccos(np.clip((np.trace(rotation, axis1=-2, axis2=-1) - 1) / 2, -1, 1)))
            small = (np.linalg.norm(chunk[:, start : start + 3], axis=1) < self.settings["arm_deadband_mm"] / 1000) & (
                angle < self.settings["arm_deadband_deg"]
            )
            chunk[small, start : start + 3] = 0
            chunk[small, start + 3 : start + 9] = [1, 0, 0, 0, 1, 0]
        chunk[:, :3] = 0  # Explicit held-base execution profile; retain both-arm predictions.
        return chunk.astype(np.float64)

    def _reanchor_desired(self, actual, q):
        session = self.session
        decoder = session["decoder"]
        reference = self.settings.get("arm_reference", decoder.arm_reference)
        enabled = self.settings.get("desired_reanchor_enabled", reference == "desired")
        if not isinstance(enabled, bool):
            raise ValueError("desired_reanchor_enabled must be a boolean")
        if reference != "desired" and enabled:
            raise ValueError("Desired reanchor is supported only by the desired-reference action profile")
        # A checkpoint may deliberately keep the full desired-pose history.
        # Disabling reanchor must neither reset that history nor its audit count.
        if not enabled:
            return dict(events=[], count=decoder.reanchor_count)
        arguments = (actual, self.settings.get("desired_reanchor_translation_m", 0.03),
                     self.settings.get("desired_reanchor_rotation_deg", 15.0))
        reanchor = (decoder.reanchor(*arguments, sides=("right",))
                    if _active_sides(self.settings) == ("right",) else decoder.reanchor(*arguments))
        for event in reanchor["events"]:
            side = event["side"]
            session["previous"][side] = np.array([q[n] for n in session["planners"][side].names])
        return reanchor

    def infer(self, observation):
        from fastsim_model import ActionBatch, Actions
        from robot_policy_lab.ee.hybrid_execution import joint_tick_target
        from robot_policy_lab.ee.mobile import pose_matrix
        from robot_policy_lab.rollout.planners import IKFailure

        started = time.monotonic()
        q = {
            name.removeprefix("robot.joint_position."): float(np.asarray(channel.value).reshape(-1)[0])
            for name, channel in observation.channels.items()
            if name.startswith("robot.joint_position.")
        }
        actual = self._state(q)
        images = []
        for name in self.cameras:
            channel = observation.channels[name]
            value = np.asarray(channel.value, dtype=np.uint8).reshape(channel.shape)
            value = value[0] if value.ndim == 4 else value
            if value.ndim != 3 or value.shape[-1] not in (3, 4):
                raise ValueError("Expected HWC camera RGB: " + name)
            images.append(value[..., :3])
        if self.session is None:
            self.session = self._initialize(q, observation, images)
        session = self.session
        if (session["run_id"], session["generation"]) != (observation.run_id, observation.generation):
            raise ValueError("SDK reset is required before another run/generation")
        if session["row"] == self.rows:
            raw = session["client"].infer(actual, tuple(images), observation.instruction)
            if raw.shape != (self.horizon, 24) or not np.isfinite(raw).all():
                raise ValueError("Invalid hybrid model output shape/values: " + str(raw.shape))
            session.update(chunk=self._deadband(raw), row=0)
            self._log(
                dict(
                    event="infer",
                    run_id=observation.run_id,
                    generation=observation.generation,
                    observation_id=observation.observation_id,
                    sim_tick=observation.sim_tick,
                    sim_time_s=observation.sim_time_s,
                    raw_actions=raw.tolist(),
                    executed_rows=self.rows,
                    input_camera_sha256=[hashlib.sha256(image.tobytes()).hexdigest() for image in images],
                    wall_duration_s=time.monotonic() - started,
                )
            )
        row = session["row"]
        sides = _active_sides(self.settings)
        reanchor = self._reanchor_desired(actual, q)
        decoded = session["decoder"].step(session["chunk"][row], actual)
        tracks = []
        joint_actions = []
        try:
            for side, sl in (("left", slice(3, 12)), ("right", slice(13, 22))):
                if side not in sides:
                    # Match RPL's inactive-left policy at the SDK boundary:
                    # repeat this Run's initial position targets rather than
                    # executing a model EE target or a model gripper intent.
                    held = session["held_left"]
                    joint_names = held["joint_names"]
                    track = Actions(np.tile(held["positions"], (self.ticks, 1)), self.dt,
                                    target=self.targets[side], units=("rad",) * 7 + ("m",))
                    tracks.append(track)
                    joint_actions.append(dict(
                        side=side, target=track.target, space=track.space,
                        joint_names=list(joint_names), units=list(track.units),
                        step_duration_s=track.step_duration_s, submitted_positions=track.values.tolist(),
                        measured_positions=[q[name] for name in joint_names], ik_goal_positions_rad=None,
                        control_source="initial_position_hold", model_action_applied=False,
                        hold_observation_id=held["observation_id"],
                    ))
                    continue
                planner = session["planners"][side]
                planner.begin_chunk(q, [pose_matrix(decoded["target"][sl])], 1)
                goal = planner.goal(0, q)
                grip = session["grippers"][side].step(decoded["gripper_close"][side])
                commands = []
                for tick in range(self.ticks):
                    target = joint_tick_target(session["previous"][side], goal, tick, self.settings.get("joint_interpolation", True))
                    commanded = planner.command(target, np.array([q[n] for n in planner.names]), self.dt)
                    commands.append(np.r_[commanded, grip])
                track = Actions(np.asarray(commands), self.dt, target=self.targets[side], units=("rad",) * 7 + ("m",))
                tracks.append(track)
                gripper_name = "op3_e_joint1" if side == "left" else "op3_e_r_joint1"
                joint_names = (*planner.names, gripper_name)
                # Audit the immutable SDK Actions that will be returned, after
                # interpolation, servo shaping and the gripper ramp. An IK
                # solution is not necessarily the joint command submitted.
                joint_actions.append(dict(
                    side=side, target=track.target, space=track.space,
                    joint_names=list(joint_names), units=list(track.units),
                    step_duration_s=track.step_duration_s,
                    submitted_positions=track.values.tolist(),
                    measured_positions=[q[name] for name in joint_names],
                    ik_goal_positions_rad=np.asarray(goal).tolist(),
                    control_source="model_ik", model_action_applied=True,
                ))
                planner.end_target(goal)
                session["previous"][side] = np.asarray(goal).copy()
        except IKFailure as error:
            self._log(
                dict(
                    event="control_error",
                    code="CONTROL_IK_FAILURE",
                    run_id=observation.run_id,
                    generation=observation.generation,
                    observation_id=observation.observation_id,
                    sim_tick=observation.sim_tick,
                    sim_time_s=observation.sim_time_s,
                    row=row,
                    side=error.side,
                    reason=error.info.get("reason", "solver_rejected_target"),
                    # Preserve solver diagnostics without a NaN in an upstream
                    # residual replacing the original execution failure.
                    diagnostics=repr(error.info),
                )
            )
            raise  # Stock SDK retains the safe exception class name; do not patch SDK error handling.
        self._log(
            dict(
                event="control_row",
                run_id=observation.run_id,
                generation=observation.generation,
                observation_id=observation.observation_id,
                sim_tick=observation.sim_tick,
                sim_time_s=observation.sim_time_s,
                row=row,
                state=actual.tolist(),
                arm_reference=session["decoder"].arm_reference,
                active_sides=list(sides),
                held_left=session.get("held_left"),
                reanchor=reanchor,
                joint_actions=joint_actions,
                tcp_targets=dict(
                    frame="mobile_base_link", pose_layout="xyz_m_then_rot6d_first_two_matrix_rows",
                    actual_source="state: URDF FK from this observation's measured joint positions",
                    actual_state_slices=dict(left=[3, 12], right=[13, 22]),
                    desired_source="HybridDecoderV2.step after checkpoint deadband and reanchor policy",
                    arm_reference=session["decoder"].arm_reference,
                    active_sides=list(sides),
                    inactive_side_policy=("left decoded target is diagnostic only; submitted left positions "
                                          "come from first live observation" if sides == ("right",) else None),
                    reference_selection=("mode -1 uses measured pose; mode +1 uses previous desired target"
                                         if session["decoder"].arm_reference == "measured"
                                         else "every row uses previous desired target"),
                    desired=dict(left=decoded["target"][3:12].tolist(), right=decoded["target"][13:22].tolist()),
                    submitted_source="joint_actions: values of the returned SDK Actions; not proof of physical arrival",
                ),
                wall_duration_s=time.monotonic() - started,
            )
        )
        session["row"] += 1
        return ActionBatch(tuple(tracks))


def create_backend(config, *, base):
    return RPLHybridBackend(config, base=base)
