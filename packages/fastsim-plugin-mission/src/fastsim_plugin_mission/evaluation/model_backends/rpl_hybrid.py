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


class _FrozenPlanner:
    def __init__(self, planner, initial):
        self.inner, self.initial = planner, dict(initial)
        self.names = planner.names

    def _joints(self, measured):
        return {**measured, **{n: v for n, v in self.initial.items() if n not in self.names}}

    def begin_chunk(self, measured, targets, commit):
        return self.inner.begin_chunk(self._joints(measured), targets, commit)

    def goal(self, k, measured):
        return self.inner.goal(k, self._joints(measured))

    def command(self, goal, measured, dt):
        return self.inner.command(goal, measured, dt)

    def end_target(self, goal):
        return self.inner.end_target(goal)


class RPLHybridBackend:
    def __init__(self, config, *, base):
        from robot_policy_lab.ee.fk import URDFKinematics

        self.config = dict(config)
        self.base = Path(base)
        self.paths = {}
        for key in (
            "repository_root",
            "urdf",
            "ik_config_directory",
            "inference_yaml",
            "execution_yaml",
            "output_directory",
        ):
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
        for key in ("urdf", "inference_yaml", "execution_yaml"):
            if config.get(key + "_sha256") and _digest(self.paths[key]) != config[key + "_sha256"]:
                raise ValueError("Model resource SHA256 mismatch: " + key)
        self.settings = yaml.safe_load(self.paths["inference_yaml"].read_text())
        execution = yaml.safe_load(self.paths["execution_yaml"].read_text())
        keys = (
            "hold_left",
            "hold_base_motion",
            "execution_preset",
            "latch_left_state",
            "arm_deadband_mm",
            "arm_deadband_deg",
            "rendering_visibility_policy",
        )
        self.settings.update({key: execution[key] for key in keys})
        self.rows = int(config.get("executed_rows", 32))
        self.horizon = int(config.get("predicted_rows", 50))
        self.ticks = int(config.get("ticks_per_row", 2))
        self.dt = 1.0 / float(config.get("physics_hz", 60))
        if not 0 < self.rows <= self.horizon or self.ticks < 1 or not np.isfinite(self.dt) or self.dt <= 0:
            raise ValueError("Invalid hybrid action timing")
        if not (
            self.settings["execution_preset"] == "simple-ik-frozen-32"
            and self.settings["hold_base_motion"]
            and not self.settings["hold_left"]
            and self.settings["latch_left_state"] == "none"
            and self.settings["arm_reference"] == "desired"
        ):
            raise ValueError("RPL hybrid backend requires an explicit both-arm, held-base desired-reference profile")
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
        if self.session is not None:
            self.session["client"].close()
            for solver in self.session["solvers"]:
                close = getattr(solver, "close", None)
                if close:
                    close()
        self.session = None
        self._log(dict(event="reset", wall_time_s=time.time()))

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
        right = self.mobile.ContinuousPoseIK(q, self.paths["urdf"], "decoupled", **options)
        left = self.mobile.NumericalPoseIK(
            q, self.paths["urdf"], "decoupled", regularization=0.001, side="left", **options
        )
        planners = {
            side: _FrozenPlanner(PerTargetPlanner(side, solver, q, integral_enabled=False), q)
            for side, solver in (("left", left), ("right", right))
        }
        folder = self.output / "initial-inputs" / observation.run_id
        folder.mkdir(parents=True, exist_ok=True)
        for index, image in enumerate(images):
            Image.fromarray(image).save(folder / f"camera-{index}.png")
        return dict(
            client=self.client_module.ModelClient(
                "pi05",
                self.config["model_endpoint"],
                mobile_dual=True,
                hybrid=True,
                horizon=self.horizon,
                inference_seed=int(self.config.get("seed", 42)),
            ),
            solvers=(left, right),
            planners=planners,
            chunk=None,
            row=self.rows,
            decoder=HybridDecoderV2(self._state(q), "desired"),
            grippers={
                s: GripperRamp(q[n], self.settings["gripper_speed"])
                for s, n in (("left", "op3_e_joint1"), ("right", "op3_e_r_joint1"))
            },
            previous={s: np.array([q[n] for n in planner.names]) for s, planner in planners.items()},
            run_id=observation.run_id,
            generation=observation.generation,
        )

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
        reanchor = session["decoder"].reanchor(
            actual, self.settings["desired_reanchor_translation_m"], self.settings["desired_reanchor_rotation_deg"]
        )
        for event in reanchor["events"]:
            side = event["side"]
            session["previous"][side] = np.array([q[n] for n in session["planners"][side].names])
        decoded = session["decoder"].step(session["chunk"][row], actual)
        tracks = []
        try:
            for side, sl in (("left", slice(3, 12)), ("right", slice(13, 22))):
                planner = session["planners"][side]
                planner.begin_chunk(q, [pose_matrix(decoded["target"][sl])], 1)
                goal = planner.goal(0, q)
                grip = session["grippers"][side].step(decoded["gripper_close"][side])
                commands = []
                for tick in range(self.ticks):
                    target = joint_tick_target(session["previous"][side], goal, tick, True)
                    commanded = planner.command(target, np.array([q[n] for n in planner.names]), self.dt)
                    commands.append(np.r_[commanded, grip])
                tracks.append(
                    Actions(np.asarray(commands), self.dt, target=self.targets[side], units=("rad",) * 7 + ("m",))
                )
                planner.end_target(goal)
                session["previous"][side] = np.asarray(goal).copy()
        except IKFailure:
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
                reanchor=reanchor,
                wall_duration_s=time.monotonic() - started,
            )
        )
        session["row"] += 1
        return ActionBatch(tuple(tracks))


def create_backend(config, *, base):
    return RPLHybridBackend(config, base=base)
