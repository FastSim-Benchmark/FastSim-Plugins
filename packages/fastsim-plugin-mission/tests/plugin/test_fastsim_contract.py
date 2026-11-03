from __future__ import annotations

import asyncio
import hashlib
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from fastsim.api.recording import RUN_LIFECYCLE_SERVICE_ID, RunCompletionReceipt, RunCompletionRequest
from fastsim.api.scenario import SCENARIO_READ_SERVICE_ID, ScenarioIdentity, ScenarioSection
from fastsim.api.services import (
    CONTROL_SERVICE_ID,
    CONTROL_TARGET_SERVICE_ID,
    ControlAxisDescriptor,
    ControlCommandSpaceDescriptor,
    ControlControllerExecutionDescriptor,
    ControlEmbeddedBaseJointDescriptor,
    ControlTargetDescriptor,
)
from fastsim.control import (
    ChunkStatus,
    CompletionPolicy,
    ControlObservationRef,
    ControlSessionError,
    WorldDependencyStamp,
)
from fastsim.plan import freeze
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginServices, PluginStopReason
from fastsim_plugin_mission_test_support.clock import RunClock
from fastsim_plugin_mission_test_support.graphs import serial_task
from fastsim_plugin_mission_test_support.scene import JointScene
from fastsim_plugin_mission_test_support.solvers import bind_solver_model
from fastsim_plugin_mission_test_support.solvers import numeric_plugin_factory as plugin_factory

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_mission.behavior import admit_behavior_task
from fastsim_plugin_mission.plugin import MissionExecutionState, MissionPluginState
from fastsim_plugin_mission.task.result import Err, Ok
from fastsim_plugin_mission.task.unisolver import (
    ArmSolverModelDescriptor,
    ArmSolverReferenceLink,
    FrameId,
    JointState,
    JointTrajectory,
    Pose,
    RobotAttachmentState,
    RobotRootState,
    Transform,
)
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentIdentity,
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldPose,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    CuroboCaptureProjection,
    RobotAlignmentSource,
    solver_joint_state_sha256,
)

ROOT = Path(__file__).resolve().parents[2]


def _action(*, attachment: bool = False) -> dict[str, object]:
    close: dict[str, object] = {
        "kind": "joints",
        "robot": "robot",
        "joints": {"joint1": 0.0, "joint2": 0.0},
    }
    if attachment:
        close["attachment"] = {"operation": "attach", "object": "cube", "link": "body"}
    return {
        "name": "close",
        "type": "grasp" if not attachment else "acquire",
        "robot": "arm",
        "motions": (
            {"close": close}
            if not attachment
            else {
                "pre_grasp": None,
                "grasp": _pose(object_alias="cube"),
                "close": close,
            }
        ),
    }


def _pose(*, object_alias: str | None = None) -> dict[str, object]:
    frame = "world" if object_alias is None else "object"
    pose: dict[str, object] = {
        "source": "inline",
        "frame": frame,
        "data": [
            {
                "name": "target",
                "position": [0.0, 0.0, 0.0],
                "quaternion": [1.0, 0.0, 0.0, 0.0],
            }
        ],
    }
    if object_alias is not None:
        pose["object"] = object_alias
    return {"robot": "robot",
        "kind": "pose",
        "ee": "arm",
        "target": {
            "name": "world_to_ee",
            "pose": pose,
            "trans": [],
        },
    }


def _release_action(*, object_alias: str = "cube") -> dict[str, object]:
    return {
        "name": "release",
        "type": "release",
        "robot": "arm",
        "motions": {
            "open": {
                "kind": "joints",
                "robot": "robot",
                "joints": {"joint1": 0.0, "joint2": 0.0},
                "attachment": {
                    "operation": "detach",
                    "object": object_alias,
                    "link": "body",
                },
            }
        },
    }


def _physical_detach_action(*, object_alias: str = "cube") -> dict[str, object]:
    return {
        "name": "physical-detach",
        "type": "physical_attachment",
        "robot": "arm",
        "motions": {
            "change": {
                "kind": "physical_attachment",
                "robot": "robot",
                "operation": "detach",
                "object": object_alias,
            }
        },
    }


def _navigation_action(
    name: str,
    *,
    x: float,
    y: float,
    yaw: float,
    solver_profile: str | None = None,
) -> dict[str, object]:
    navigation: dict[str, object] = {"robot": "robot",
        "kind": "navigation",
        "free_joints": ["base_x", "base_y", "base_yaw"],
        "pose": {"x": x, "y": y, "yaw": yaw},
    }
    if solver_profile is not None:
        navigation["solver_profile"] = solver_profile
    return {
        "name": name,
        "type": "navigate",
        "robot": "mobile_robot",
        "motions": {"navigate": navigation},
    }


def _binding(*, config: dict[str, object] | None = None) -> PluginBinding:
    manifest = ROOT / "src/fastsim_plugin_mission/catalog/mission.yaml"
    return PluginBinding(
        instance="mission",
        component=freeze(
            {
                "identity": PLUGIN_ID,
                "version": PLUGIN_VERSION,
                "variant": "pybullet",
                "manifest_sha256": hashlib.sha256(manifest.read_bytes()).hexdigest(),
            }
        ),
        role="control_producer",
        requirements=freeze({}),
        bindings=freeze({"arm": "robots.arm"}),
        access=freeze({"control": {"arm": ["arm"]}, "observe": [], "services": []}),
        session=freeze({}),
        config=freeze(
            {"blueprint": {"control_enabled": False}, **(config
            or {
                "motion_duration_s": 0.1,
                "motion_timeout_s": 30.0,
                "solvers": {},
            })}
        ),
    )


class _Scenario:
    service_id = SCENARIO_READ_SERVICE_ID
    available_sections = (ScenarioSection.SCENE, ScenarioSection.BEHAVIOR)

    def __init__(self, run_id: str, plan_digest: str) -> None:
        self._identity = ScenarioIdentity(run_id, plan_digest, "b" * 64, "inline", None)
        self._values = {
            ScenarioSection.SCENE: freeze(
                {
                    "robots": {
                        "arm": {
                            "id": "robots.arm",
                            "pose": {
                                "xyz_m": [0.0, 0.0, 0.0],
                                "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                            },
                            "initial_state": {
                                "joints": {
                                    "joint1": {"position": 0.4, "velocity": 0.0},
                                    "joint2": {"position": 0.5, "velocity": 0.0},
                                }
                            },
                        }
                    }
                }
            ),
            ScenarioSection.BEHAVIOR: freeze({"task": serial_task([_action()])}),
        }

    def identity(self) -> ScenarioIdentity:
        return self._identity

    def get(self, section: ScenarioSection | str):
        return self._values.get(ScenarioSection(section))


class _Targets:
    service_id = CONTROL_TARGET_SERVICE_ID

    def __init__(self) -> None:
        controller = "joint.passthrough@1"
        command = ControlCommandSpaceDescriptor(
            "joint.position@1",
            (controller,),
            (
                ControlAxisDescriptor("joint1", ("rad",)),
                ControlAxisDescriptor("joint2", ("rad",)),
            ),
            "forbidden",
            None,
            None,
            {},
        )
        self.descriptors = (
            ControlTargetDescriptor(
                "arm",
                "robots.arm",
                "arm",
                (controller,),
                (ControlControllerExecutionDescriptor(controller, ("hold",), True),),
                ("joint.position@1",),
                (command,),
                100.0,
            ),
        )

    def get(self, binding_role: str, resource_group: str) -> ControlTargetDescriptor:
        for descriptor in self.descriptors:
            if (descriptor.binding_role, descriptor.resource_group) == (binding_role, resource_group):
                return descriptor
        raise KeyError((binding_role, resource_group))


class _Events:
    service_id = "fastsim.event.publish@1"

    def __init__(self) -> None:
        self.events: list[tuple[str, dict[str, object]]] = []

    def publish(self, topic: str, payload=None):
        detached = dict(payload or {})
        self.events.append((topic, detached))
        return SimpleNamespace(topic=topic, payload=detached)


class _Lifecycle:
    service_id = RUN_LIFECYCLE_SERVICE_ID

    def __init__(self, session: _ExecutionSession | None = None) -> None:
        self.session = session
        self.requests: list[RunCompletionRequest] = []

    @property
    def snapshot(self):
        winner = self.requests[0] if self.requests else None
        return SimpleNamespace(
            run_id="run-mission", plan_digest="a" * 64,
            winning_request=None if winner is None else {
                "request_id": winner.request_id,
                "requester_instance": "mission",
                "completion_sequence": 1,
                "outcome": winner.outcome.value,
                "reason_code": winner.reason_code,
            },
        )

    def request_completion(self, request: RunCompletionRequest) -> RunCompletionReceipt:
        if self.session is not None:
            assert self.session.closed is True
        self.requests.append(request)
        return RunCompletionReceipt(request.request_id, "mission", 1, True, "mission", 1)


class _FailFirstSuccessfulCompletionLifecycle(_Lifecycle):
    def __init__(self, session: _ExecutionSession) -> None:
        super().__init__(session)
        self.attempts: list[RunCompletionRequest] = []

    def request_completion(self, request: RunCompletionRequest) -> object:
        self.attempts.append(request)
        if len(self.attempts) == 1:
            assert request.outcome.value == "succeeded"
            raise RuntimeError("completion admission failed")
        return super().request_completion(request)


def _navigation_descriptor() -> ControlTargetDescriptor:
    controller = "joint.passthrough@1"
    axes = (
        ControlAxisDescriptor("base_x", ("m",)),
        ControlAxisDescriptor("base_y", ("m",)),
        ControlAxisDescriptor("base_yaw", ("rad",)),
    )
    spaces = (
        ControlCommandSpaceDescriptor(
            "joint.position@1",
            (controller,),
            axes,
            "forbidden",
            None,
            None,
            {},
            unit_rule="exact",
        ),
        ControlCommandSpaceDescriptor(
            "joint.trajectory_point@1",
            (controller,),
            axes,
            "forbidden",
            None,
            None,
            {},
            unit_rule="exact",
        ),
    )
    return ControlTargetDescriptor(
        "mobile_robot",
        "robots.mobile_robot",
        "mobile_base",
        (controller,),
        (ControlControllerExecutionDescriptor(controller, ("hold",), True),),
        tuple(space.command_space_id for space in spaces),
        spaces,
        100.0,
        ControlEmbeddedBaseJointDescriptor(
            "test-mobile-base-v1",
            ("base_x", "base_y", "base_yaw"),
            ("m", "m", "rad"),
            ("holonomic",),
            controller,
        ),
    )


_MOBILE_CARRIER_JOINTS = ("base_x", "base_y", "base_yaw")
_RIGHT_ARM_JOINTS = tuple(f"right_joint{index}" for index in range(1, 8))
_MOBILE_MANIPULATION_RIGHT_JOINTS = (*_MOBILE_CARRIER_JOINTS, *_RIGHT_ARM_JOINTS)


def _mobile_manipulation_right_descriptor(
    joint_names: tuple[str, ...] = _MOBILE_MANIPULATION_RIGHT_JOINTS,
) -> ControlTargetDescriptor:
    controller = "joint.passthrough@1"
    axes = tuple(
        ControlAxisDescriptor(
            name,
            ("m",) if name in _MOBILE_CARRIER_JOINTS[:2] else ("rad",),
        )
        for name in joint_names
    )
    spaces = tuple(
        ControlCommandSpaceDescriptor(
            command_space,
            (controller,),
            axes,
            "forbidden",
            None,
            None,
            {},
            unit_rule="exact",
        )
        for command_space in ("joint.position@1", "joint.trajectory_point@1")
    )
    return ControlTargetDescriptor(
        "arm",
        "robots.arm",
        "mobile_manipulation_right",
        (controller,),
        (ControlControllerExecutionDescriptor(controller, ("hold",), True),),
        tuple(space.command_space_id for space in spaces),
        spaces,
        100.0,
    )


class _NavigationTargets:
    service_id = CONTROL_TARGET_SERVICE_ID
    descriptors = (_navigation_descriptor(),)

    def get(self, binding_role: str, resource_group: str) -> ControlTargetDescriptor:
        descriptor = self.descriptors[0]
        if (descriptor.binding_role, descriptor.resource_group) == (binding_role, resource_group):
            return descriptor
        raise KeyError((binding_role, resource_group))


def _production_shaped_mobile_targets(
    joint_ids: tuple[str, ...] = _MOBILE_MANIPULATION_RIGHT_JOINTS,
) -> SimpleNamespace:
    mobile_base = replace(
        _navigation_descriptor(),
        binding_role="arm",
        entity_id="robots.arm",
        resource_group="mobile_base",
    )
    return SimpleNamespace(
        descriptors=(mobile_base, _mobile_manipulation_right_descriptor(joint_ids)),
    )


def _mobile_manipulation_action() -> dict[str, object]:
    action = _action()
    close = action["motions"]["close"]
    close["arm"] = "mobile_manipulation_right"
    close["solver_profile"] = "arm_solver"
    close["joints"] = {"right_joint1": 0.25}
    return action


def _mobile_curobo_plugin():
    return bind_solver_model(plugin_factory().create(_binding()), names=_MOBILE_MANIPULATION_RIGHT_JOINTS)


class _Control:
    service_id = CONTROL_SERVICE_ID

    def __init__(self, session=None) -> None:
        self.session = session

    async def open_session(self, timeout=None):
        if self.session is None:
            raise AssertionError("prepare must not open a control session")
        return self.session


def test_factory_manifest_and_index_share_one_identity() -> None:
    descriptor = plugin_factory().descriptor
    assert (descriptor.plugin_id, descriptor.plugin_version, descriptor.api_version) == (
        PLUGIN_ID,
        PLUGIN_VERSION,
        PLUGIN_API_VERSION,
    )
    manifest_path = ROOT / "src/fastsim_plugin_mission/catalog/mission.yaml"
    index_path = manifest_path.with_name("index.yaml")
    manifest = yaml.safe_load(manifest_path.read_text(encoding="utf-8"))
    index = yaml.safe_load(index_path.read_text(encoding="utf-8"))
    assert manifest["schema"] == "fastsim-component/2"
    assert (manifest["id"], manifest["version"]) == (PLUGIN_ID, PLUGIN_VERSION)
    assert manifest["semantics"]["plugin"]["scenario_inputs"] == {
        "scene": "required",
        "behavior": "required",
        "evaluation": "optional",
    }
    services = manifest["semantics"]["plugin"]["services"]
    assert services["required"][:5] == [
        "control",
        "control.targets",
        "event.publish",
        "run.lifecycle",
        "scenario.read",
    ]
    assert services["required"][5:] == ["run.info"]
    assert services["optional"] == [
        "checkpoint",
        "scene.query",
        "observations",
        "fluid.emitters",
        {
            "service": "planning.capture",
            "when": {"path": "world_capture.enabled", "equals": True},
        },
        "scene.command",
        "visualization",
        {
            "service": "physics.pause",
            "when": {"path": "pause_during_arm_planning", "equals": True},
        },
    ]
    assert manifest["defaults"]["checkpoint"] == {"enabled": False}
    assert manifest["defaults"]["world_capture"] == {"enabled": False, "geometry": False}
    assert manifest["defaults"]["postprocess"] == {
        "position_tolerance_m": 0.001,
        "position_tolerance_rad": 0.05,
        "accept_controller_settle_timeout": False,
    }
    assert (
        index["components"][PLUGIN_ID]["releases"][PLUGIN_VERSION]["sha256"]
        == hashlib.sha256(manifest_path.read_bytes()).hexdigest()
    )


def test_behavior_task_is_the_only_accepted_behavior_shape() -> None:
    admitted = admit_behavior_task(freeze({"task": serial_task([_action()])}), task_name="mission")
    assert isinstance(admitted, Ok)
    assert admitted.value.blueprint.schema == "mission-blueprint/3"
    assert admitted.value.blueprint.linear_action_nodes() == ("close",)

    extra = admit_behavior_task(freeze({"task": serial_task([_action()]), "schema": "legacy"}), task_name="mission")
    assert isinstance(extra, Err)
    assert extra.error.code == "BEHAVIOR_FIELDS_INVALID"


def test_factory_decodes_inline_mission_solver_configuration() -> None:
    plugin = plugin_factory().create(
        _binding(
            config={
                "motion_duration_s": 0.1,
                "motion_timeout_s": 30.0,
                "solvers": {
                    "navigation": {
                        "backend": "fastsim_navigation",
                        "role": "navigation",
                        "config": {},
                    }
                },
            }
        )
    )

    solver = plugin.solver_configuration.solvers[0]
    assert solver.key == "navigation"
    assert solver.config.allow_reverse is True
    assert solver.config.allow_in_place_rotation is True


def test_checkpoint_config_and_resume_prefix_reconstruct_curobo_payload(tmp_path: Path) -> None:
    checkpoint = tmp_path / "before-place.fsc"
    next_checkpoint = tmp_path / "before-detach.fsc"
    plugin = plugin_factory().create(
        _binding(
            config={
                "checkpoint": {
                    "enabled": True,
                    "before_node": "place",
                    "path": str(checkpoint),
                    "additional": [
                        {
                            "before_node": "detach",
                            "path": str(next_checkpoint),
                        }
                    ],
                },
                "solvers": {},
            }
        )
    )
    assert plugin._checkpoint_config == mission_module._CheckpointConfig(
        "place",
        checkpoint.resolve(),
        (mission_module._CheckpointBoundary("detach", next_checkpoint.resolve()),),
    )

    admitted = admit_behavior_task(
        freeze(
            {
                "task": serial_task([
                    {
                        "name": "curobo-attach",
                        "type": "curobo_attachment",
                        "robot": "arm",
                        "motions": {
                            "change": {"robot": "robot",
                                "kind": "curobo_attachment",
                                "solver_profile": "arm_solver",
                                "operation": "attach",
                                "object": "cube",
                            }
                        },
                    },
                    {
                        "name": "place",
                        "type": "grasp",
                        "robot": "arm",
                        "motions": {"close": _action()["motions"]["close"]},
                    },
                    {
                        "name": "detach",
                        "type": "curobo_attachment",
                        "robot": "arm",
                        "motions": {
                            "change": {"robot": "robot",
                                "kind": "curobo_attachment",
                                "solver_profile": "arm_solver",
                                "operation": "detach",
                                "object": "cube",
                            }
                        },
                    },
                ])
            }
        ),
        task_name="mission",
    )
    assert isinstance(admitted, Ok)
    assert plugin._checkpoint_actions(admitted.value) == (
        (mission_module._CheckpointBoundary("place", checkpoint.resolve()), 2),
        (mission_module._CheckpointBoundary("detach", next_checkpoint.resolve()), 3),
    )
    motion_count, selections = plugin._resume_prefix_state(
        admitted.value,
        2,
        {"cube": "objects.cube"},
    )
    assert motion_count == 1
    assert selections["arm_solver"].object_entity_id == "objects.cube"


def test_startup_checkpoint_identity_comes_only_from_initial_restore_event() -> None:
    class Subscription:
        def __init__(self) -> None:
            self.events = [
                SimpleNamespace(event_kind="prepared", details={}),
                SimpleNamespace(
                    event_kind="checkpoint_restored",
                    details={"checkpoint_id": "before-place", "initial_commit": True},
                ),
            ]
            self.closed = False

        def get(self, timeout: float = 0.0):
            assert timeout == 0.0
            if not self.events:
                raise TimeoutError
            return self.events.pop(0)

        def close(self) -> None:
            self.closed = True

    subscription = Subscription()
    lifecycle = SimpleNamespace(
        subscribe=lambda **kwargs: subscription,
    )
    assert mission_module.MissionPlugin._startup_checkpoint_id(lifecycle) == "before-place"
    assert subscription.closed is True


def test_explicit_attachments_are_admitted_while_unsupported_pose_motion_is_rejected() -> None:
    attachments = admit_behavior_task(
        freeze(
            {
                "task": serial_task([
                    {
                        "name": "physical-attach",
                        "type": "physical_attachment",
                        "robot": "arm",
                        "motions": {
                            "change": {
                                "kind": "physical_attachment",
                                "robot": "robot",
                                "operation": "attach",
                                "object": "cube",
                                "link": "body",
                            }
                        },
                    },
                    {
                        "name": "curobo-attach",
                        "type": "curobo_attachment",
                        "robot": "arm",
                        "motions": {
                            "change": {"robot": "robot",
                                "kind": "curobo_attachment",
                                "solver_profile": "left_curobo",
                                "operation": "attach",
                                "object": "cube",
                            }
                        },
                    },
                ])
            }
        ),
        task_name="mission",
    )
    assert isinstance(attachments, Ok)

    legacy_tail = admit_behavior_task(freeze({"task": serial_task([_release_action()])}), task_name="mission")
    assert isinstance(legacy_tail, Err)
    assert legacy_tail.error.code == "ACTION_INVALID"

    pose = admit_behavior_task(
        freeze(
            {
                "task": serial_task([
                    {
                        "name": "move",
                        "type": "move",
                        "robot": "arm",
                        "motions": {"move": _pose()},
                    }
                ])
            }
        ),
        task_name="mission",
    )
    # Preparation resolves the concrete solver for admitted Pose DTOs.
    assert isinstance(pose, Ok)


def test_navigation_solver_profile_is_admitted_for_runtime_resolution() -> None:
    planned_navigation = admit_behavior_task(
        freeze(
            {
                "task": serial_task([
                    _navigation_action(
                        "planned-navigation",
                        x=1.0,
                        y=2.0,
                        yaw=0.0,
                        solver_profile="navigation",
                    )
                ])
            }
        ),
        task_name="mission",
    )
    assert isinstance(planned_navigation, Ok)
    assert planned_navigation.value.units[0].motion_list[0].solver_profile == "navigation"


def test_joint_solver_profile_is_admitted_for_runtime_resolution() -> None:
    action = _action()
    action["motions"]["close"]["solver_profile"] = "left_curobo"

    admitted = admit_behavior_task(freeze({"task": serial_task([action])}), task_name="mission")

    assert isinstance(admitted, Ok)
    assert admitted.value.units[0].motion_list[0].solver_profile == "left_curobo"


def test_pose_solver_profile_is_admitted_for_curobo_v2_pose_mapping() -> None:
    motion = _pose()
    motion["solver_profile"] = "left_curobo"

    admitted = admit_behavior_task(
        freeze(
            {
                "task": serial_task([
                    {
                        "name": "move",
                        "type": "move",
                        "robot": "arm",
                        "motions": {"move": motion},
                    }
                ])
            }
        ),
        task_name="mission",
    )

    assert isinstance(admitted, Ok)
    assert admitted.value.units[0].motion_list[0].solver_profile == "left_curobo"


def test_canonical_pick_with_profiled_grasp_and_lift_is_admitted() -> None:
    grasp = _pose(object_alias="cube")
    grasp["solver_profile"] = "left_curobo"
    lift = _pose()
    lift["solver_profile"] = "left_curobo"
    admitted = admit_behavior_task(
        freeze(
            {
                "task": serial_task([
                    {
                        "name": "pick-cube",
                        "type": "pick",
                        "robot": "arm",
                        "motions": {
                            "pre_grasp": None,
                            "grasp": grasp,
                            "close": {
                                "kind": "joints",
                                "robot": "robot",
                                "joints": {"joint1": 0.0, "joint2": 0.0},
                            },
                            "lift": lift,
                            "orient": None,
                        },
                    }
                ])
            }
        ),
        task_name="mission",
    )

    assert isinstance(admitted, Ok)
    motions = admitted.value.units[0].motion_list
    assert [motion.name for motion in motions] == ["grasp", "close", "lift"]


def test_direct_navigation_is_admitted_without_a_solver_profile() -> None:
    admitted = admit_behavior_task(
        freeze({"task": serial_task([_navigation_action("segment-1", x=5.2, y=2.3, yaw=0.0)])}),
        task_name="mission",
    )
    assert isinstance(admitted, Ok)


def test_arm_and_navigation_profiles_prepare_in_one_task_owned_session(monkeypatch) -> None:
    arm = _action()
    arm["motions"]["close"]["solver_profile"] = "arm_solver"
    behavior = freeze(
        {
            "task": serial_task([
                arm,
                _navigation_action(
                    "navigate",
                    x=1.0,
                    y=0.0,
                    yaw=0.0,
                    solver_profile="navigation_solver",
                ),
            ])
        }
    )
    admitted = admit_behavior_task(behavior, task_name="mission")
    assert isinstance(admitted, Ok)
    recorded: list[tuple[object, ...]] = []

    class Session:
        def prepare(self):
            return SolverOk(None)

        def close(self):
            return SolverOk(None)

    session = Session()

    class Sessions:
        @staticmethod
        def create(specs, *, backend_registry, fixed_models):
            assert backend_registry is not None
            recorded.append(tuple(specs))
            return SolverOk(session)

    monkeypatch.setattr(mission_module, "UniSolverSession", Sessions)
    plugin = plugin_factory().create(
        _binding(
            config={
                "solvers": {
                    "arm_solver": {
                        "backend": "curobo",
                        "role": "arm",
                        "config": {
                            "robot_config": {"robot_cfg": {}},
                            "world_filter_radius": 3.0,
                            "publish_model_descriptor": True,
                        },
                    },
                    "navigation_solver": {
                        "backend": "fastsim_navigation",
                        "role": "navigation",
                        "config": {},
                    },
                }
            }
        )
    )

    prepared = plugin._prepare_solver_session(admitted.value)

    assert prepared is session
    assert len(recorded) == 1
    assert tuple(spec.key for spec in recorded[0]) == ("arm_solver", "navigation_solver")
    assert tuple(spec.role.value for spec in recorded[0]) == ("arm", "navigation")


def test_lula_pose_profile_prepares_and_binds_its_exact_control_group(
    monkeypatch,
) -> None:
    pose = _pose()
    pose["solver_profile"] = "lula_lift"
    pose["ee"] = "tool"
    admitted = admit_behavior_task(
        freeze(
            {
                "task": serial_task([
                    {
                        "name": "lift",
                        "type": "move",
                        "robot": "arm",
                        "motions": {"move": pose},
                    }
                ])
            }
        ),
        task_name="mission",
    )
    assert isinstance(admitted, Ok)
    recorded: list[tuple[object, ...]] = []

    class Session:
        def prepare(self):
            return SolverOk(None)

        def close(self):
            return SolverOk(None)

        def arm_joint_names(self, _profile):
            return SolverOk(("joint1", "joint2"))

    session = Session()

    class Sessions:
        @staticmethod
        def create(specs, *, backend_registry, fixed_models):
            assert backend_registry is not None
            recorded.append(tuple(specs))
            return SolverOk(session)

    monkeypatch.setattr(mission_module, "UniSolverSession", Sessions)
    plugin = plugin_factory().create(
        _binding(
            config={
                "solvers": {
                    "lula_lift": {
                        "backend": "lula",
                        "role": "arm",
                        "config": {
                            "robot_description_path": "robot_description.yaml",
                            "urdf_path": "robot.urdf",
                            "end_effector_frame": "tool",
                        },
                    }
                }
            }
        )
    )

    prepared = plugin._prepare_solver_session(admitted.value)
    assert prepared is session
    assert tuple(spec.backend_id for spec in recorded[0]) == ("lula",)

    targets = _Targets()
    plugin._navigation_groups, plugin._targets = plugin._preflight_targets(
        admitted.value,
        targets,
        _Scenario("run-mission", "a" * 64).get(ScenarioSection.SCENE),
        require_locked_positions=False,
    )
    plugin._validate_arm_solver_targets(admitted.value, session, targets)

    assert plugin._arm_profile_targets[("lula_lift", "arm")].joint_ids == (
        "joint1",
        "joint2",
    )
    assert plugin._curobo_profile_targets == {}


def test_lula_root_frame_uses_the_captured_live_link_pose() -> None:
    planning = SimpleNamespace(
        scene_catalog=SimpleNamespace(
            links=(
                SimpleNamespace(
                    entity_id="robots.arm",
                    authored_name="mobile_base_link",
                    link_id="link.mobile-base",
                ),
            )
        ),
        scene_state=SimpleNamespace(
            sequence=17,
            entity_states=(
                SimpleNamespace(
                    entity_id="robots.arm",
                    pose=SimpleNamespace(frame_id="world"),
                ),
            ),
            link_states=(
                SimpleNamespace(
                    link_id="link.mobile-base",
                    pose=SimpleNamespace(
                        frame_id="world",
                        xyz_m=(1.0, 2.0, 3.0),
                        quat_xyzw=(0.0, 0.0, 0.6, 0.8),
                    ),
                ),
            ),
        ),
    )

    root = mission_module.MissionPlugin._captured_lula_robot_root(
        planning,
        SimpleNamespace(entity_id="robots.arm"),
        FrameId.world(),
        robot_root_frame="mobile_base_link",
    )

    assert root.robot_id == "robots.arm"
    assert root.revision == 17
    assert root.pose.position == pytest.approx((1.0, 2.0, 3.0))
    assert root.pose.quaternion == pytest.approx((0.8, 0.0, 0.0, 0.6))


def test_lula_trajectory_is_resampled_onto_the_exact_control_cadence() -> None:
    trajectory = JointTrajectory(
        frame_id=FrameId.world(),
        joint_names=("joint1", "joint2"),
        position=((0.0, 0.0), (1.0, 2.0), (2.0, 4.0)),
        dt=0.016815278614469624,
    )

    resampled = mission_module.MissionPlugin._resample_lula_trajectory(
        trajectory,
        max_command_rate_hz=60.0,
    )

    assert resampled.dt == pytest.approx(1.0 / 60.0)
    assert len(resampled.position) == 4
    assert resampled.position[0] == trajectory.position[0]
    assert resampled.position[-1] == trajectory.position[-1]
    assert resampled.position[1][0] == pytest.approx((1.0 / 60.0) / trajectory.dt)
    assert resampled.position[2][0] == pytest.approx(2.0 * (1.0 / 60.0) / trajectory.dt)
    assert resampled.velocity is None


def test_lula_trajectory_on_control_cadence_is_unchanged() -> None:
    trajectory = JointTrajectory(
        frame_id=FrameId.world(),
        joint_names=("joint1",),
        position=((0.0,), (1.0,), (2.0,)),
        dt=1.0 / 60.0,
    )

    resampled = mission_module.MissionPlugin._resample_lula_trajectory(
        trajectory,
        max_command_rate_hz=60.0,
    )

    assert resampled.dt == trajectory.dt
    assert resampled.position == trajectory.position


def test_joint_profile_requires_an_arm_solver_declaration() -> None:
    action = _action()
    action["motions"]["close"]["solver_profile"] = "wrong_role"
    admitted = admit_behavior_task(freeze({"task": serial_task([action])}), task_name="mission")
    assert isinstance(admitted, Ok)
    plugin = plugin_factory().create(
        _binding(
            config={
                "solvers": {
                    "wrong_role": {
                        "backend": "fastsim_navigation",
                        "role": "navigation",
                        "config": {},
                    }
                }
            }
        )
    )

    with pytest.raises(PluginContractError, match="does not select an arm backend"):
        plugin._prepare_solver_session(admitted.value)


def test_arm_solver_model_joint_layout_must_exactly_match_the_control_group() -> None:
    action = _action()
    action["motions"]["close"]["solver_profile"] = "arm_solver"
    admitted = admit_behavior_task(freeze({"task": serial_task([action])}), task_name="mission")
    assert isinstance(admitted, Ok)
    plugin = bind_solver_model(plugin_factory().create(_binding()), names=("joint1", "joint2"))
    plugin._blueprint_scene_query = JointScene(_Targets().descriptors)
    plugin._navigation_groups, plugin._targets = plugin._preflight_targets(
        admitted.value,
        _Targets(),
        _Scenario("run-mission", "a" * 64).get(ScenarioSection.SCENE),
        require_locked_positions=False,
    )
    mismatched = ArmSolverModelDescriptor(
        model_id="test-arm",
        model_sha256="b" * 64,
        root_link="base_link",
        joint_names=("joint2", "joint1"),
        reference_links=(ArmSolverReferenceLink("base_link", Transform()),),
    )
    session = SimpleNamespace(arm_joint_names=lambda _profile: SolverOk(mismatched.joint_names))

    with pytest.raises(PluginContractError, match="complete ordered robot joint layout"):
        plugin._validate_arm_solver_targets(admitted.value, session, _Targets())


def test_standalone_curobo_attachment_resolves_target_from_solver_model() -> None:
    action = {
        "name": "add-cube-to-curobo",
        "type": "curobo_attachment",
        "robot": "arm",
        "motions": {
            "change": {"robot": "robot",
                "kind": "curobo_attachment",
                "solver_profile": "arm_solver",
                "operation": "attach",
                "object": "cube",
            }
        },
    }
    admitted = admit_behavior_task(freeze({"task": serial_task([action])}), task_name="mission")
    assert isinstance(admitted, Ok)
    targets = _Targets()
    plugin = bind_solver_model(plugin_factory().create(_binding()), names=("joint1", "joint2"))
    plugin._navigation_groups, plugin._targets = plugin._preflight_targets(
        admitted.value,
        targets,
        _Scenario("run-mission", "a" * 64).get(ScenarioSection.SCENE),
        require_locked_positions=False,
    )
    model = ArmSolverModelDescriptor(
        model_id="test-arm",
        model_sha256="b" * 64,
        root_link="base_link",
        joint_names=("joint1", "joint2"),
        reference_links=(ArmSolverReferenceLink("base_link", Transform()),),
    )
    session = SimpleNamespace(
        arm_model_descriptor=lambda _profile: SolverOk(model),
        arm_joint_names=lambda _profile: SolverOk(model.joint_names),
        arm_locked_joint_positions=lambda _profile: SolverOk(()),
    )

    plugin._validate_arm_solver_targets(admitted.value, session, targets)

    assert plugin._curobo_profile_targets == {("arm_solver", "arm"): plugin._targets["arm", "arm"]}


def test_arm_solver_model_itself_declares_active_base_axes() -> None:
    action = _action()
    action["motions"]["close"]["solver_profile"] = "arm_solver"
    action["motions"]["close"]["joints"] = {"base_x": 0.0, "base_y": 0.0, "base_yaw": 0.0}
    admitted = admit_behavior_task(
        freeze({"task": serial_task([action])}),
        task_name="mission",
    )
    assert isinstance(admitted, Ok)
    base_descriptor = replace(
        _navigation_descriptor(),
        binding_role="arm",
        entity_id="robots.arm",
        resource_group="arm",
    )
    targets = SimpleNamespace(descriptors=(base_descriptor,))
    plugin = bind_solver_model(plugin_factory().create(_binding()), names=("base_x", "base_y", "base_yaw"))
    plugin._blueprint_scene_query = JointScene(targets.descriptors)
    plugin._navigation_groups, plugin._targets = plugin._preflight_targets(
        admitted.value,
        targets,
        _Scenario("run-mission", "a" * 64).get(ScenarioSection.SCENE),
        require_locked_positions=False,
    )
    model = ArmSolverModelDescriptor(
        model_id="invalid-mobile-arm",
        model_sha256="b" * 64,
        root_link="base_link",
        joint_names=("base_x", "base_y", "base_yaw"),
        reference_links=(ArmSolverReferenceLink("base_link", Transform()),),
    )
    session = SimpleNamespace(
        arm_model_descriptor=lambda _profile: SolverOk(model),
        arm_joint_names=lambda _profile: SolverOk(model.joint_names),
        arm_locked_joint_positions=lambda _profile: SolverOk(()),
    )

    plugin._validate_arm_solver_targets(admitted.value, session, targets)

    assert plugin._planned_carrier_joints == {
        ("arm_solver", "arm", "arm"): ("base_x", "base_y", "base_yaw")
    }


def test_arm_solver_model_can_atomically_plan_complete_manifest_base_axes() -> None:
    action = _mobile_manipulation_action()
    admitted = admit_behavior_task(freeze({"task": serial_task([action])}), task_name="mission")
    assert isinstance(admitted, Ok)
    targets = _production_shaped_mobile_targets()
    mobile_base, mobile_manipulation = targets.descriptors
    assert mobile_base.resource_group == "mobile_base"
    assert mobile_base.embedded_base_joints is not None
    assert mobile_base.embedded_base_joints.physical_joint_names == _MOBILE_CARRIER_JOINTS
    assert mobile_manipulation.resource_group == "mobile_manipulation_right"
    assert mobile_manipulation.embedded_base_joints is None
    assert tuple(axis.name for axis in mobile_manipulation.command_spaces[0].axes) == (
        _MOBILE_MANIPULATION_RIGHT_JOINTS
    )
    plugin = _mobile_curobo_plugin()
    plugin._blueprint_scene_query = JointScene(targets.descriptors)
    plugin._navigation_groups, plugin._targets = plugin._preflight_targets(
        admitted.value,
        targets,
        _Scenario("run-mission", "a" * 64).get(ScenarioSection.SCENE),
        require_locked_positions=False,
    )
    model = ArmSolverModelDescriptor(
        model_id="mobile-arm",
        model_sha256="b" * 64,
        root_link="base_link",
        joint_names=(*_MOBILE_CARRIER_JOINTS, *_RIGHT_ARM_JOINTS),
        reference_links=(ArmSolverReferenceLink("base_link", Transform()),),
    )
    session = SimpleNamespace(
        arm_model_descriptor=lambda _profile: SolverOk(model),
        arm_joint_names=lambda _profile: SolverOk(model.joint_names),
        arm_locked_joint_positions=lambda _profile: SolverOk((("gripper_joint", -0.7),)),
    )

    plugin._validate_arm_solver_targets(admitted.value, session, targets)

    assert plugin._planned_carrier_joints == {
        ("arm_solver", "arm", "mobile_manipulation_right"): _MOBILE_CARRIER_JOINTS
    }

    target = plugin._targets["arm", "mobile_manipulation_right"]
    overlapping = replace(
        target,
        group="overlapping_base",
        joint_ids=_MOBILE_CARRIER_JOINTS,
        positions=(0.0, 0.0, 0.0),
        position_units=("m", "m", "rad"),
    )
    plugin._targets["arm", "overlapping_base"] = overlapping
    final_positions = (0.1, -0.2, 0.3, 0.4, 0.5, 0.6, 0.7, 0.8, 0.9, 1.0)
    plugin._commit_target_positions(target, final_positions)
    assert overlapping.positions == (0.1, -0.2, 0.3)

    start = JointState(
        "robots.arm",
        FrameId("frame.world"),
        model.joint_names,
        (0.0,) * 10,
        revision=1,
    )
    trajectory = JointTrajectory(
        FrameId("frame.world"),
        model.joint_names,
        ((0.0,) * 10, (0.05, -0.1, 0.15, 0.2, 0.25, 0.3, 0.35, 0.4, 0.45, 0.5), final_positions),
        dt=0.1,
    )
    plugin._validate_profiled_arm_trajectory(
        trajectory,
        target=target,
        start=start,
        goal=None,
        solver_profile="arm_solver",
        planned_carrier_joint_ids=_MOBILE_CARRIER_JOINTS,
        tolerance=1.0e-5,
    )
    stationary_state = JointState(
        "robots.arm",
        FrameId("frame.world"),
        model.joint_names,
        trajectory.position[0],
        velocity=(0.0,) * 10,
        revision=2,
    )
    c0_evidence = plugin._planned_carrier_stationary_evidence(
        stationary_state,
        target,
        _MOBILE_CARRIER_JOINTS,
        phase="C0",
    )
    c1_evidence = plugin._planned_carrier_stationary_evidence(
        stationary_state,
        target,
        _MOBILE_CARRIER_JOINTS,
        phase="C1",
    )
    moving_carrier_state = JointState(
        "robots.arm",
        FrameId("frame.world"),
        model.joint_names,
        trajectory.position[0],
        velocity=(0.0, 2.0001e-2, 0.0, *((0.0,) * 7)),
        revision=2,
    )
    with pytest.raises(PluginContractError, match="C1 capture requires a stationary base"):
        plugin._planned_carrier_stationary_evidence(
            moving_carrier_state,
            target,
            _MOBILE_CARRIER_JOINTS,
            phase="C1",
        )
    missing_velocity_state = JointState(
        "robots.arm",
        FrameId("frame.world"),
        model.joint_names,
        trajectory.position[0],
        revision=2,
    )
    with pytest.raises(PluginContractError, match="C0 capture omitted physical joint velocity"):
        plugin._planned_carrier_stationary_evidence(
            missing_velocity_state,
            target,
            _MOBILE_CARRIER_JOINTS,
            phase="C0",
        )
    observation = ControlObservationRef(
        "run-mission",
        1,
        10,
        0.5,
        1,
        1,
        "fastsim-observation/1",
    )
    revalidation = SimpleNamespace(
        result=SimpleNamespace(
            dependency=WorldDependencyStamp(1, "scene-1", "collision-1"),
            validated_observation_ref=observation,
        ),
        validated_at=SimpleNamespace(run_id="run-mission", generation=1),
        provenance_details={"capture_id": "capture-1"},
    )
    locked_evidence = mission_module._LockedJointCaptureEvidence(
        joint_ids=("gripper_joint",),
        overlay_positions=(-0.7,),
        positions=(-0.7,),
        velocities=(0.0,),
        position_units=("rad",),
        state_sha256="c" * 64,
        carrier_joint_ids=(),
        carrier_position_units=(),
        carrier_state_sha256=None,
        non_carrier_velocity_diagnostic_outlier_joint_ids=(),
    )
    handoff_evidence = mission_module._LockedJointHandoffEvidence(
        elapsed_s=0.01,
        projection_horizon_s=0.1,
        position_abs_tolerance_si=1.0e-5,
        maximum_position_drift_si=0.0,
        maximum_observed_secant_drift_rate_si_per_s=0.0,
        maximum_projected_position_envelope_si=0.0,
        outlier_joint_ids=(),
        evidence_sha256="d" * 64,
    )
    chunk = plugin._arm_control_chunk(
        SimpleNamespace(session_id="session-1"),
        revalidation,
        target=target,
        trajectory=trajectory,
        solver_profile="arm_solver",
        locked_evidence=locked_evidence,
        locked_handoff_evidence=handoff_evidence,
        planned_carrier_c0_evidence=c0_evidence,
        planned_carrier_c1_evidence=c1_evidence,
        ordinal=1,
        attempt=0,
    )

    assert len(chunk.tracks) == 1
    track = chunk.tracks[0]
    assert track.resource.entity_id.value == "robots.arm"
    assert track.resource.group.value == "mobile_manipulation_right"
    assert len(track.frames) == len(trajectory.position)
    assert tuple(frame.axes for frame in track.frames) == (model.joint_names,) * len(trajectory.position)
    assert tuple(frame.units for frame in track.frames) == (target.position_units,) * len(trajectory.position)
    assert tuple(frame.values for frame in track.frames) == trajectory.position
    assert all(len(frame.axes) == len(frame.values) == len(frame.units) == 10 for frame in track.frames)
    assert chunk.provenance.details["physical_base_control_submission"] == "atomic_with_arm"

    invalid_yaw = JointTrajectory(
        FrameId("frame.world"),
        model.joint_names,
        ((0.0,) * 10, (0.1, -0.2, math.pi + 0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0)),
        dt=0.1,
    )
    with pytest.raises(PluginContractError, match="periodic branch or complete turn"):
        plugin._validate_profiled_arm_trajectory(
            invalid_yaw,
            target=target,
            start=start,
            goal=None,
            solver_profile="arm_solver",
            planned_carrier_joint_ids=_MOBILE_CARRIER_JOINTS,
            tolerance=1.0e-5,
        )


def test_curobo_planar_base_is_zero_at_capture_and_restored_as_physical_joints() -> None:
    anchor = (1.0, 2.0, math.pi / 2.0)
    physical_start = (*anchor, 0.4)

    solver_start = mission_module.MissionPlugin._curobo_planar_base_to_solver(
        physical_start,
        anchor,
    )
    restored_start = mission_module.MissionPlugin._curobo_planar_base_to_physical(
        solver_start,
        anchor,
    )
    restored_trajectory = mission_module.MissionPlugin._restore_planar_base_trajectory(
        JointTrajectory(
            FrameId("frame.world"),
            ("base_x", "base_y", "base_yaw", "arm"),
            (
                solver_start,
                (0.5, -0.25, 0.2, 0.8),
            ),
            velocity=((0.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.1, 0.2)),
            dt=0.1,
        ),
        anchor,
    )

    assert solver_start[:3] == (0.0, 0.0, 0.0)
    assert restored_start == pytest.approx(physical_start)
    assert restored_trajectory.position[1] == pytest.approx((1.25, 2.5, math.pi / 2.0 + 0.2, 0.8))
    assert restored_trajectory.velocity is not None
    assert restored_trajectory.velocity[1] == pytest.approx((0.0, 1.0, 0.1, 0.2))


def test_curobo_planar_base_rebase_moves_solver_root_and_alignment_basis() -> None:
    frame = FrameId("frame.world")
    root = RobotRootState.identity("robots.arm", frame, revision=7)
    visual_base = RobotRootState(
        "robots.arm",
        Pose(
            frame,
            (1.0, 2.0, 0.0),
            (math.sqrt(0.5), 0.0, 0.0, math.sqrt(0.5)),
        ),
        revision=7,
    )
    alignment = SimulationAlignmentFacts(
        identity=AlignmentIdentity(frame.value, "a" * 64, "b" * 64),
        joint_state_sha256=solver_joint_state_sha256(
            "robots.arm",
            ("base_x", "base_y", "base_yaw", "arm"),
            (1.0, 2.0, math.pi / 2.0, 0.4),
        ),
        solver_root_world_pose=WorldPose((0.0, 0.0, 0.0)),
        link_world_poses=(
            LinkPoseFact("base_link", WorldPose((0.0, 0.0, 0.0))),
            LinkPoseFact(
                "mobile_base_link",
                WorldPose(
                    visual_base.pose.position,
                    visual_base.pose.quaternion,
                ),
            ),
        ),
        sphere_templates=(),
        expected_obstacle_ids=(),
        obstacle_meshes=(),
    )
    projection = CuroboCaptureProjection(
        collision_world=mission_module.CollisionWorld.empty(frame, revision=7),
        robot_root=root,
        native_filter_root=root,
        attachments=RobotAttachmentState.empty("robots.arm", revision=7),
        simulator_alignment=alignment,
        geometry_evidence=(),
        excluded_payload_entity_ids=(),
        world_filter_link="mobile_base_link",
        world_filter_root=visual_base,
    )
    source = RobotAlignmentSource(
        model_sha256="a" * 64,
        joint_layout_sha256="b" * 64,
        root_link="base_link",
        joint_ids=("base_x", "base_y", "base_yaw", "arm"),
        sphere_templates=(),
    )
    physical = JointState(
        "robots.arm",
        frame,
        source.joint_ids,
        (1.0, 2.0, math.pi / 2.0, 0.4),
        velocity=(0.0, 0.0, 0.0, 0.0),
        revision=7,
    )

    rebased, normalized, anchor = mission_module.MissionPlugin._rebase_curobo_planar_base(
        projection,
        physical,
        source,
        ("base_x", "base_y", "base_yaw"),
    )

    with pytest.raises(PluginContractError, match="unprojected physical capture"):
        mission_module.MissionPlugin._rebase_curobo_planar_base(
            rebased, physical, source, ("base_x", "base_y", "base_yaw"),
        )
    assert rebased.simulator_alignment is alignment
    assert projection.projected_alignment is None
    assert projection.planning_alignment is alignment
    assert anchor == physical.position[:3]
    assert normalized.position == (0.0, 0.0, 0.0, 0.4)
    assert rebased.robot_root.pose.position == pytest.approx((1.0, 2.0, 0.0))
    assert rebased.native_filter_root == root
    assert rebased.world_filter_link == "mobile_base_link"
    assert rebased.world_filter_root is visual_base
    expected_pose = WorldPose(rebased.robot_root.pose.position, rebased.robot_root.pose.quaternion)
    assert rebased.planning_alignment.solver_root_world_pose == expected_pose
    assert rebased.planning_alignment.link_world_poses[0].world_pose == expected_pose
    assert rebased.planning_alignment.link_world_poses[1].world_pose == WorldPose(
        visual_base.pose.position,
        visual_base.pose.quaternion,
    )
    assert rebased.planning_alignment.joint_state_sha256 == solver_joint_state_sha256(
        physical.robot_id,
        physical.joint_names,
        normalized.position,
    )


@pytest.mark.parametrize(
    ("joint_ids", "expected"),
    (
        (("base_x", "base_y", *_RIGHT_ARM_JOINTS), "planar"),
        (("base_y", "base_x", "base_yaw", *_RIGHT_ARM_JOINTS), "planar"),
    ),
)
def test_planned_carrier_rejects_incomplete_or_inactive_manifest_base_layouts(
    joint_ids: tuple[str, ...],
    expected: str,
) -> None:
    admitted = admit_behavior_task(
        freeze({"task": serial_task([_mobile_manipulation_action()])}),
        task_name="mission",
    )
    assert isinstance(admitted, Ok)
    targets = _production_shaped_mobile_targets(joint_ids)
    plugin = bind_solver_model(_mobile_curobo_plugin(), names=joint_ids)
    plugin._blueprint_scene_query = JointScene(targets.descriptors)
    plugin._navigation_groups, plugin._targets = plugin._preflight_targets(
        admitted.value,
        targets,
        _Scenario("run-mission", "a" * 64).get(ScenarioSection.SCENE),
        require_locked_positions=False,
    )
    model = ArmSolverModelDescriptor(
        model_id="invalid-mobile-arm",
        model_sha256="b" * 64,
        root_link="base_link",
        joint_names=joint_ids,
        reference_links=(ArmSolverReferenceLink("base_link", Transform()),),
    )
    session = SimpleNamespace(
        arm_model_descriptor=lambda _profile: SolverOk(model),
        arm_joint_names=lambda _profile: SolverOk(model.joint_names),
        arm_locked_joint_positions=lambda _profile: SolverOk(()),
    )

    with pytest.raises(PluginContractError, match=expected):
        plugin._validate_arm_solver_targets(admitted.value, session, targets)


@pytest.mark.parametrize('locks', [('base_yaw',), ('base_x',), ('base_y',), ('base_x', 'base_y')])
def test_planned_carrier_accepts_only_xy_as_partial_curobo_axes(locks) -> None:
    admitted = admit_behavior_task(
        freeze({"task": serial_task([_mobile_manipulation_action()])}),
        task_name="mission",
    )
    assert isinstance(admitted, Ok)
    targets = _production_shaped_mobile_targets()
    plugin = bind_solver_model(_mobile_curobo_plugin(), names=_MOBILE_MANIPULATION_RIGHT_JOINTS, locks=locks)
    plugin._blueprint_scene_query = JointScene(targets.descriptors)
    plugin._navigation_groups, plugin._targets = plugin._preflight_targets(
        admitted.value,
        targets,
        _Scenario("run-mission", "a" * 64).get(ScenarioSection.SCENE),
        require_locked_positions=False,
    )
    model = ArmSolverModelDescriptor(
        model_id="locked-mobile-arm",
        model_sha256="b" * 64,
        root_link="base_link",
        joint_names=(*_MOBILE_CARRIER_JOINTS, *_RIGHT_ARM_JOINTS),
        reference_links=(ArmSolverReferenceLink("base_link", Transform()),),
    )
    session = SimpleNamespace(
        arm_model_descriptor=lambda _profile: SolverOk(model),
        arm_joint_names=lambda _profile: SolverOk(model.joint_names),
        arm_locked_joint_positions=lambda _profile: SolverOk(tuple((name, 0.0) for name in locks)),
    )

    if locks == ('base_yaw',):
        plugin._validate_arm_solver_targets(admitted.value, session, targets)
        assert all(value == _MOBILE_CARRIER_JOINTS for value in plugin._planned_carrier_joints.values())
        assert plugin._solver_configuration.solvers[0].motion.lock_joints == locks
    else:
        with pytest.raises(PluginContractError, match="lock or release the complete planar base"):
            plugin._validate_arm_solver_targets(admitted.value, session, targets)


def test_prepare_uses_public_services_without_starting_control() -> None:
    asyncio.run(_prepare_uses_public_services_without_starting_control())


async def _prepare_uses_public_services_without_starting_control() -> None:
    binding = _binding()
    plugin = plugin_factory().create(binding)
    run_id = "run-mission"
    plan_digest = "a" * 64
    services = PluginServices(
        {
            "scenario.read": _Scenario(run_id, plan_digest),
            "run.info": RunClock(_Scenario(run_id, plan_digest)),
            "scene.query": JointScene(_Targets().descriptors),
            "control.targets": _Targets(),
            "control": _Control(),
            "event.publish": _Events(),
            "run.lifecycle": _Lifecycle(),
        }
    )
    await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
    assert plugin.state is MissionPluginState.PREPARED
    await plugin.close()
    assert plugin.state is MissionPluginState.CLOSED


def test_prepare_requires_scene_command_only_for_attachment_tasks() -> None:
    async def scenario_case() -> None:
        binding = _binding()
        run_id = "run-mission"
        plan_digest = "a" * 64
        scenario = _Scenario(run_id, plan_digest)
        scenario._values[ScenarioSection.SCENE] = freeze(
            {
                **dict(scenario._values[ScenarioSection.SCENE]),
                "objects": {"cube": {"id": "objects.cube"}},
            }
        )
        scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": serial_task([_physical_detach_action()])})
        services = PluginServices(
            {
                "scenario.read": scenario, "run.info": RunClock(scenario),
                "scene.query": JointScene(_Targets().descriptors),
                "control.targets": _Targets(),
                "control": _Control(),
                "event.publish": _Events(),
                "run.lifecycle": _Lifecycle(),
            }
        )
        plugin = plugin_factory().create(binding)
        with pytest.raises(PluginContractError, match=r"scene\.command"):
            await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))

    asyncio.run(scenario_case())


def test_attachment_object_must_be_a_locked_scene_alias_not_an_arbitrary_entity_id() -> None:
    admitted = admit_behavior_task(
        freeze({"task": serial_task([_physical_detach_action(object_alias="objects.cube")])}),
        task_name="mission",
    )
    assert isinstance(admitted, Ok)
    scene = freeze({"objects": {"cube": {"id": "objects.cube"}}})

    with pytest.raises(PluginContractError, match="no unique locked Scenario entity alias"):
        mission_module.MissionPlugin._resolve_attachment_entity_ids(
            scene,
            mission_module.MissionPlugin._task_attachment_aliases(admitted.value),
        )


def test_prepare_rejects_incompatible_scene_command_service_identity() -> None:
    async def scenario_case() -> None:
        binding = _binding()
        run_id = "run-mission"
        plan_digest = "a" * 64
        scenario = _Scenario(run_id, plan_digest)
        scenario._values[ScenarioSection.SCENE] = freeze(
            {
                **dict(scenario._values[ScenarioSection.SCENE]),
                "objects": {"cube": {"id": "objects.cube"}},
            }
        )
        scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": serial_task([_physical_detach_action()])})
        services = PluginServices(
            {
                "scenario.read": scenario, "run.info": RunClock(scenario),
                "scene.query": JointScene(_Targets().descriptors),
                "control.targets": _Targets(),
                "control": _Control(),
                "scene.command": SimpleNamespace(
                    service_id="fastsim.scene.command@wrong",
                    execute=lambda _command, _deadline=None: None,
                ),
                "event.publish": _Events(),
                "run.lifecycle": _Lifecycle(),
            }
        )
        plugin = plugin_factory().create(binding)
        with pytest.raises(PluginContractError, match="incompatible public contract"):
            await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))

    asyncio.run(scenario_case())


def test_prepare_rejects_incompatible_run_lifecycle_service() -> None:
    async def scenario() -> None:
        binding = _binding()
        run_id = "run-mission"
        plan_digest = "a" * 64
        services = PluginServices(
            {
                "scenario.read": _Scenario(run_id, plan_digest),
                "run.info": RunClock(_Scenario(run_id, plan_digest)),
                "scene.query": JointScene(_Targets().descriptors),
                "control.targets": _Targets(),
                "control": _Control(),
                "event.publish": _Events(),
                "run.lifecycle": SimpleNamespace(service_id=RUN_LIFECYCLE_SERVICE_ID),
            }
        )
        plugin = plugin_factory().create(binding)
        with pytest.raises(PluginContractError, match=r"run\.lifecycle has an incompatible public contract"):
            await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))

    asyncio.run(scenario())


def test_prepare_rejects_a_target_without_controller_convergence() -> None:
    async def scenario() -> None:
        binding = _binding()
        run_id = "run-mission"
        plan_digest = "a" * 64
        targets = _Targets()
        descriptor = targets.descriptors[0]
        targets.descriptors = (
            replace(
                descriptor,
                controller_executions=(replace(descriptor.controller_executions[0], supports_convergence=False),),
            ),
        )
        services = PluginServices(
            {
                "scenario.read": _Scenario(run_id, plan_digest),
                "run.info": RunClock(_Scenario(run_id, plan_digest)),
                "scene.query": JointScene(targets.descriptors),
                "control.targets": targets,
                "control": _Control(),
                "event.publish": _Events(),
                "run.lifecycle": _Lifecycle(),
            }
        )
        plugin = plugin_factory().create(binding)
        with pytest.raises(PluginContractError, match="convergent hold-capable"):
            await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))

    asyncio.run(scenario())


def test_postprocess_configuration_is_closed_and_bounded() -> None:
    with pytest.raises(PluginContractError, match="unknown field"):
        plugin_factory().create(_binding(config={"postprocess": {"sleep_s": 1.0}}))
    with pytest.raises(PluginContractError, match="position_tolerance_rad"):
        plugin_factory().create(_binding(config={"postprocess": {"position_tolerance_rad": 0.0}}))


def test_prepare_rejects_task_target_outside_the_compiled_grant() -> None:
    asyncio.run(_prepare_rejects_task_target_outside_the_compiled_grant())


async def _prepare_rejects_task_target_outside_the_compiled_grant() -> None:
    binding = _binding()
    plugin = plugin_factory().create(binding)
    run_id = "run-mission"
    plan_digest = "a" * 64
    scenario = _Scenario(run_id, plan_digest)
    scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": serial_task([{**_action(), "robot": "not_granted"}])})
    services = PluginServices(
        {
            "scenario.read": scenario, "run.info": RunClock(scenario),
            "scene.query": JointScene(_Targets().descriptors),
            "control.targets": _Targets(),
            "control": _Control(),
            "event.publish": _Events(),
            "run.lifecycle": _Lifecycle(),
        }
    )
    with pytest.raises(PluginContractError, match="no granted control target"):
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))


def test_prepare_uses_live_state_with_incomplete_locked_initial_target_state() -> None:
    asyncio.run(_prepare_rejects_incomplete_locked_initial_target_state())


async def _prepare_rejects_incomplete_locked_initial_target_state() -> None:
    binding = _binding()
    plugin = plugin_factory().create(binding)
    run_id = "run-mission"
    plan_digest = "a" * 64
    scenario = _Scenario(run_id, plan_digest)
    scenario._values[ScenarioSection.SCENE] = freeze(
        {
            "robots": {
                "arm": {
                    "id": "robots.arm",
                    "pose": {
                        "xyz_m": [0.0, 0.0, 0.0],
                        "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                    },
                    "initial_state": {
                        "joints": {
                            "joint1": {"position": 0.4, "velocity": 0.0},
                        }
                    },
                }
            }
        }
    )
    services = PluginServices(
        {
            "scenario.read": scenario, "run.info": RunClock(scenario),
            "scene.query": JointScene(_Targets().descriptors),
            "control.targets": _Targets(),
            "control": _Control(),
            "event.publish": _Events(),
            "run.lifecycle": _Lifecycle(),
        }
    )
    await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
    assert plugin.state is MissionPluginState.PREPARED
    await plugin.close()


class _ExecutionTicket:
    async def async_result(self, _timeout=None) -> None:
        return None


class _ExecutionSubmission:
    async def wait_admitted_async(self, _timeout=None):
        return SimpleNamespace()

    async def wait_result_async(self, _timeout=None):
        return SimpleNamespace(
            status=ChunkStatus.SUCCEEDED,
            applied_frames=1,
            planned_frames=1,
            reason_code="control.controller_converged",
            final_observation=ControlObservationRef(
                run_id="run-mission",
                generation=1,
                sim_tick=2,
                sim_time_s=0.02,
                sequence=2,
                captured_monotonic_ns=2,
                schema_version="fastsim.observation/1",
            ),
        )


class _BlockingExecutionSubmission(_ExecutionSubmission):
    def __init__(self, chunk_id: str) -> None:
        self.execution = SimpleNamespace(chunk_id=chunk_id, done=False)
        self.cancelled = asyncio.Event()

    async def wait_result_async(self, _timeout=None):
        await self.cancelled.wait()
        return SimpleNamespace(status=ChunkStatus.CANCELLED)

    def cancel(self) -> None:
        self.execution.done = True
        self.cancelled.set()


class _ExecutionSession:
    def __init__(self) -> None:
        self.session_id = "session-00000001"
        self.closed = False
        self.chunks = []

    async def observe(self, _timeout=None):
        observation = ControlObservationRef(
            run_id="run-mission",
            generation=1,
            sim_tick=1,
            sim_time_s=0.01,
            sequence=1,
            captured_monotonic_ns=1,
            schema_version="fastsim.observation/1",
        )
        return SimpleNamespace(
            run_id="run-mission",
            generation=1,
            dependency=WorldDependencyStamp(1, "scene.1", "collision.1"),
            observation_ref=observation,
        )

    async def submit(self, chunk):
        self.chunks.append(chunk)
        return _ExecutionSubmission()

    async def heartbeat(self, _timeout=None):
        return _ExecutionTicket()

    async def close(self, _timeout=None) -> None:
        self.closed = True


class _FailingCloseExecutionSession(_ExecutionSession):
    async def close(self, _timeout=None) -> None:
        raise RuntimeError("session close failed")


class _RemoteClosedExecutionSession(_ExecutionSession):
    def __init__(self, message: str = "control session is closed") -> None:
        super().__init__()
        self.close_calls = 0
        self._message = message

    async def close(self, _timeout=None) -> None:
        self.close_calls += 1
        raise ControlSessionError(self._message)


class _BlockingExecutionSession(_ExecutionSession):
    def __init__(self) -> None:
        super().__init__()
        self.submitted = asyncio.Event()
        self.submissions = {}
        self.cancelled_chunks = []

    async def submit(self, chunk):
        self.chunks.append(chunk)
        submission = _BlockingExecutionSubmission(chunk.chunk_id)
        self.submissions[chunk.chunk_id] = submission
        self.submitted.set()
        return submission

    async def cancel(self, chunk_id, _timeout=None):
        self.cancelled_chunks.append(chunk_id)
        self.submissions[chunk_id].cancel()
        return _ExecutionTicket()


def test_start_executes_behavior_task_as_a_host_owned_worker() -> None:
    asyncio.run(_start_executes_behavior_task_as_a_host_owned_worker())


async def _start_executes_behavior_task_as_a_host_owned_worker() -> None:
    binding = _binding()
    plugin = plugin_factory().create(binding)
    run_id = "run-mission"
    plan_digest = "a" * 64
    session = _ExecutionSession()
    events = _Events()
    lifecycle = _Lifecycle(session)
    services = PluginServices(
        {
            "scenario.read": _Scenario(run_id, plan_digest),
            "run.info": RunClock(_Scenario(run_id, plan_digest)),
            "scene.query": JointScene(_Targets().descriptors),
            "control.targets": _Targets(),
            "control": _Control(session),
            "event.publish": events,
            "run.lifecycle": lifecycle,
        }
    )
    await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
    assert plugin._scene_command is None
    assert plugin._client is None
    await plugin.start()
    assert plugin._worker is not None
    await asyncio.wait_for(plugin._worker, timeout=1.0)

    assert len(session.chunks) == 1
    frames = session.chunks[0].tracks[0].frames
    assert tuple(frame.values for frame in frames) == ((0.4, 0.4), (0.0, 0.0))
    assert tuple(frame.time_from_start_s for frame in frames) == (0.0, 0.1)
    assert session.chunks[0].execution.completion is CompletionPolicy.CONTROLLER_DONE
    assert plugin.summary is not None
    assert (plugin.summary.action_count, plugin.summary.motion_count) == (1, 1)
    assert [topic for topic, _ in events.events if not topic.startswith("mission.blueprint")] == [
        "mission.started",
        "mission.action.started",
        "mission.motion.started",
        "mission.motion.time_parameterized",
        "mission.motion.postprocess.started",
        "mission.motion.postprocessed",
        "mission.motion.completed",
        "mission.action.completed",
        "mission.completed",
    ]
    assert (
        next(payload for topic, payload in events.events if topic == "mission.motion.postprocessed")[
            "verification_mode"
        ]
        == "controller_converged"
    )
    assert (
        next(payload for topic, payload in events.events if topic == "mission.motion.completed")["terminal_status"]
        == "succeeded"
    )
    assert next(payload for topic, payload in events.events if topic == "mission.completed")["motion_count"] == 1
    assert session.closed is True
    assert len(lifecycle.requests) == 1
    completion = lifecycle.requests[0]
    assert (completion.request_id, completion.outcome.value, completion.reason_code) == (
        "mission:mission-terminal",
        "succeeded",
        "MISSION_COMPLETED",
    )
    assert dict(completion.summary) == {
        "action_count": 1,
        "motion_count": 1,
        "world_capture_count": 0,
        "geometry_resource_count": 0,
    }
    assert plugin.execution_state is MissionExecutionState.SUCCEEDED
    await plugin.close()
    assert session.closed is True


def test_start_executes_multiple_navigation_actions_in_order() -> None:
    asyncio.run(_start_executes_multiple_navigation_actions_in_order())


def test_cleanup_failure_prevents_success_and_requests_failed_run_completion() -> None:
    async def scenario() -> None:
        binding = _binding()
        run_id = "run-mission"
        plan_digest = "a" * 64
        session = _FailingCloseExecutionSession()
        events = _Events()
        lifecycle = _Lifecycle()
        services = PluginServices(
            {
                "scenario.read": _Scenario(run_id, plan_digest),
                "run.info": RunClock(_Scenario(run_id, plan_digest)),
                "scene.query": JointScene(_Targets().descriptors),
                "control.targets": _Targets(),
                "control": _Control(session),
                "event.publish": events,
                "run.lifecycle": lifecycle,
            }
        )
        plugin = plugin_factory().create(binding)
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
        await plugin.start()
        assert plugin._worker is not None
        with pytest.raises(RuntimeError, match="session close failed"):
            await asyncio.wait_for(plugin._worker, timeout=1.0)

        topics = [topic for topic, _ in events.events]
        assert "mission.motion.completed" in topics
        assert "mission.completed" not in topics
        assert topics[-1] == "mission.failed"
        assert len(lifecycle.requests) == 1
        completion = lifecycle.requests[0]
        assert (completion.outcome.value, completion.reason_code) == ("failed", "MISSION_FAILED")
        assert completion.summary["error_type"] == "RuntimeError"
        assert plugin.execution_state is MissionExecutionState.FAILED
        with pytest.raises(RuntimeError, match="session close failed"):
            await plugin.close()

    asyncio.run(scenario())


def test_remote_closed_control_session_is_released_without_hiding_first_error() -> None:
    async def scenario() -> None:
        plugin = plugin_factory().create(_binding())
        session = _RemoteClosedExecutionSession()
        heartbeat_error = ControlSessionError("control session is closed")

        async def failed_heartbeat() -> None:
            raise heartbeat_error

        heartbeat = asyncio.create_task(failed_heartbeat())
        await asyncio.sleep(0)
        plugin._session = session
        plugin._heartbeat = heartbeat

        with pytest.raises(ControlSessionError) as captured:
            await plugin._close_control_session()

        assert captured.value is heartbeat_error
        assert session.close_calls == 1
        assert plugin._session is None
        assert plugin._heartbeat is None

        await plugin._close_control_session()
        assert session.close_calls == 1

    asyncio.run(scenario())


def test_non_exact_control_session_close_failure_remains_retryable() -> None:
    async def scenario() -> None:
        plugin = plugin_factory().create(_binding())
        session = _RemoteClosedExecutionSession("control session is closed by peer")
        plugin._session = session

        with pytest.raises(ControlSessionError, match="closed by peer"):
            await plugin._close_control_session()

        assert plugin._session is session
        assert session.close_calls == 1

    asyncio.run(scenario())


def test_failed_success_completion_admission_retries_once_as_failed() -> None:
    async def scenario() -> None:
        binding = _binding()
        run_id = "run-mission"
        plan_digest = "a" * 64
        session = _ExecutionSession()
        events = _Events()
        lifecycle = _FailFirstSuccessfulCompletionLifecycle(session)
        services = PluginServices(
            {
                "scenario.read": _Scenario(run_id, plan_digest),
                "run.info": RunClock(_Scenario(run_id, plan_digest)),
                "scene.query": JointScene(_Targets().descriptors),
                "control.targets": _Targets(),
                "control": _Control(session),
                "event.publish": events,
                "run.lifecycle": lifecycle,
            }
        )
        plugin = plugin_factory().create(binding)
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
        await plugin.start()
        assert plugin._worker is not None
        with pytest.raises(RuntimeError, match="completion admission failed"):
            await asyncio.wait_for(plugin._worker, timeout=1.0)

        assert [request.outcome.value for request in lifecycle.attempts] == ["succeeded", "failed"]
        assert len(lifecycle.requests) == 1
        completion = lifecycle.requests[0]
        assert (completion.outcome.value, completion.reason_code) == ("failed", "MISSION_FAILED")
        assert completion.summary["error_type"] == "RuntimeError"
        assert plugin.execution_state is MissionExecutionState.FAILED
        await plugin.close()

    asyncio.run(scenario())


def test_stop_cancels_an_inflight_motion_without_success_completion() -> None:
    async def scenario() -> None:
        binding = _binding()
        run_id = "run-mission"
        plan_digest = "a" * 64
        session = _BlockingExecutionSession()
        events = _Events()
        lifecycle = _Lifecycle()
        services = PluginServices(
            {
                "scenario.read": _Scenario(run_id, plan_digest),
                "run.info": RunClock(_Scenario(run_id, plan_digest)),
                "scene.query": JointScene(_Targets().descriptors),
                "control.targets": _Targets(),
                "control": _Control(session),
                "event.publish": events,
                "run.lifecycle": lifecycle,
            }
        )
        plugin = plugin_factory().create(binding)
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
        await plugin.start()
        await asyncio.wait_for(session.submitted.wait(), timeout=1.0)
        await plugin.stop(PluginStopReason.RUNTIME_STOPPED)

        topics = [topic for topic, _ in events.events]
        assert topics[-1] == "mission.cancelled"
        assert "mission.motion.completed" not in topics
        assert "mission.completed" not in topics
        assert len(lifecycle.requests) == 1
        completion = lifecycle.requests[0]
        assert (completion.outcome.value, completion.reason_code) == ("cancelled", "MISSION_CANCELLED")
        assert completion.summary["stop_reason"] == "runtime_stopped"
        assert plugin.execution_state is MissionExecutionState.CANCELLED
        assert plugin.state is MissionPluginState.STOPPED
        assert session.closed is True
        assert session.cancelled_chunks == [session.chunks[0].chunk_id]
        assert session.submissions[session.chunks[0].chunk_id].execution.done
        await plugin.close()

    asyncio.run(scenario())


def test_stop_immediately_after_start_still_requests_cancelled_run_completion() -> None:
    async def scenario() -> None:
        binding = _binding()
        run_id = "run-mission"
        plan_digest = "a" * 64
        session = _ExecutionSession()
        events = _Events()
        lifecycle = _Lifecycle()
        services = PluginServices(
            {
                "scenario.read": _Scenario(run_id, plan_digest),
                "run.info": RunClock(_Scenario(run_id, plan_digest)),
                "scene.query": JointScene(_Targets().descriptors),
                "control.targets": _Targets(),
                "control": _Control(session),
                "event.publish": events,
                "run.lifecycle": lifecycle,
            }
        )
        plugin = plugin_factory().create(binding)
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
        await plugin.start()
        await plugin.stop(PluginStopReason.SUPERSEDED)

        assert [topic for topic, _ in events.events if not topic.startswith("mission.blueprint")] == [
            "mission.cancelled"
        ]
        assert len(lifecycle.requests) == 1
        completion = lifecycle.requests[0]
        assert (completion.outcome.value, completion.reason_code) == ("cancelled", "MISSION_CANCELLED")
        assert completion.summary["stop_reason"] == "superseded"
        assert plugin.execution_state is MissionExecutionState.CANCELLED
        assert session.closed is False

    asyncio.run(scenario())


async def _start_executes_multiple_navigation_actions_in_order() -> None:
    binding = _binding()
    plugin = plugin_factory().create(binding)
    run_id = "run-mission"
    plan_digest = "a" * 64
    session = _ExecutionSession()
    scenario = _Scenario(run_id, plan_digest)
    scenario._values[ScenarioSection.SCENE] = freeze(
        {
            "robots": {
                "mobile_robot": {
                    "id": "robots.mobile_robot",
                    "pose": {
                        "xyz_m": [4.7, 2.3, 0.04],
                        "quat_xyzw": [0.0, 0.0, 0.0, 1.0],
                    },
                    "initial_state": {
                        "joints": {
                            "base_x": {"position": 0.0, "velocity": 0.0},
                            "base_y": {"position": 0.0, "velocity": 0.0},
                            "base_yaw": {"position": 0.0, "velocity": 0.0},
                        }
                    },
                }
            }
        }
    )
    scenario._values[ScenarioSection.BEHAVIOR] = freeze(
        {
            "task": serial_task([
                _navigation_action("segment-1", x=5.2, y=2.3, yaw=0.0),
                _navigation_action("segment-2", x=5.2, y=3.0, yaw=math.pi / 2.0),
            ])
        }
    )
    services = PluginServices(
        {
            "scenario.read": scenario, "run.info": RunClock(scenario),
            "scene.query": JointScene(_NavigationTargets().descriptors),
            "control.targets": _NavigationTargets(),
            "control": _Control(session),
            "event.publish": _Events(),
            "run.lifecycle": _Lifecycle(),
        }
    )
    await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
    assert plugin._scene_command is None
    assert plugin._client is None
    await plugin.start()
    assert plugin._worker is not None
    await asyncio.wait_for(plugin._worker, timeout=1.0)

    assert len(session.chunks) == 2
    assert session.chunks[0].tracks[0].frames[-1].values == pytest.approx((0.5, 0.0, 0.0))
    assert session.chunks[1].tracks[0].frames[-1].values == pytest.approx((0.5, 0.7, math.pi / 2.0))
    assert plugin.summary == plugin.summary.__class__(action_count=2, motion_count=2)
    await plugin.close()
    assert session.closed is True
