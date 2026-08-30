from __future__ import annotations

import asyncio
import hashlib
import math
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from fastsim.api.recording import RUN_LIFECYCLE_SERVICE_ID, RunCompletionRequest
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

import fastsim_plugin_mission.plugin as mission_module
from fastsim_plugin_mission import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_mission.behavior import admit_behavior_task
from fastsim_plugin_mission.factory import plugin_factory
from fastsim_plugin_mission.plugin import MissionExecutionState, MissionPluginState
from fastsim_plugin_mission.task.result import Err, Ok
from fastsim_plugin_mission.task.unisolver import (
    ArmSolverModelDescriptor,
    ArmSolverReferenceLink,
    Transform,
)
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk

ROOT = Path(__file__).resolve().parents[2]


def _action(*, attachment: bool = False) -> dict[str, object]:
    close: dict[str, object] = {
        "kind": "joints",
        "arm": "arm",
        "joints": {"joint1": 0.0, "joint2": 0.0},
    }
    if attachment:
        close["attachment"] = {"operation": "attach", "object": "cube", "link": "body"}
    return {
        "name": "close",
        "type": "grasp" if not attachment else "acquire",
        "robot": "arm",
        "motions": ({"close": close} if not attachment else {"pre_grasp": None, "grasp": _pose(), "close": close}),
    }


def _pose() -> dict[str, object]:
    return {
        "kind": "pose",
        "arm": "arm",
        "pose": {
            "source": "inline",
            "frame": "world",
            "data": [
                {
                    "name": "target",
                    "position": [0.0, 0.0, 0.0],
                    "quaternion": [1.0, 0.0, 0.0, 0.0],
                }
            ],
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
                "arm": "arm",
                "joints": {"joint1": 0.0, "joint2": 0.0},
                "attachment": {
                    "operation": "detach",
                    "object": object_alias,
                    "link": "body",
                },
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
    navigation: dict[str, object] = {
        "kind": "navigation",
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
            config
            or {
                "motion_duration_s": 0.1,
                "motion_timeout_s": 30.0,
                "solvers": {},
            }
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
            ScenarioSection.BEHAVIOR: freeze({"task": [_action()]}),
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

    def request_completion(self, request: RunCompletionRequest) -> object:
        if self.session is not None:
            assert self.session.closed is True
        self.requests.append(request)
        return SimpleNamespace(won=True)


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


class _NavigationTargets:
    service_id = CONTROL_TARGET_SERVICE_ID
    descriptors = (_navigation_descriptor(),)

    def get(self, binding_role: str, resource_group: str) -> ControlTargetDescriptor:
        descriptor = self.descriptors[0]
        if (descriptor.binding_role, descriptor.resource_group) == (binding_role, resource_group):
            return descriptor
        raise KeyError((binding_role, resource_group))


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
        "evaluation": "none",
    }
    assert manifest["semantics"]["plugin"]["services"] == {
        "required": ["control", "control.targets", "event.publish", "run.lifecycle", "scenario.read"],
        "optional": ["fluid.emitters", "planning.capture", "scene.command", "visualization"],
    }
    assert manifest["defaults"]["world_capture"] == {"enabled": False, "geometry": False}
    assert manifest["defaults"]["postprocess"] == {
        "position_tolerance_m": 0.001,
        "position_tolerance_rad": 0.05,
    }
    assert (
        index["components"][PLUGIN_ID]["releases"][PLUGIN_VERSION]["sha256"]
        == hashlib.sha256(manifest_path.read_bytes()).hexdigest()
    )


def test_behavior_task_is_the_only_accepted_behavior_shape() -> None:
    admitted = admit_behavior_task(freeze({"task": [_action()]}), task_name="mission")
    assert isinstance(admitted, Ok)
    assert admitted.value.task.name == "mission"
    assert admitted.value.task.policy.snapshot.enabled is False
    assert admitted.value.task.policy.retry.max_attempts == 1

    extra = admit_behavior_task(freeze({"task": [_action()], "schema": "legacy"}), task_name="mission")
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


def test_attachment_is_admitted_while_unsupported_pose_motion_is_rejected() -> None:
    attachment = admit_behavior_task(freeze({"task": [_action(attachment=True)]}), task_name="mission")
    assert isinstance(attachment, Err)
    assert attachment.error.code == "MOTION_ADAPTER_UNAVAILABLE"

    release = admit_behavior_task(freeze({"task": [_release_action()]}), task_name="mission")
    assert isinstance(release, Ok)

    pose = admit_behavior_task(
        freeze(
            {
                "task": [
                    {
                        "name": "move",
                        "type": "move",
                        "robot": "arm",
                        "motions": {"move": _pose()},
                    }
                ]
            }
        ),
        task_name="mission",
    )
    assert isinstance(pose, Err)
    assert pose.error.code == "MOTION_ADAPTER_UNAVAILABLE"


def test_navigation_solver_profile_is_admitted_for_runtime_resolution() -> None:
    planned_navigation = admit_behavior_task(
        freeze(
            {
                "task": [
                    _navigation_action(
                        "planned-navigation",
                        x=1.0,
                        y=2.0,
                        yaw=0.0,
                        solver_profile="navigation",
                    )
                ]
            }
        ),
        task_name="mission",
    )
    assert isinstance(planned_navigation, Ok)
    assert planned_navigation.value.task.actions[0].motion_list[0].solver_profile == "navigation"


def test_joint_solver_profile_is_admitted_for_runtime_resolution() -> None:
    action = _action()
    action["motions"]["close"]["solver_profile"] = "left_curobo"

    admitted = admit_behavior_task(freeze({"task": [action]}), task_name="mission")

    assert isinstance(admitted, Ok)
    assert admitted.value.task.actions[0].motion_list[0].solver_profile == "left_curobo"


def test_pose_solver_profile_is_admitted_for_curobo_v2_pose_mapping() -> None:
    motion = _pose()
    motion["solver_profile"] = "left_curobo"

    admitted = admit_behavior_task(
        freeze(
            {
                "task": [
                    {
                        "name": "move",
                        "type": "move",
                        "robot": "arm",
                        "motions": {"move": motion},
                    }
                ]
            }
        ),
        task_name="mission",
    )

    assert isinstance(admitted, Ok)
    assert admitted.value.task.actions[0].motion_list[0].solver_profile == "left_curobo"


def test_canonical_pick_with_profiled_grasp_and_lift_is_admitted() -> None:
    grasp = _pose()
    grasp["solver_profile"] = "left_curobo"
    lift = _pose()
    lift["solver_profile"] = "left_curobo"
    admitted = admit_behavior_task(
        freeze(
            {
                "task": [
                    {
                        "name": "pick-cube",
                        "type": "pick",
                        "robot": "arm",
                        "motions": {
                            "pre_grasp": None,
                            "grasp": grasp,
                            "close": {
                                "kind": "joints",
                                "arm": "arm",
                                "joints": {"joint1": 0.0, "joint2": 0.0},
                                "attachment": {
                                    "operation": "attach",
                                    "object": "cube",
                                    "link": "body",
                                },
                            },
                            "lift": lift,
                            "orient": None,
                        },
                    }
                ]
            }
        ),
        task_name="mission",
    )

    assert isinstance(admitted, Ok)
    motions = admitted.value.task.actions[0].motion_list
    assert [motion.name for motion in motions] == ["grasp", "close", "lift"]


def test_direct_navigation_is_admitted_without_a_solver_profile() -> None:
    admitted = admit_behavior_task(
        freeze({"task": [_navigation_action("segment-1", x=5.2, y=2.3, yaw=0.0)]}),
        task_name="mission",
    )
    assert isinstance(admitted, Ok)


def test_arm_and_navigation_profiles_prepare_in_one_task_owned_session(monkeypatch) -> None:
    arm = _action()
    arm["motions"]["close"]["solver_profile"] = "arm_solver"
    behavior = freeze(
        {
            "task": [
                arm,
                _navigation_action(
                    "navigate",
                    x=1.0,
                    y=0.0,
                    yaw=0.0,
                    solver_profile="navigation_solver",
                ),
            ]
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
        def create(specs, *, backend_registry):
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


def test_joint_profile_requires_an_arm_solver_declaration() -> None:
    action = _action()
    action["motions"]["close"]["solver_profile"] = "wrong_role"
    admitted = admit_behavior_task(freeze({"task": [action]}), task_name="mission")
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
    admitted = admit_behavior_task(freeze({"task": [action]}), task_name="mission")
    assert isinstance(admitted, Ok)
    plugin = plugin_factory().create(_binding())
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
    session = SimpleNamespace(arm_model_descriptor=lambda _profile: SolverOk(mismatched))

    with pytest.raises(PluginContractError, match="joint layout differs"):
        plugin._validate_arm_solver_targets(admitted.value, session, _Targets())


def test_arm_solver_model_cannot_include_manifest_declared_base_axes() -> None:
    action = _action()
    action["motions"]["close"]["solver_profile"] = "arm_solver"
    action["motions"]["close"]["joints"] = {"base_x": 0.0, "base_y": 0.0, "base_yaw": 0.0}
    admitted = admit_behavior_task(
        freeze({"task": [action]}),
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
    plugin = plugin_factory().create(_binding())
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
    session = SimpleNamespace(arm_model_descriptor=lambda _profile: SolverOk(model))

    with pytest.raises(PluginContractError, match="must not plan or command base axes"):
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
        scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": [_release_action()]})
        services = PluginServices(
            {
                "scenario.read": scenario,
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
        freeze({"task": [_release_action(object_alias="objects.cube")]}),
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
        scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": [_release_action()]})
        services = PluginServices(
            {
                "scenario.read": scenario,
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
    scenario._values[ScenarioSection.BEHAVIOR] = freeze({"task": [{**_action(), "robot": "not_granted"}]})
    services = PluginServices(
        {
            "scenario.read": scenario,
            "control.targets": _Targets(),
            "control": _Control(),
            "event.publish": _Events(),
            "run.lifecycle": _Lifecycle(),
        }
    )
    with pytest.raises(PluginContractError, match="outside the compiled FastSim grant"):
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))


def test_prepare_rejects_incomplete_locked_initial_target_state() -> None:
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
            "scenario.read": scenario,
            "control.targets": _Targets(),
            "control": _Control(),
            "event.publish": _Events(),
            "run.lifecycle": _Lifecycle(),
        }
    )
    with pytest.raises(PluginContractError, match="initial position for joint 'joint2'"):
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))


class _ExecutionTicket:
    async def async_result(self, _timeout=None) -> None:
        return None


class _ExecutionSubmission:
    async def wait_admitted_async(self, _timeout=None):
        return SimpleNamespace()

    async def wait_result_async(self, _timeout=None):
        return SimpleNamespace(
            status=ChunkStatus.SUCCEEDED,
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
    async def wait_result_async(self, _timeout=None):
        await asyncio.Future()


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
    async def submit(self, chunk):
        self.chunks.append(chunk)
        return _BlockingExecutionSubmission()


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
    assert tuple(frame.values for frame in frames) == ((0.4, 0.5), (0.0, 0.0))
    assert tuple(frame.time_from_start_s for frame in frames) == (0.0, 0.1)
    assert session.chunks[0].execution.completion is CompletionPolicy.CONTROLLER_DONE
    assert plugin.summary is not None
    assert (plugin.summary.action_count, plugin.summary.motion_count) == (1, 1)
    assert [topic for topic, _ in events.events] == [
        "mission.started",
        "mission.action.started",
        "mission.motion.started",
        "mission.motion.postprocess.started",
        "mission.motion.postprocessed",
        "mission.motion.completed",
        "mission.action.completed",
        "mission.completed",
    ]
    assert events.events[4][1]["verification_mode"] == "controller_converged"
    assert events.events[5][1]["terminal_status"] == "succeeded"
    assert events.events[7][1]["motion_count"] == 1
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
                "control.targets": _Targets(),
                "control": _Control(session),
                "event.publish": events,
                "run.lifecycle": lifecycle,
            }
        )
        plugin = plugin_factory().create(binding)
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
        await plugin.start()
        await asyncio.sleep(0)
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

        assert [topic for topic, _ in events.events] == ["mission.cancelled"]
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
            "task": [
                _navigation_action("segment-1", x=5.2, y=2.3, yaw=0.0),
                _navigation_action("segment-2", x=5.2, y=3.0, yaw=math.pi / 2.0),
            ]
        }
    )
    services = PluginServices(
        {
            "scenario.read": scenario,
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
