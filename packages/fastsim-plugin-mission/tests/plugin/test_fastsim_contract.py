from __future__ import annotations

import asyncio
import hashlib
import math
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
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
from fastsim.control import ChunkStatus, ControlObservationRef, WorldDependencyStamp
from fastsim.plan import freeze
from fastsim.plugins import PluginBinding, PluginContractError, PluginRuntimeContext, PluginServices

from fastsim_plugin_mission import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from fastsim_plugin_mission.behavior import admit_behavior_task
from fastsim_plugin_mission.factory import plugin_factory
from fastsim_plugin_mission.plugin import MissionPluginState
from fastsim_plugin_mission.task.result import Err, Ok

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
                (ControlControllerExecutionDescriptor(controller, ("hold",), False),),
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
        (ControlControllerExecutionDescriptor(controller, ("hold",), False),),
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
        "required": ["control", "control.targets", "event.publish", "scenario.read"],
        "optional": ["planning.capture"],
    }
    assert manifest["defaults"]["world_capture"] == {"enabled": False, "geometry": False}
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


def test_missing_fastsim_capabilities_are_rejected_during_admission() -> None:
    attachment = admit_behavior_task(freeze({"task": [_action(attachment=True)]}), task_name="mission")
    assert isinstance(attachment, Err)
    assert attachment.error.code == "ATTACHMENT_SERVICE_UNAVAILABLE"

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
    assert isinstance(planned_navigation, Err)
    assert planned_navigation.error.code == "PLANNER_BINDING_UNAVAILABLE"


def test_direct_navigation_is_admitted_without_a_solver_profile() -> None:
    admitted = admit_behavior_task(
        freeze({"task": [_navigation_action("segment-1", x=5.2, y=2.3, yaw=0.0)]}),
        task_name="mission",
    )
    assert isinstance(admitted, Ok)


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
        }
    )
    await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
    assert plugin.state is MissionPluginState.PREPARED
    await plugin.close()
    assert plugin.state is MissionPluginState.CLOSED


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
        return SimpleNamespace(status=ChunkStatus.SUCCEEDED, reason_code="control.completed")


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


def test_start_executes_behavior_task_as_a_host_owned_worker() -> None:
    asyncio.run(_start_executes_behavior_task_as_a_host_owned_worker())


async def _start_executes_behavior_task_as_a_host_owned_worker() -> None:
    binding = _binding()
    plugin = plugin_factory().create(binding)
    run_id = "run-mission"
    plan_digest = "a" * 64
    session = _ExecutionSession()
    events = _Events()
    services = PluginServices(
        {
            "scenario.read": _Scenario(run_id, plan_digest),
            "control.targets": _Targets(),
            "control": _Control(session),
            "event.publish": events,
        }
    )
    await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
    await plugin.start()
    assert plugin._worker is not None
    await asyncio.wait_for(plugin._worker, timeout=1.0)

    assert len(session.chunks) == 1
    frames = session.chunks[0].tracks[0].frames
    assert tuple(frame.values for frame in frames) == ((0.4, 0.5), (0.0, 0.0))
    assert tuple(frame.time_from_start_s for frame in frames) == (0.0, 0.1)
    assert plugin.summary is not None
    assert (plugin.summary.action_count, plugin.summary.motion_count) == (1, 1)
    assert [topic for topic, _ in events.events] == [
        "mission.motion.started",
        "mission.motion.completed",
        "mission.completed",
    ]
    assert events.events[1][1]["terminal_status"] == "succeeded"
    assert events.events[2][1]["motion_count"] == 1
    await plugin.close()
    assert session.closed is True


def test_start_executes_multiple_navigation_actions_in_order() -> None:
    asyncio.run(_start_executes_multiple_navigation_actions_in_order())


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
        }
    )
    await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
    await plugin.start()
    assert plugin._worker is not None
    await asyncio.wait_for(plugin._worker, timeout=1.0)

    assert len(session.chunks) == 2
    assert session.chunks[0].tracks[0].frames[-1].values == pytest.approx((0.5, 0.0, 0.0))
    assert session.chunks[1].tracks[0].frames[-1].values == pytest.approx((0.5, 0.7, math.pi / 2.0))
    assert plugin.summary == plugin.summary.__class__(action_count=2, motion_count=2)
    await plugin.close()
    assert session.closed is True
