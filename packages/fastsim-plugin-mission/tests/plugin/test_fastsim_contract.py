from __future__ import annotations

import asyncio
import hashlib
from pathlib import Path
from types import SimpleNamespace

import pytest
import yaml
from fastsim.api.planning import PLANNING_CAPTURE_SERVICE_ID
from fastsim.api.scenario import SCENARIO_READ_SERVICE_ID, ScenarioIdentity, ScenarioSection
from fastsim.api.services import (
    CONTROL_SERVICE_ID,
    CONTROL_TARGET_SERVICE_ID,
    ControlAxisDescriptor,
    ControlCommandSpaceDescriptor,
    ControlControllerExecutionDescriptor,
    ControlTargetDescriptor,
)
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


def _binding() -> PluginBinding:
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
        config=freeze({"motion_duration_s": 0.1, "motion_timeout_s": 30.0}),
    )


class _Scenario:
    service_id = SCENARIO_READ_SERVICE_ID
    available_sections = (ScenarioSection.SCENE, ScenarioSection.BEHAVIOR)

    def __init__(self, run_id: str, plan_digest: str) -> None:
        self._identity = ScenarioIdentity(run_id, plan_digest, "b" * 64, "inline", None)
        self._values = {
            ScenarioSection.SCENE: freeze({}),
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


class _Planning:
    service_id = PLANNING_CAPTURE_SERVICE_ID

    async def capture(self, *, session_id: str, geometry=None, timeout=None):
        raise AssertionError("prepare must not capture live world state")


class _Control:
    service_id = CONTROL_SERVICE_ID

    async def open_session(self, timeout=None):
        raise AssertionError("prepare must not open a control session")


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
            "planning.capture": _Planning(),
            "control": _Control(),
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
    scenario._values[ScenarioSection.BEHAVIOR] = freeze(
        {"task": [{**_action(), "robot": "not_granted"}]}
    )
    services = PluginServices(
        {
            "scenario.read": scenario,
            "control.targets": _Targets(),
            "planning.capture": _Planning(),
            "control": _Control(),
        }
    )
    with pytest.raises(PluginContractError, match="outside the compiled FastSim grant"):
        await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))


class _ExecutionCapture:
    def __init__(self) -> None:
        self.closed = False
        self.view = SimpleNamespace(
            single=SimpleNamespace(
                entity_id="robots.arm",
                joint_ids=("joint1", "joint2"),
                positions=(0.4, 0.5),
            )
        )

    async def close(self) -> None:
        self.closed = True


class _ExecutionControl:
    def __init__(self) -> None:
        self.paths: list[tuple[tuple[float, ...], ...]] = []

    async def joints(self, path, **_kwargs):
        self.paths.append(tuple(tuple(row) for row in path))
        return SimpleNamespace(ok=True)


class _ExecutionClient:
    current: _ExecutionClient | None = None

    def __init__(self, _context) -> None:
        self.control = _ExecutionControl()
        self.closed = False
        type(self).current = self

    async def capture(self, *_args, **_kwargs) -> _ExecutionCapture:
        return _ExecutionCapture()

    async def close(self) -> None:
        self.closed = True


def test_start_executes_behavior_task_as_a_host_owned_worker(monkeypatch) -> None:
    from fastsim_plugin_mission import plugin as plugin_module

    monkeypatch.setattr(plugin_module, "PluginClient", _ExecutionClient)
    asyncio.run(_start_executes_behavior_task_as_a_host_owned_worker())


async def _start_executes_behavior_task_as_a_host_owned_worker() -> None:
    binding = _binding()
    plugin = plugin_factory().create(binding)
    run_id = "run-mission"
    plan_digest = "a" * 64
    services = PluginServices(
        {
            "scenario.read": _Scenario(run_id, plan_digest),
            "control.targets": _Targets(),
            "planning.capture": _Planning(),
            "control": _Control(),
        }
    )
    await plugin.prepare(PluginRuntimeContext(run_id, plan_digest, binding, services))
    await plugin.start()
    assert plugin._worker is not None
    await asyncio.wait_for(plugin._worker, timeout=1.0)

    client = _ExecutionClient.current
    assert client is not None
    assert client.control.paths == [((0.0, 0.0),)]
    assert plugin.summary is not None
    assert (plugin.summary.action_count, plugin.summary.motion_count) == (1, 1)
    await plugin.close()
    assert client.closed is True
