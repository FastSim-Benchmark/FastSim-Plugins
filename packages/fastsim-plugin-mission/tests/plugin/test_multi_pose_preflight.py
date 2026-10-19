"""Production admission and preflight keep simultaneous targets indivisible."""

import asyncio
import json
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.task.motions import MultiPoseMotion
from fastsim_plugin_mission.task.result import Ok
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from fastsim_plugin_mission.task.unisolver.core.capabilities import Capability, SolverDescriptor
from tests.plugin.test_curobo_profile_runtime import _configured_plugin


def _document():
    targets = {
        ee: {
            "name": "world_to_" + ee,
            "pose": {
                "source": "inline", "frame": "world",
                "data": [{"name": ee + "-goal", "position": [0.7, y, 1.1], "quaternion": [1, 0, 0, 0]}],
            },
            "trans": [],
        }
        for ee, y in (("left_ee", 0.2), ("right_ee", -0.2))
    }
    return {
        "schema": "mission-blueprint/3", "name": "dual-preflight", "entry": "move_both",
        "move_both": {"kind": "action", "action": {
            "type": "move", "robot": "arm", "solver_profile": "left_curobo", "targets": targets,
        }},
    }


def _configure_dual_model(plugin, target, *, tools=("left_ee", "right_ee")):
    backend = plugin._solver_configuration.solvers[0]
    model = replace(backend.robot_model, tool_frames=tools)
    plugin._solver_configuration = replace(
        plugin._solver_configuration, solvers=(replace(backend, robot_model=model),),
    )
    plugin._solver_backends = {backend.key: backend.backend}
    plugin._targets = {(target.actor, target.group): target}


def test_standard_move_executes_one_bundle_with_each_admitted_ee_candidate(monkeypatch, tmp_path):
    async def scenario():
        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        _configure_dual_model(plugin, target)
        document = _document()
        targets = document["move_both"]["action"]["targets"]
        for ee, authored in targets.items():
            source = tmp_path / f"{ee}.yaml"
            source.write_text(json.dumps(authored["pose"]["data"]), encoding="utf-8")
            authored["pose"] = {"source": "local", "frame": "world", "data": source.name}
        admitted = admit_blueprint(compile_blueprint(document), base_path=tmp_path)
        entry = admitted.for_node((), "move_both")[0]
        action = entry.unit
        assert len(action.motion_list) == 1 and isinstance(action.motion_list[0], MultiPoseMotion)
        motion = action.motion_list[0]
        frozen = {}
        for ee in motion.targets:
            result = entry.candidates_for(action.name, motion.name, ee=ee)
            assert isinstance(result, Ok)
            frozen[ee] = result.value
            (tmp_path / f"{ee}.yaml").write_text("invalid after admission", encoding="utf-8")

        reads = []
        candidates_for = type(entry).candidates_for

        def read_candidates(self, action_name, motion_name, *, ee=None):
            reads.append((action_name, motion_name, ee))
            return candidates_for(self, action_name, motion_name, ee=ee)

        monkeypatch.setattr(type(entry), "candidates_for", read_candidates)
        plugin._client = object()
        plugin._blueprint = None
        submissions = []
        measurements = []

        async def submit(client, *, target, motion, ordinal, pose_candidates):
            assert client is plugin._client
            submissions.append((target, motion, ordinal, pose_candidates))
            return SimpleNamespace(
                positions=(0.6, 0.5), control_observation=lease.view.observation_ref,
                postprocess_payload={}, ee_goals=None,
            )

        async def measure(client, *, target, commanded_positions, control_observation, motion_name,
                          ee_goals, unchecked_joints):
            assert client is plugin._client and control_observation is lease.view.observation_ref
            assert ee_goals is None and unchecked_joints == ()
            measurements.append((target, commanded_positions, motion_name))
            return commanded_positions, {"verification_mode": "captured_state"}

        monkeypatch.setattr(plugin, "_submit_captured_motion", submit)
        monkeypatch.setattr(plugin, "_postprocess_captured_motion", measure)
        assert await plugin._execute_action(entry, action, entry.ordinal) == 1
        assert reads == [(action.name, motion.name, ee) for ee in motion.targets]
        assert len(submissions) == len(measurements) == 1
        submitted_target, submitted_motion, _ordinal, bundle = submissions[0]
        assert submitted_target is target and submitted_motion is motion
        assert set(bundle) == set(frozen) == {"left_ee", "right_ee"}
        assert all(bundle[ee] is frozen[ee] for ee in frozen)
        assert bundle["left_ee"][0].position == (0.7, 0.2, 1.1)
        assert bundle["right_ee"][0].position == (0.7, -0.2, 1.1)
        completed = [payload for topic, payload in plugin._events.events if topic == "mission.action.completed"]
        assert len(completed) == 1 and completed[0]["motion_count"] == 1
        assert not solver.requests and not plugin._session.submissions

    asyncio.run(scenario())


@pytest.mark.parametrize("failure", ["unknown_ee", "missing_capability", None])
def test_multi_pose_preflight_requires_known_ees_and_explicit_joint_planning_capability(
    monkeypatch, tmp_path, failure,
):
    async def scenario():
        plugin, target, _lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        tools = ("left_ee",) if failure == "unknown_ee" else ("left_ee", "right_ee")
        _configure_dual_model(plugin, target, tools=tools)
        admitted = admit_blueprint(compile_blueprint(_document()))
        capabilities = {Capability.ARM_IK, Capability.ARM_MOTION_PLANNING}
        if failure != "missing_capability":
            capabilities.add(Capability.ARM_MULTI_EE_MOTION_PLANNING)
        descriptor = SolverDescriptor("curobo", "test", frozenset(capabilities))
        calls = []

        def describe(profile):
            calls.append(("descriptor", profile))
            return SolverOk(descriptor)

        def joint_names(profile):
            calls.append(("layout", profile))
            return SolverOk(target.joint_ids)

        session = SimpleNamespace(descriptor=describe, arm_joint_names=joint_names)
        targets = SimpleNamespace(descriptors=(target.descriptor,))
        if failure == "unknown_ee":
            with pytest.raises(PluginContractError, match=r"right_ee.*outside.*tool_frames"):
                plugin._validate_arm_solver_targets(admitted, session, targets)
            assert calls == []
        elif failure == "missing_capability":
            with pytest.raises(PluginContractError, match="does not support simultaneous multi-EE"):
                plugin._validate_arm_solver_targets(admitted, session, targets)
            assert calls == [("descriptor", "left_curobo")]
        else:
            plugin._validate_arm_solver_targets(admitted, session, targets)
            assert calls == [("descriptor", "left_curobo"), ("layout", "left_curobo")]
            assert plugin._arm_profile_targets[("left_curobo", "arm")] is target
        assert not solver.requests and not plugin._session.submissions

    asyncio.run(scenario())
