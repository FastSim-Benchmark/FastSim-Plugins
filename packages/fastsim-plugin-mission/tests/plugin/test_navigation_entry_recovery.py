"""Entry proposals cannot become control without two planners and live completion."""

import asyncio
import math
from dataclasses import replace
from types import SimpleNamespace
from unittest.mock import AsyncMock

import pytest

from fastsim_plugin_mission.plugin import (
    MissionPlugin,
    PluginContractError,
    _ArmPlanInfeasible,
    _capability_motions,
    _NavigationEntryNeeded,
    _NavigationPlanningFailure,
)
from fastsim_plugin_mission.task.actions.authoring import compile_action
from fastsim_plugin_mission.task.actions.definitions import validate_action
from fastsim_plugin_mission.task.motions.codec import decode_motion, encode_motion
from fastsim_plugin_mission.task.motions.navigation_entry import decode_entry_recovery, translated_start
from fastsim_plugin_mission.task.unisolver import FrameId
from fastsim_plugin_mission.task.unisolver import Ok as SolverOk
from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    NavigationCostmap,
    NavigationDirection,
    NavigationPath,
    NavigationPathValidationResult,
    NavigationPlanRequest,
    NavigationPose2D,
)
from tests.plugin.test_fastsim_contract import _binding


def action():
    return compile_action({
        "type": "navigate", "robot": "g2", "solver_profile": "navigation",
        "position": [1., 0.], "yaw": 0., "free_joints": ["x", "y", "yaw"],
        "entry_recovery": {"solver_profile": "curobo", "offsets": [[-.2, 0], [0, -.2]]},
    }, name="navigate", path="$")


def test_entry_codec_and_capability_inventory():
    compiled = action()
    validate_action(compiled)
    motion = compiled.motion_list[0]
    assert decode_motion(encode_motion(motion), "$") == motion
    nav, arm = _capability_motions(compiled)
    assert nav is motion and arm.withdrawal and arm.solver_profile == "curobo"
    assert set(arm.joints) == set(motion.free_joints)
    assert arm.unspecified_joints == "hold_current" and not arm.free_joints
    assert arm.allow_boundary_collision == "none"
    assert len(compiled.motion_list) == 1
    roles = MissionPlugin._solver_profile_roles(SimpleNamespace(units=(compiled,)))
    assert set(roles) == {"navigation", "curobo"}
    assert roles["navigation"].value == "navigation" and roles["curobo"].value == "arm"


@pytest.mark.parametrize("change", [
    {"offsets": []}, {"offsets": [[0, 0]]}, {"offsets": [[1.01, 0]]},
    {"offsets": [[float("nan"), 0]]}, {"offsets": [[True, 0]]},
    {"offsets": [[.1, 0], [.1, 0]]}, {"offsets": [[.1]]},
    {"offsets": [[.1, 0]] * 17}, {"offsets": "back"},
    {"solver_profile": " "}, {"timeout_s": True}, {"timeout_s": 301},
    {"timeout_s": 0}, {"ignore_collision": True},
])
def test_unbounded_or_ambiguous_recovery_refused(change):
    with pytest.raises((ValueError, TypeError)):
        decode_entry_recovery({"solver_profile": "curobo", "offsets": [[-.2, 0]], **change})


def test_offsets_follow_base_yaw_without_normalizing_winding():
    assert translated_start(1, 2, 2.5 * math.pi, (-.2, 0)) == pytest.approx((1, 1.8, 2.5 * math.pi))
    nav = action().motion_list[0]
    for changes in ({"free_joints": ()}, {"unspecified_joints": "free"}, {"solver_profile": None}):
        with pytest.raises(ValueError):
            replace(nav, **changes)


def rig(monkeypatch, *, nav_failures=(), arm_failures=(), invalid_path=None, invalid_validation=False):
    plugin = MissionPlugin(_binding(config={}))
    plugin._client = object()
    plugin._motion_ordinal = 1
    events, commands, captures, commits, requests = [], [], [], [], []
    frame = FrameId("world")
    footprint = CircleFootprint(.4)
    world = SimpleNamespace(costmap=NavigationCostmap(frame, ((0,),), 1., revision=7),
                            footprint=footprint, provenance=SimpleNamespace(capture_id="original"))
    request = NavigationPlanRequest(NavigationPose2D(frame, 0, 0, 0), NavigationPose2D(frame, 1, 0, 0), footprint)
    failed = _NavigationEntryNeeded(world, request, (0., 0., 2 * math.pi), RuntimeError("no path"))
    target = SimpleNamespace(joint_ids=("x", "y", "yaw"))
    nav_failures, arm_failures = list(nav_failures), list(arm_failures)

    def plan(profile, actual_world, proposed):
        requests.append(proposed)
        assert actual_world is world and proposed.footprint is footprint
        assert proposed.candidates == request.candidates
        error = nav_failures.pop(0) if nav_failures else None
        if error:
            return None, error
        poses = (proposed.start, proposed.goal)
        if invalid_path == "nan":
            poses = (replace(proposed.start, x=float("nan")), proposed.goal)
        if invalid_path == "endpoint":
            poses = (replace(proposed.start, x=10.), proposed.goal)
        return NavigationPath(poses, (NavigationDirection.FORWARD,) * 2, 7, 0, 0), None

    def validate(profile, actual):
        assert actual.footprint is footprint and actual.costmap is world.costmap
        return SolverOk(NavigationPathValidationResult(invalid_validation, False, 0, 7))

    async def thread(label, function, *args, **kwargs):
        return function(*args)

    async def arm(**kwargs):
        motion = kwargs["motion"]
        assert motion.withdrawal and motion.allow_boundary_collision == "none"
        assert motion.joints["yaw"] == pytest.approx(2 * math.pi)
        commands.append(motion)
        error = arm_failures.pop(0) if arm_failures else None
        if error:
            raise error
        return SimpleNamespace(positions=(.2, 0, 2 * math.pi), control_observation="controller-done")

    async def postprocess(client, **kwargs):
        assert kwargs["control_observation"] == "controller-done"
        captures.append(kwargs)
        return (.199, 0, 2 * math.pi), {"verification_mode": "captured_state"}

    monkeypatch.setattr(plugin, "_solver_session", SimpleNamespace(validate_navigation_path=validate))
    monkeypatch.setattr(plugin, "_run_retained_thread", thread)
    monkeypatch.setattr(plugin, "_plan_navigation_outcome", plan)
    monkeypatch.setattr(plugin, "_navigation_joint_positions_for_pose", lambda target, x, y, yaw: (x, y, yaw))
    monkeypatch.setattr(plugin, "_target_for_motion", lambda motion: target)
    monkeypatch.setattr(plugin, "_submit_profiled_arm_bounded", arm)
    monkeypatch.setattr(plugin, "_postprocess_captured_motion", postprocess)
    monkeypatch.setattr(plugin, "_commit_target_positions", lambda t, p: commits.append(p))
    monkeypatch.setattr(plugin, "_publish", lambda topic, data: events.append((topic, data)))
    return plugin, target, action().motion_list[0], failed, events, commands, captures, commits, requests


def test_candidate_selection_and_measured_completion(monkeypatch):
    p, t, m, f, events, commands, captures, commits, requests = rig(
        monkeypatch, nav_failures=[_NavigationPlanningFailure("blocked", "no_path")])
    asyncio.run(p._recover_navigation_entry(t, m, 1, f))
    assert len(requests) == 2 and len(commands) == len(captures) == 1
    assert commits == [(.199, 0, 2 * math.pi)]
    assert events[-1][0] == "mission.navigation.entry.completed"


@pytest.mark.parametrize("failure", ["timeout", "backend", "control", "cancel", "measurement"])
def test_errors_after_or_outside_infeasible_planning_never_try_another_candidate(monkeypatch, failure):
    error = asyncio.CancelledError() if failure == "cancel" else PluginContractError(failure)
    p, t, m, f, events, _commands, _captures, commits, requests = rig(
        monkeypatch, nav_failures=[error] if failure == "backend" else (),
        arm_failures=[error] if failure not in {"backend", "measurement"} else ())
    if failure == "measurement":
        monkeypatch.setattr(p, "_postprocess_captured_motion", AsyncMock(side_effect=error))
    with pytest.raises((PluginContractError, asyncio.CancelledError)):
        asyncio.run(p._recover_navigation_entry(t, m, 1, f))
    assert len(requests) == 1 and not commits
    assert not any(topic.endswith("completed") for topic, _ in events)


def test_only_arm_infeasibility_can_try_another_candidate(monkeypatch):
    p, t, m, f, _, commands, captures, _, requests = rig(monkeypatch, arm_failures=[_ArmPlanInfeasible("blocked")])
    asyncio.run(p._recover_navigation_entry(t, m, 1, f))
    assert len(requests) == len(commands) == 2 and len(captures) == 1


def test_failed_cleanup_cannot_be_treated_as_a_clean_infeasible_candidate(monkeypatch):
    error = _ArmPlanInfeasible("blocked")
    error.add_note("planning lease cleanup failed")
    p, t, m, f, _, commands, _, commits, requests = rig(monkeypatch, arm_failures=[error])
    with pytest.raises(PluginContractError, match="incomplete planning attempt"):
        asyncio.run(p._recover_navigation_entry(t, m, 1, f))
    assert len(requests) == len(commands) == 1 and not commits


def test_missing_controller_observation_refuses_completion(monkeypatch):
    p, t, m, f, events, _, captures, commits, _ = rig(monkeypatch)
    monkeypatch.setattr(p, "_submit_profiled_arm_bounded", AsyncMock(
        return_value=SimpleNamespace(positions=(.2, 0, 0), control_observation=None)))
    with pytest.raises(PluginContractError, match="completion evidence"):
        asyncio.run(p._recover_navigation_entry(t, m, 1, f))
    assert not captures and not commits and not any(topic.endswith("completed") for topic, _ in events)


@pytest.mark.parametrize("failure", ["nan", "endpoint", "collision"])
def test_invalid_preflight_never_submits_arm_control(monkeypatch, failure):
    p, t, m, f, _, commands, _, commits, _ = rig(
        monkeypatch, invalid_path=failure, invalid_validation=failure == "collision")
    with pytest.raises(PluginContractError):
        asyncio.run(p._recover_navigation_entry(t, m, 1, f))
    assert not commands and not commits


def test_recovery_exhaustion_never_falls_back_to_direct_control(monkeypatch):
    p, t, m, f, _, commands, _, _, requests = rig(
        monkeypatch, nav_failures=[_NavigationPlanningFailure("blocked", "no_path")] * 2)
    with pytest.raises(PluginContractError, match="exhausted"):
        asyncio.run(p._recover_navigation_entry(t, m, 1, f))
    assert len(requests) == 2 and not commands


def test_success_discards_prediction_and_recaptures_navigation_once(monkeypatch):
    p, t, m, f, _, _, _, _, _ = rig(monkeypatch)
    calls, fences = [], []

    async def navigation(**kwargs):
        calls.append(kwargs["motion"])
        if len(calls) == 1:
            raise f
        assert kwargs["motion"].entry_recovery is None
        return ("fresh navigation", "fresh observation")

    monkeypatch.setattr(p, "_submit_profiled_navigation_fenced", navigation)
    monkeypatch.setattr(p, "_retain_logical_payload_fence", lambda target: fences.append("retain"))
    monkeypatch.setattr(p, "_release_logical_payload_fence", lambda target: fences.append("release"))
    result = asyncio.run(p._submit_profiled_navigation_bounded(target=t, motion=m, ordinal=1))
    assert result == ("fresh navigation", "fresh observation")
    assert len(calls) == 2 and fences == ["retain", "release"]


def test_recovery_timeout_releases_fence_and_never_starts_navigation(monkeypatch):
    p, t, m, f, _, _, _, _, _ = rig(monkeypatch)
    m = replace(m, entry_recovery=replace(m.entry_recovery, timeout_s=.01))
    fences = []
    navigation = AsyncMock(side_effect=f)
    cancelled = []

    async def recovery(*args):
        try:
            await asyncio.Event().wait()
        finally:
            cancelled.append(True)

    monkeypatch.setattr(p, "_submit_profiled_navigation_fenced", navigation)
    monkeypatch.setattr(p, "_recover_navigation_entry", recovery)
    monkeypatch.setattr(p, "_retain_logical_payload_fence", lambda target: fences.append("retain"))
    monkeypatch.setattr(p, "_release_logical_payload_fence", lambda target: fences.append("release"))
    with pytest.raises(TimeoutError):
        asyncio.run(p._submit_profiled_navigation_bounded(target=t, motion=m, ordinal=1))
    assert navigation.await_count == 1 and cancelled == [True] and fences == ["retain", "release"]


def test_ordinary_navigation_does_not_invoke_recovery(monkeypatch):
    p, t, m, _, _, _, _, _, _ = rig(monkeypatch)
    navigation = AsyncMock(return_value=("navigation", "observation"))
    recovery = AsyncMock()
    monkeypatch.setattr(p, "_submit_profiled_navigation_fenced", navigation)
    monkeypatch.setattr(p, "_recover_navigation_entry", recovery)
    monkeypatch.setattr(p, "_retain_logical_payload_fence", lambda target: None)
    monkeypatch.setattr(p, "_release_logical_payload_fence", lambda target: None)
    assert asyncio.run(p._submit_profiled_navigation_bounded(target=t, motion=m, ordinal=1)) == (
        "navigation", "observation",
    )
    recovery.assert_not_awaited()


def test_navigation_failure_notes_survive_entry_signal_and_stop_recovery(monkeypatch):
    p, t, m, f, _, _, _, _, _ = rig(monkeypatch)
    error = _NavigationPlanningFailure("no path", "no_path")
    error.add_note("capture cleanup failed")
    signal = _NavigationEntryNeeded(f.world, f.request, f.current_positions, error)
    navigation = AsyncMock(side_effect=signal)
    recovery = AsyncMock()
    fences = []
    monkeypatch.setattr(p, "_submit_profiled_navigation_fenced", navigation)
    monkeypatch.setattr(p, "_recover_navigation_entry", recovery)
    monkeypatch.setattr(p, "_retain_logical_payload_fence", lambda target: fences.append("retain"))
    monkeypatch.setattr(p, "_release_logical_payload_fence", lambda target: fences.append("release"))
    with pytest.raises(PluginContractError, match="failed capture cleanup"):
        asyncio.run(p._submit_profiled_navigation_bounded(target=t, motion=m, ordinal=1))
    recovery.assert_not_awaited()
    assert fences == ["retain", "release"]


def test_solver_no_path_code_is_preserved_for_recovery(monkeypatch):
    from fastsim_plugin_mission.task.unisolver import Err

    p, _, _, f, _, _, _, _, _ = rig(monkeypatch)
    error = SimpleNamespace(message="blocked", backend_code="no_path")
    monkeypatch.setattr(p, "_solver_session", SimpleNamespace(
        apply_navigation_context=lambda *args: SolverOk(None),
        plan_navigation=lambda *args: Err(error),
    ))
    with pytest.raises(_NavigationPlanningFailure) as caught:
        p._plan_navigation("navigation", f.world, f.request)
    assert caught.value.backend_code == "no_path"
