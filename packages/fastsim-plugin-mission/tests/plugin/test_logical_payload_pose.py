"""Task-logical payloads use measured captures without physical attachments."""

import asyncio
import copy
import math
from collections import Counter
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.planning import PlanningCaptureError
from fastsim.api.scene import Pose
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission._checkpoint_fastsim import execute_checkpoint
from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.motions import MotionKind, PoseMotion
from fastsim_plugin_mission.task.pose import (
    PoseConfig,
    PoseEntry,
    PoseFrame,
    PoseSource,
    PoseTarget,
    PoseTrans,
)
from fastsim_plugin_mission.task.unisolver import Ok, Transform
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    CuroboAttachmentSelection,
    RobotAlignmentSource,
)
from tests.plugin.test_blueprint_checkpoint import Checkpoints, document
from tests.plugin.test_blueprint_plugin import _context
from tests.plugin.test_curobo_profile_runtime import _configured_plugin, _projection


def _pose(xyz, yaw=0.0, world="world"):
    return Pose(world, xyz, (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)))


def _fixture():
    plugin = object.__new__(MissionPlugin)
    plugin._planning_pause = None
    target = SimpleNamespace(actor="arm", entity_id="robot")
    selection = CuroboAttachmentSelection("cup")
    plugin._pose_entity_ids = {"cup": "cup"}
    plugin._curobo_attachment_selections = {"curobo": selection}
    plugin._logical_payload_fences = Counter()
    plugin._logical_payload_transitions = set()
    plugin._curobo_profile_targets = {("curobo", "arm"): target}
    plugin._solver_configuration = SimpleNamespace(solvers=(SimpleNamespace(
        key="curobo", robot_model=SimpleNamespace(alias="arm"),
    ),))
    source = RobotAlignmentSource("b" * 64, "c" * 64, "tool", ("joint",), (), attachment_link="tcp")
    plugin._solver_session = SimpleNamespace(arm_alignment_source=lambda _profile: Ok(source))
    planning = SimpleNamespace(
        capture_id="capture-c0", run_id="run", plan_digest="a" * 64,
        generation=1, session_id="session", plugin_instance_id="plugin",
        authorization_digest="d" * 64, profile="collision-aware",
        object_angular_tolerances=(),
        publication=SimpleNamespace(sim_tick=10),
        scene_catalog=SimpleNamespace(links=(SimpleNamespace(
            entity_id="robot", link_id="robot/tool", authored_name="tool",
        ),)),
        scene_state=SimpleNamespace(
            entity_states=(SimpleNamespace(entity_id="cup", pose=_pose((1., 2., 3.), math.pi / 2)),),
            link_states=(SimpleNamespace(link_id="robot/tool", pose=_pose((1., 3., 3.), math.pi)),),
            attachments=(),
        ),
        frame_catalog=SimpleNamespace(frames=(SimpleNamespace(
            owner_entity_id="robot", owner_link_id="robot/tool", name="tcp", frame_id="robot/tcp",
        ),)),
        frame_transforms=(SimpleNamespace(
            source_frame="robot/tcp", target_frame="world", target_T_source=_pose((1., 3., 3.2), math.pi),
        ),),
    )
    root = PoseEntry("goal", (4., 5., 6.), (1., 0., 0., 0.))
    motion = PoseMotion(
        "place", MotionKind.POSE, "arm",
        PoseTarget("world_to_cup", PoseConfig(PoseSource.INLINE, PoseFrame.WORLD, (root,)),
                   (PoseTrans("cup_to_tcp", from_object="cup", to_link="tcp"),)),
        solver_profile="curobo", ee="tcp",
    )
    return plugin, target, planning, motion, root


@pytest.mark.parametrize("case", ("identity", "quaternion_sign", "offset", "rotation", "foreign_owner",
                                  "duplicate_frame", "duplicate_link", "missing_transform"))
def test_physical_link_semantic_alias_requires_unique_identical_captured_pose(case):
    plugin, target, planning, _motion, _root = _fixture()
    frame = planning.frame_catalog.frames[0]
    frame.name = "tool"
    planning.frame_transforms[0].target_T_source = _pose((1., 3., 3.), math.pi)
    if case == "quaternion_sign":
        pose = planning.frame_transforms[0].target_T_source
        planning.frame_transforms[0].target_T_source = Pose(
            pose.frame_id, pose.xyz_m, tuple(-q for q in pose.quat_xyzw),
        )
    elif case == "offset":
        planning.frame_transforms[0].target_T_source = _pose((1., 3., 3.001), math.pi)
    elif case == "rotation":
        planning.frame_transforms[0].target_T_source = _pose((1., 3., 3.), math.pi + .001)
    elif case == "foreign_owner":
        planning.scene_catalog.links += (SimpleNamespace(
            entity_id="robot", link_id="robot/other", authored_name="other",
        ),)
        frame.owner_link_id = "robot/other"
    elif case == "duplicate_frame":
        planning.frame_catalog.frames *= 2
    elif case == "duplicate_link":
        planning.scene_catalog.links *= 2
    elif case == "missing_transform":
        planning.frame_transforms = ()
    if case in {"identity", "quaternion_sign"}:
        actual = plugin._captured_object_to_target_link(planning, target, "cup", "tool", "robot/tool")
        expected = (_pose((1., 2., 3.), math.pi / 2), _pose((1., 3., 3.), math.pi))
        relation = plugin._fastsim_pose_transform(expected[0], "world").inverse().compose(
            plugin._fastsim_pose_transform(expected[1], "world"),
        )
        assert actual.position == pytest.approx(relation.position)
        assert actual.quaternion == pytest.approx(relation.quaternion)
    else:
        with pytest.raises(PluginContractError):
            plugin._captured_object_to_target_link(planning, target, "cup", "tool", "robot/tool")


@pytest.mark.parametrize("tools, expected", [
    (("tcp",), "tcp"),
    (("other_tcp",), "other_tcp"),
    (("tcp", "other_tcp"), None),
    (("undeclared_tcp",), None),
    ((), None),
])
def test_named_payload_slots_use_only_the_single_declared_robot_tool(tools, expected):
    plugin, target, planning, _motion, _root = _fixture()
    model = plugin._solver_configuration.solvers[0].robot_model
    model.tool_frames = tools
    source = RobotAlignmentSource(
        "b" * 64, "c" * 64, "tool", ("joint",), (),
        attachment_links=("other_tcp", "tcp"),
    )
    plugin._solver_session.arm_alignment_source = lambda _profile: Ok(source)
    resolved = plugin._arm_alignment_source("curobo")
    assert resolved.attachment_link == expected
    assert resolved.attachment_links == source.attachment_links
    assert source.attachment_link is None
    if expected == "tcp":
        bindings = plugin._logical_payload_bindings(planning, target)
        assert len(bindings) == 1
        assert bindings[0].anchor == "tcp"
    elif expected is None:
        with pytest.raises(PluginContractError, match="attachment anchor"):
            plugin._logical_payload_bindings(planning, target)


def test_legacy_payload_anchor_is_preserved_with_multiple_robot_tools():
    plugin, _target, _planning, _motion, _root = _fixture()
    plugin._solver_configuration.solvers[0].robot_model.tool_frames = ("tcp", "other_tcp")
    assert plugin._arm_alignment_source("curobo").attachment_link == "tcp"


def _evaluate(plugin, target, planning, motion, root):
    return plugin._apply_pose_target_trans(
        planning, target, motion, (Transform(root.position, root.quaternion),),
    )[0]


def test_logical_pose_uses_observed_rotated_object_and_offset_tcp():
    plugin, target, planning, motion, root = _fixture()
    goal = _evaluate(plugin, target, planning, motion, root)
    assert goal.position == pytest.approx((5., 5., 6.2))
    assert goal.quaternion == pytest.approx((math.sqrt(.5), 0., 0., math.sqrt(.5)))
    assert planning.scene_state.attachments == ()
    planning.scene_state.entity_states[0].pose = _pose((1.1, 2., 3.), math.pi / 2)
    fresh_goal = _evaluate(plugin, target, planning, motion, root)
    assert fresh_goal.position == pytest.approx((5., 5.1, 6.2))


def test_physical_relation_stays_authoritative_when_logical_selection_exists():
    plugin, target, planning, motion, root = _fixture()
    planning.scene_state.attachments = (SimpleNamespace(
        parent_entity_id="robot", child_entity_id="cup", parent_link_id="robot/tool",
        parent_frame_id="robot/tool-frame", parent_T_child=_pose((.2, 0., 0.), world="robot/tool-frame"),
    ),)
    goal = _evaluate(plugin, target, planning, motion, root)
    assert goal.position == pytest.approx((3.8, 5., 6.2))
    assert goal.quaternion == pytest.approx((1., 0., 0., 0.))


def test_equivalent_profile_selections_share_one_observed_relation():
    plugin, target, planning, motion, root = _fixture()
    plugin._curobo_attachment_selections["waist"] = CuroboAttachmentSelection("cup")
    plugin._curobo_profile_targets["waist", "arm"] = target
    assert _evaluate(plugin, target, planning, motion, root).position == pytest.approx((5., 5., 6.2))


@pytest.mark.parametrize("invalid", (
    "no_selection", "wrong_object", "missing_object", "duplicate_object", "missing_owner_pose",
    "duplicate_owner_pose", "missing_tcp_pose", "duplicate_tcp_pose", "duplicate_tcp_name",
    "foreign_tcp_owner", "foreign_object_world", "foreign_tcp_world", "foreign_robot",
    "physical_foreign_owner", "physical_ambiguous", "anchor_mismatch",
))
def test_logical_pose_rejects_unproven_or_ambiguous_relations(invalid):
    plugin, target, planning, motion, root = _fixture()
    scene = planning.scene_state
    if invalid == "no_selection":
        plugin._curobo_attachment_selections.clear()
    elif invalid == "wrong_object":
        plugin._curobo_attachment_selections["curobo"] = CuroboAttachmentSelection("plate")
    elif invalid == "missing_object":
        scene.entity_states = ()
    elif invalid == "duplicate_object":
        scene.entity_states *= 2
    elif invalid == "missing_owner_pose":
        scene.link_states = ()
    elif invalid == "duplicate_owner_pose":
        scene.link_states *= 2
    elif invalid == "missing_tcp_pose":
        planning.frame_transforms = ()
    elif invalid == "duplicate_tcp_pose":
        planning.frame_transforms *= 2
    elif invalid == "duplicate_tcp_name":
        planning.frame_catalog.frames *= 2
    elif invalid == "foreign_tcp_owner":
        planning.frame_catalog.frames[0].owner_link_id = "another-robot/tool"
    elif invalid == "foreign_object_world":
        scene.entity_states[0].pose = _pose((1., 2., 3.), world="another-world")
    elif invalid == "foreign_tcp_world":
        planning.frame_transforms[0].target_T_source = _pose((1., 3., 3.2), world="another-world")
    elif invalid == "foreign_robot":
        plugin._curobo_profile_targets["curobo", "arm"] = SimpleNamespace(actor="arm", entity_id="another-robot")
    elif invalid in {"physical_foreign_owner", "physical_ambiguous"}:
        record = SimpleNamespace(
            parent_entity_id="another-robot" if invalid == "physical_foreign_owner" else "robot",
            child_entity_id="cup", parent_link_id="robot/tool", parent_frame_id="robot/tool-frame",
            parent_T_child=_pose((0., 0., 0.), world="robot/tool-frame"),
        )
        scene.attachments = (record,) * (2 if invalid == "physical_ambiguous" else 1)
    elif invalid == "anchor_mismatch":
        planning.scene_catalog.links += (SimpleNamespace(
            entity_id="robot", link_id="robot/other", authored_name="other",
        ),)
        planning.frame_catalog.frames[0].owner_link_id = "robot/other"
        source = plugin._solver_session.arm_alignment_source("curobo").value
        plugin._solver_session.arm_alignment_source = lambda _profile: Ok(replace(source, attachment_link="tool"))
    with pytest.raises(PluginContractError):
        _evaluate(plugin, target, planning, motion, root)


@pytest.mark.parametrize("change", ("detach", "reattach", "robot", "generation", "run_id", "plan_digest",
                                  "session_id", "plugin_instance_id", "authorization_digest", "profile", "tick"))
def test_logical_handoff_fences_selection_instances_and_capture_epoch(change):
    plugin, target, planned, _motion, _root = _fixture()
    bindings = plugin._logical_payload_bindings(planned, target)
    witnesses = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    fresh.capture_id = "capture-c1"
    fresh.publication.sim_tick = 11
    if change == "detach":
        plugin._curobo_attachment_selections.clear()
    elif change == "reattach":
        plugin._curobo_attachment_selections["curobo"] = CuroboAttachmentSelection("cup")
    elif change == "robot":
        plugin._curobo_profile_targets["curobo", "arm"] = SimpleNamespace(actor="arm", entity_id="another-robot")
    elif change == "tick":
        fresh.publication.sim_tick = 9
    elif change == "generation":
        fresh.generation = 2
    else:
        setattr(fresh, change, "changed")
    with pytest.raises(PluginContractError):
        plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)


@pytest.mark.parametrize(("translation", "rotation", "accepted"), (
    (.0005, 0., True), (.002, 0., False), (0., .0005, True), (0., .002, False),
))
def test_logical_handoff_checks_linear_and_angular_slip_before_submission(translation, rotation, accepted):
    plugin, target, planned, _motion, _root = _fixture()
    bindings = plugin._logical_payload_bindings(planned, target)
    witnesses = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    fresh.capture_id = "capture-c1"
    fresh.publication.sim_tick = 11
    fresh.scene_state.entity_states[0].pose = _pose((1. + translation, 2., 3.), math.pi / 2 + rotation)
    if accepted:
        plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)
    else:
        with pytest.raises(PlanningCaptureError, match="slipped") as raised:
            plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)
        assert raised.value.code == "CAPTURE_STALE"


def test_logical_handoff_accepts_quaternion_sign_and_rigid_shared_world_motion():
    plugin, target, planned, _motion, _root = _fixture()
    bindings = plugin._logical_payload_bindings(planned, target)
    witnesses = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    fresh.publication.sim_tick = 11
    for state in (*fresh.scene_state.entity_states, *fresh.scene_state.link_states):
        old = state.pose
        state.pose = Pose(old.frame_id, tuple(x + .01 for x in old.xyz_m), tuple(-q for q in old.quat_xyzw))
    tcp = fresh.frame_transforms[0]
    old = tcp.target_T_source
    tcp.target_T_source = Pose(old.frame_id, tuple(x + .01 for x in old.xyz_m), tuple(-q for q in old.quat_xyzw))
    plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)


def test_fresh_attempt_measures_new_relation_after_a_safe_stale_retry():
    plugin, target, planned, _motion, _root = _fixture()
    bindings = plugin._logical_payload_bindings(planned, target)
    old = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    fresh.capture_id = "retry-c0"
    fresh.publication.sim_tick = 12
    fresh.scene_state.entity_states[0].pose = _pose((1.02, 2., 3.), math.pi / 2)
    new = plugin._captured_logical_payload_witnesses(fresh, target, bindings)
    assert new[0].anchor_T_object.position != old[0].anchor_T_object.position
    plugin._validate_logical_payload_witnesses(fresh, fresh, target, bindings, new)


@pytest.mark.parametrize("other_hand", [False, True])
@pytest.mark.parametrize("change", (None, "slip", "detach", "reattach", "world", "scope", "epoch"))
def test_profiled_arm_actual_c0_c1_rejects_unproven_logical_payload_before_control(
    monkeypatch, tmp_path, change, other_hand,
):
    async def scenario():
        import fastsim_plugin_mission.plugin as module

        plugin, target, lease, _service, solver = await _configured_plugin(monkeypatch, tmp_path)
        solver.source = replace(solver.source, attachment_link="tool_link")
        plugin._curobo_attachment_selections = {"left_curobo": CuroboAttachmentSelection("objects.cup")}
        plugin._curobo_profile_targets = {("left_curobo", "arm"): target}
        plugin._pose_entity_ids = {"cup": "objects.cup"}
        planning = lease.view
        planning.authorization_digest = "d" * 64
        planning.scene_catalog.links = (SimpleNamespace(
            entity_id="robots.arm", link_id="links.arm.tool", authored_name="tool_link",
        ),)
        planning.scene_state.link_states = (SimpleNamespace(
            link_id="links.arm.tool", pose=_pose((1., 3., 3.), world="frame.world"),
        ),)
        planning.scene_state.entity_states = (SimpleNamespace(
            entity_id="objects.cup", pose=_pose((1., 2., 3.), world="frame.world"),
        ),)
        if other_hand:
            plugin._curobo_attachment_selections["left_curobo\0other_tool"] = CuroboAttachmentSelection(
                "objects.charger", "other_tool",
            )
            planning.scene_catalog.links += (SimpleNamespace(
                entity_id="robots.arm", link_id="links.arm.other", authored_name="other_tool",
            ),)
            planning.scene_state.link_states += (SimpleNamespace(
                link_id="links.arm.other", pose=_pose((2., 3., 3.), world="frame.world"),
            ),)
            planning.scene_state.entity_states += (SimpleNamespace(
                entity_id="objects.charger", pose=_pose((2., 2., 3.), world="frame.world"),
            ),)
        moving = (("objects.charger", "objects.cup", "robots.arm") if other_hand
                  else ("objects.cup", "robots.arm"))
        validated = SimpleNamespace(**vars(planning))
        validated.scene_state = SimpleNamespace(**vars(planning.scene_state))
        validated.scene_state.entity_states = copy.deepcopy(planning.scene_state.entity_states)
        validated.publication = SimpleNamespace(sim_tick=8)
        validated.capture_id = "actual-c1"
        validated.publication.sim_tick = 8
        validated.observation_ref = lease.revalidation.validated_at.observation_ref
        lease.revalidation.validated_at = validated
        lease.revalidation.result.validated_at_capture_id = validated.capture_id
        lease.revalidation.result.expected_motion_entities = moving
        captures = []

        async def project(observed, _resolver, _scales, **kwargs):
            captures.append(observed.capture_id)
            assert kwargs["attachment_selections"] == tuple(plugin._curobo_attachment_selections.values())
            return _projection(solver.source)

        monkeypatch.setattr(module, "capture_curobo_projection", project)
        original_revalidate = lease.revalidate

        async def revalidate(**kwargs):
            assert kwargs["expected_motion_entities"] == moving
            result = await original_revalidate(**kwargs)
            if change == "slip":
                validated.scene_state.entity_states[0].pose = _pose((1.002, 2., 3.), world="frame.world")
            elif change == "detach":
                plugin._curobo_attachment_selections.clear()
            elif change == "reattach":
                plugin._curobo_attachment_selections["left_curobo"] = CuroboAttachmentSelection("objects.cup")
            elif change == "world":
                validated.scene_state.entity_states[0].pose = _pose((1., 2., 3.), world="other-world")
            elif change == "scope":
                result.result.expected_motion_entities = ("robots.arm",)
            elif change == "epoch":
                validated.generation = 2
            return result

        lease.revalidate = revalidate
        root = PoseEntry("goal", (.75, -.2, 1.1), (1., 0., 0., 0.))
        motion = PoseMotion(
            "place", MotionKind.POSE, "arm",
            PoseTarget("world_to_cup", PoseConfig(PoseSource.INLINE, PoseFrame.WORLD, (root,)),
                       (PoseTrans("cup_to_tool_link", from_object="cup", to_link="tool_link"),)),
            solver_profile="left_curobo", ee="arm",
        )
        if change is None:
            await plugin._submit_profiled_arm_bounded(target=target, motion=motion, ordinal=1, pose_candidates=(root,))
            assert len(plugin._session.submissions) == 1
            assert captures == [planning.capture_id]
        else:
            with pytest.raises((PluginContractError, PlanningCaptureError)):
                await plugin._submit_profiled_arm_bounded(
                    target=target, motion=motion, ordinal=1, pose_candidates=(root,),
                )
            assert plugin._session.submissions == []
        assert lease.closed and lease.revalidation.closed
        assert not plugin._logical_payload_fences and not plugin._logical_payload_transitions

    asyncio.run(scenario())


def test_official_payload_transition_is_exclusive_with_planning_and_always_settles(monkeypatch):
    async def scenario():
        plugin, target, _planning, _motion, _root = _fixture()
        plugin._retain_logical_payload_fence(target)
        plugin._retain_logical_payload_fence(target)
        with pytest.raises(PluginContractError, match="in-flight"):
            await plugin._execute_curobo_attachment_motion(
                action_name="detach", motion=SimpleNamespace(), target=target, ordinal=1,
            )
        plugin._release_logical_payload_fence(target)
        assert plugin._logical_payload_fences[target.actor, target.entity_id] == 1
        plugin._release_logical_payload_fence(target)
        assert not plugin._logical_payload_fences
        started, release = asyncio.Event(), asyncio.Event()

        async def transition(**_kwargs):
            started.set()
            await release.wait()

        monkeypatch.setattr(plugin, "_execute_curobo_attachment_transition", transition)
        task = asyncio.create_task(plugin._execute_curobo_attachment_motion(
            action_name="attach", motion=SimpleNamespace(), target=target, ordinal=2,
        ))
        await asyncio.wait_for(started.wait(), 1.)
        with pytest.raises(PluginContractError, match="unsettled"):
            plugin._retain_logical_payload_fence(target)
        with pytest.raises(PluginContractError, match="in-flight"):
            await plugin._execute_curobo_attachment_motion(
                action_name="another", motion=SimpleNamespace(), target=target, ordinal=3,
            )
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        assert not plugin._logical_payload_transitions and not plugin._logical_payload_fences
        release.set()
        await plugin._execute_curobo_attachment_motion(
            action_name="retry", motion=SimpleNamespace(), target=target, ordinal=4,
        )
        assert not plugin._logical_payload_transitions
        plugin._retain_logical_payload_fence(target)
        plugin._release_logical_payload_fence(target)

    asyncio.run(scenario())


def test_actual_checkpoint_restores_selection_token_but_rejects_old_capture_epoch(tmp_path):
    async def scenario():
        checkpoints = Checkpoints()
        harness = _context(document(), tmp_path, extra_services={"checkpoint": checkpoints.service})
        plugin = harness.plugin
        await plugin.prepare(harness.context)
        fixture, target, planned, _motion, _root = _fixture()
        token = fixture._curobo_attachment_selections["curobo"]
        plugin._curobo_attachment_selections = {"curobo": token}
        graph = plugin._task.blueprint
        save = graph.nodes["save"]
        await execute_checkpoint(plugin, save, save.config)
        plugin._curobo_attachment_selections = {"curobo": CuroboAttachmentSelection("cup")}
        old_builder = plugin._navigation_world_builder
        restore = graph.nodes["restore"]
        await execute_checkpoint(plugin, restore, restore.config)
        assert plugin._curobo_attachment_selections["curobo"] is token
        assert plugin._navigation_world_builder is not old_builder
        assert not plugin._logical_payload_fences and not plugin._logical_payload_transitions
        assert plugin._blueprint_generation == 2
        fixture._curobo_attachment_selections = plugin._curobo_attachment_selections
        bindings = fixture._logical_payload_bindings(planned, target)
        witnesses = fixture._captured_logical_payload_witnesses(planned, target, bindings)
        fresh = copy.deepcopy(planned)
        fresh.generation = 2
        with pytest.raises(PluginContractError, match="epoch"):
            fixture._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)
        new_bindings = fixture._logical_payload_bindings(fresh, target)
        new_witnesses = fixture._captured_logical_payload_witnesses(fresh, target, new_bindings)
        fixture._validate_logical_payload_witnesses(fresh, fresh, target, new_bindings, new_witnesses)
        await plugin.close()

    asyncio.run(scenario())


@pytest.mark.parametrize(("translation", "rotation", "accepted"), (
    (.0005, .008, True), (0., .0088, False), (.001001, .002, False),
    (0., .005236, True),
))
def test_declared_object_policy_controls_only_its_angular_handoff(translation, rotation, accepted):
    plugin, target, planned, _motion, _root = _fixture()
    planned.object_angular_tolerances = (("cup", math.radians(.5)),)
    bindings = plugin._logical_payload_bindings(planned, target)
    witnesses = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    fresh.publication.sim_tick = 11
    fresh.scene_state.entity_states[0].pose = _pose((1. + translation, 2., 3.), math.pi / 2 + rotation)
    if accepted:
        plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)
    else:
        with pytest.raises(PlanningCaptureError, match="slipped"):
            plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)


def test_handoff_rejects_policy_drift_with_same_run_identity():
    plugin, target, planned, _motion, _root = _fixture()
    planned.object_angular_tolerances = (("cup", math.radians(.5)),)
    bindings = plugin._logical_payload_bindings(planned, target)
    witnesses = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    fresh.object_angular_tolerances = (("cup", math.radians(1.)),)
    with pytest.raises(PluginContractError, match="authority or epoch"):
        plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)


@pytest.mark.parametrize("rotation", [0., 1e-7])
def test_explicit_zero_handoff_accepts_only_unchanged_relative_rotation(rotation):
    plugin, target, planned, _motion, _root = _fixture()
    planned.object_angular_tolerances = (("cup", 0.),)
    bindings = plugin._logical_payload_bindings(planned, target)
    witnesses = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    fresh.scene_state.entity_states[0].pose = _pose((1., 2., 3.), math.pi / 2 + rotation)
    if rotation:
        with pytest.raises(PlanningCaptureError, match="slipped"):
            plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)
    else:
        plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)


def test_other_objects_policy_does_not_relax_selected_payload():
    plugin, target, planned, _motion, _root = _fixture()
    planned.object_angular_tolerances = (("another-object", math.radians(.5)),)
    bindings = plugin._logical_payload_bindings(planned, target)
    witnesses = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    fresh.scene_state.entity_states[0].pose = _pose((1., 2., 3.), math.pi / 2 + .002)
    with pytest.raises(PlanningCaptureError, match="slipped"):
        plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)


def test_explicit_angle_policy_preserves_euclidean_one_mm_translation():
    plugin, target, planned, _motion, _root = _fixture()
    planned.object_angular_tolerances = (("cup", math.radians(.5)),)
    bindings = plugin._logical_payload_bindings(planned, target)
    witnesses = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    fresh.scene_state.entity_states[0].pose = _pose((1.0008, 2.0008, 3.), math.pi / 2 + .002)
    with pytest.raises(PlanningCaptureError, match="slipped"):
        plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)


def test_unsupported_capture_api_fails_explicitly():
    plugin, target, planned, _motion, _root = _fixture()
    bindings = plugin._logical_payload_bindings(planned, target)
    witnesses = plugin._captured_logical_payload_witnesses(planned, target, bindings)
    fresh = copy.deepcopy(planned)
    del fresh.object_angular_tolerances
    with pytest.raises(PluginContractError, match="requires FastSim capture object angular policies"):
        plugin._validate_logical_payload_witnesses(planned, fresh, target, bindings, witnesses)
