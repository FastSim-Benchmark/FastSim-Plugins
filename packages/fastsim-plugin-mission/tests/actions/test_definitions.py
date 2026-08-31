from __future__ import annotations

from dataclasses import replace

import pytest

from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.actions import (
    ACTION_DEFINITIONS,
    ActionSpecial,
    DefinitionValidationContext,
    PoseBinding,
    validate_action,
)
from fastsim_plugin_mission.task.config import (
    ActionConfig,
    ActionType,
    TaskConfig,
    task_from_dict,
    task_to_dict,
)
from fastsim_plugin_mission.task.effects import (
    ConfiguredFluidEffect,
    FluidEffectRenderer,
    FluidEffectVerification,
)
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import (
    AttachmentConfig,
    AttachmentOperation,
    FluidMotion,
    JointMotion,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PoseMotion,
)
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource

POSE = PoseConfig(
    source=PoseSource.INLINE,
    frame=PoseFrame.WORLD,
    data=(
        PoseEntry(
            name="candidate",
            position=(0.0, 0.0, 0.0),
            quaternion=(1.0, 0.0, 0.0, 0.0),
        ),
    ),
)

FILL_EFFECT = ConfiguredFluidEffect(
    verification=FluidEffectVerification.VISUAL_ONLY,
    renderer=FluidEffectRenderer.PARTICLE_EMITTER,
    fluid_id="water",
    emitter_id="fill_cup",
)


def c(name: str) -> PoseMotion:
    return PoseMotion(
        name=name,
        kind=MotionKind.POSE,
        arm="arm",
        pose=POSE,
    )


def e(name: str, operation: AttachmentOperation | None = None) -> JointMotion:
    attachment = None
    if operation is not None:
        attachment = AttachmentConfig(operation=operation, object="object", link="body")
    return JointMotion(
        name=name,
        kind=MotionKind.JOINTS,
        arm="arm",
        joints={"finger": 0.0},
        attachment=attachment,
    )


def j(name: str, joints: dict[str, float]) -> JointMotion:
    return JointMotion(
        name=name,
        kind=MotionKind.JOINTS,
        arm="arm",
        joints=joints,
    )


def n(name: str) -> NavigationMotion:
    return NavigationMotion(
        name=name,
        kind=MotionKind.NAVIGATION,
        pose=NavigationPose(x=1.0, y=2.0, yaw=0.5),
    )


def f(name: str) -> FluidMotion:
    return FluidMotion(
        name=name,
        kind=MotionKind.FLUID,
        effect=FILL_EFFECT,
    )


def action(
    action_type: ActionType,
    motions: tuple,
    *,
    special: ActionSpecial | None = None,
) -> ActionConfig:
    return ActionConfig(
        name=f"{action_type.value}_action",
        type=action_type,
        robot="robot",
        motion_list=motions,
        special=special,
    )


VALID_ACTIONS = {
    ActionType.MOVE: action(ActionType.MOVE, (c("move"),)),
    ActionType.NAVIGATE: action(ActionType.NAVIGATE, (n("navigate"),)),
    ActionType.MOVE_TO_JOINT_STATE: action(
        ActionType.MOVE_TO_JOINT_STATE, (j("move", {"j1": 0.0, "j2": 1.0}),)
    ),
    ActionType.RESTORE_JOINT_STATE: action(
        ActionType.RESTORE_JOINT_STATE, (j("restore", {"j1": 0.0}),)
    ),
    ActionType.RETREAT: action(ActionType.RETREAT, (c("retreat"),)),
    ActionType.GRASP: action(ActionType.GRASP, (e("close"),)),
    ActionType.RELEASE: action(
        ActionType.RELEASE, (e("open", AttachmentOperation.DETACH),)
    ),
    ActionType.SAFE_RELEASE: action(
        ActionType.SAFE_RELEASE,
        (
            e("partial_open", AttachmentOperation.DETACH),
            c("retreat"),
            e("open"),
        ),
    ),
    ActionType.ACQUIRE: action(
        ActionType.ACQUIRE,
        (c("grasp"), e("close", AttachmentOperation.ATTACH)),
    ),
    ActionType.PICK: action(
        ActionType.PICK,
        (c("grasp"), e("close", AttachmentOperation.ATTACH), c("lift")),
    ),
    ActionType.PLACE: action(
        ActionType.PLACE,
        (c("place"), e("open", AttachmentOperation.DETACH)),
    ),
    ActionType.INSERT: action(ActionType.INSERT, (c("insert"),)),
    ActionType.PULL: action(
        ActionType.PULL,
        (
            c("grasp"),
            e("close", AttachmentOperation.ATTACH),
            c("pull"),
        ),
    ),
    ActionType.PUSH: action(
        ActionType.PUSH,
        (e("prepare"), c("approach"), c("push")),
    ),
    ActionType.CLICK: action(
        ActionType.CLICK,
        (e("prepare"), c("approach"), c("press"), c("retreat")),
    ),
    ActionType.TWIST: action(
        ActionType.TWIST,
        (
            c("grasp"),
            e("close", AttachmentOperation.ATTACH),
            c("twist_001"),
            c("twist_002"),
            e("open", AttachmentOperation.DETACH),
        ),
    ),
    ActionType.POUR: action(
        ActionType.POUR,
        (c("pour_001"), c("pour_002")),
    ),
    ActionType.FILL: action(
        ActionType.FILL,
        (c("fill"), f("dispense")),
    ),
    ActionType.PULL_REVOLUTE: action(
        ActionType.PULL_REVOLUTE,
        (
            c("grasp"),
            e("close", AttachmentOperation.ATTACH),
            c("pull_arc_001"),
            c("pull_arc_002"),
            e("partial_open", AttachmentOperation.DETACH),
            c("retreat"),
            e("open"),
        ),
    ),
    ActionType.PUSH_REVOLUTE: action(
        ActionType.PUSH_REVOLUTE,
        (e("prepare"), c("approach"), c("push_arc_001"), c("clearance")),
    ),
    ActionType.PULL_AND_PUSH_REVOLUTE: action(
        ActionType.PULL_AND_PUSH_REVOLUTE,
        (
            c("grasp"),
            e("close", AttachmentOperation.ATTACH),
            c("pull_arc_001"),
            c("push_arc_001"),
            c("push_arc_002"),
            e("partial_open", AttachmentOperation.DETACH),
            c("retreat"),
            e("open"),
        ),
    ),
    ActionType.PICK_AND_PLACE: action(
        ActionType.PICK_AND_PLACE,
        (
            c("grasp"),
            e("close", AttachmentOperation.ATTACH),
            c("lift"),
            c("place"),
            e("open", AttachmentOperation.DETACH),
        ),
        special=ActionSpecial(
            pose_bindings=(PoseBinding(motions=("grasp", "place")),)
        ),
    ),
}


def test_registry_is_closed_and_covers_all_22_actions() -> None:
    assert set(ACTION_DEFINITIONS) == set(ActionType)
    assert len(ACTION_DEFINITIONS) == 22


@pytest.mark.parametrize("action_type", list(ActionType))
def test_every_frozen_recipe_validates(action_type: ActionType) -> None:
    validate_action(VALID_ACTIONS[action_type])


def test_optional_recipe_segments_validate_when_present() -> None:
    pick = action(
        ActionType.PICK,
        (
            c("pre_grasp"),
            c("grasp"),
            e("close", AttachmentOperation.ATTACH),
            c("lift"),
            c("orient"),
        ),
    )
    place = action(
        ActionType.PLACE,
        (
            c("pre_place"),
            c("place"),
            e("open", AttachmentOperation.DETACH),
            c("retreat"),
        ),
    )
    insert = action(
        ActionType.INSERT,
        (
            c("pre_insert"),
            c("insert"),
            e("open", AttachmentOperation.DETACH),
            c("retreat"),
        ),
    )
    fill = action(
        ActionType.FILL,
        (c("pre_fill"), c("fill"), f("dispense"), c("retreat")),
    )
    for value in (pick, place, insert, fill):
        validate_action(value)


def test_recipe_rejects_wrong_order_type_and_extra_motion() -> None:
    wrong_order = action(
        ActionType.PUSH,
        (e("prepare"), c("push"), c("approach")),
    )
    with pytest.raises(ConfigurationError, match="expected 'approach'"):
        validate_action(wrong_order)

    wrong_type = action(
        ActionType.MOVE,
        (e("move"),),
    )
    with pytest.raises(ConfigurationError, match="must be 'pose'"):
        validate_action(wrong_type)

    wrong_dispense_type = action(
        ActionType.FILL,
        (c("fill"), c("dispense")),
    )
    with pytest.raises(ConfigurationError, match="must be 'fluid'"):
        validate_action(wrong_dispense_type)

    extra = action(ActionType.MOVE, (c("move"), c("extra")))
    with pytest.raises(ConfigurationError, match="unexpected Motion"):
        validate_action(extra)


def test_numbered_series_must_start_at_001_and_be_contiguous() -> None:
    gap = action(
        ActionType.POUR,
        (c("pour_001"), c("pour_003")),
    )
    with pytest.raises(ConfigurationError, match="expected pour_002"):
        validate_action(gap)

    missing = action(ActionType.POUR, (c("pre_pour"),))
    with pytest.raises(ConfigurationError, match="one or more"):
        validate_action(missing)


def test_marked_attachment_is_required_and_unmarked_attachment_is_forbidden() -> None:
    missing = action(ActionType.RELEASE, (e("open"),))
    with pytest.raises(ConfigurationError, match="requires operation 'detach'"):
        validate_action(missing)

    forbidden_motion = replace(
        c("push"),
        attachment=AttachmentConfig(
            operation=AttachmentOperation.ATTACH,
            object="object",
        ),
    )
    push = action(
        ActionType.PUSH,
        (e("prepare"), c("approach"), forbidden_motion),
    )
    with pytest.raises(ConfigurationError, match="must not change attachment state"):
        validate_action(push)


def test_attachment_object_and_arm_bearing_motions_must_be_consistent() -> None:
    detached_other = replace(
        e("open", AttachmentOperation.DETACH),
        attachment=AttachmentConfig(
            operation=AttachmentOperation.DETACH,
            object="other",
            link="body",
        ),
    )
    twist = action(
        ActionType.TWIST,
        (
            c("grasp"),
            e("close", AttachmentOperation.ATTACH),
            c("twist_001"),
            detached_other,
        ),
    )
    with pytest.raises(ConfigurationError, match="one object"):
        validate_action(twist)

    other_arm = replace(c("lift"), arm="other_arm")
    pick = action(
        ActionType.PICK,
        (c("grasp"), e("close", AttachmentOperation.ATTACH), other_arm),
    )
    with pytest.raises(ConfigurationError, match="must use one arm"):
        validate_action(pick)

def test_pick_and_place_requires_pose_candidate_binding() -> None:
    no_binding = replace(VALID_ACTIONS[ActionType.PICK_AND_PLACE], special=None)
    with pytest.raises(ConfigurationError, match="requires one pose binding"):
        validate_action(no_binding)

    unknown_binding = replace(
        VALID_ACTIONS[ActionType.PICK_AND_PLACE],
        special=ActionSpecial(
            pose_bindings=(PoseBinding(motions=("grasp", "unknown")),)
        ),
    )
    with pytest.raises(ConfigurationError, match="unknown bound Motion"):
        validate_action(unknown_binding)

    non_pose = action(
        ActionType.PICK,
        (c("grasp"), e("close", AttachmentOperation.ATTACH), c("lift")),
        special=ActionSpecial(
            pose_bindings=(PoseBinding(motions=("grasp", "close")),)
        ),
    )
    with pytest.raises(ConfigurationError, match="must be pose"):
        validate_action(non_pose)


def test_joint_capability_context_distinguishes_move_and_restore() -> None:
    context = DefinitionValidationContext(
        arm_joint_names={("robot", "arm"): frozenset({"j1", "j2"})}
    )
    validate_action(VALID_ACTIONS[ActionType.MOVE_TO_JOINT_STATE], context=context)
    validate_action(VALID_ACTIONS[ActionType.RESTORE_JOINT_STATE], context=context)

    incomplete = action(
        ActionType.MOVE_TO_JOINT_STATE,
        (j("move", {"j1": 0.0}),),
    )
    with pytest.raises(ConfigurationError, match="complete arm joint set"):
        validate_action(incomplete, context=context)

    unknown_restore = action(
        ActionType.RESTORE_JOINT_STATE,
        (j("restore", {"unknown": 0.0}),),
    )
    with pytest.raises(ConfigurationError, match="unknown arm joints"):
        validate_action(unknown_restore, context=context)


def test_combined_revolute_is_one_flat_attachment_cycle() -> None:
    combined = VALID_ACTIONS[ActionType.PULL_AND_PUSH_REVOLUTE]
    assert [motion.name for motion in combined.motion_list] == [
        "grasp",
        "close",
        "pull_arc_001",
        "push_arc_001",
        "push_arc_002",
        "partial_open",
        "retreat",
        "open",
    ]
    validate_action(combined)


@pytest.mark.parametrize("action_type", list(ActionType))
def test_every_action_round_trips_through_named_motion_slots(
    action_type: ActionType,
) -> None:
    task = TaskConfig(
        format_version=1,
        name=f"{action_type.value}_task",
        actions=(VALID_ACTIONS[action_type],),
    )
    encoded = task_to_dict(task)
    assert isinstance(encoded, Ok)
    encoded = encoded.value
    encoded_action = encoded["actions"][0]
    assert list(encoded_action)[:4] == ["name", "type", "robot", "motions"]
    assert "motion_list" not in encoded_action
    assert all(
        body is None or "name" not in body
        for body in encoded_action["motions"].values()
    )
    assert task_from_dict(encoded) == Ok(task)


def test_optional_slots_are_explicit_nulls() -> None:
    task = TaskConfig(
        format_version=1,
        name="pick_task",
        actions=(VALID_ACTIONS[ActionType.PICK],),
    )
    encoded = task_to_dict(task)
    assert isinstance(encoded, Ok)
    slots = encoded.value["actions"][0]["motions"]
    assert list(slots) == ["pre_grasp", "grasp", "close", "lift", "orient"]
    assert slots["pre_grasp"] is None
    assert slots["orient"] is None


def test_named_slots_reject_missing_unknown_and_null_required_slots() -> None:
    task = TaskConfig(
        format_version=1,
        name="pick_task",
        actions=(VALID_ACTIONS[ActionType.PICK],),
    )
    missing_result = task_to_dict(task)
    assert isinstance(missing_result, Ok)
    missing_optional = missing_result.value
    del missing_optional["actions"][0]["motions"]["orient"]
    invalid = task_from_dict(missing_optional)
    assert isinstance(invalid, Err)
    assert "optional slots must be present" in str(invalid.error)

    unknown_result = task_to_dict(task)
    assert isinstance(unknown_result, Ok)
    unknown_null = unknown_result.value
    unknown_null["actions"][0]["motions"]["legacy"] = None
    invalid = task_from_dict(unknown_null)
    assert isinstance(invalid, Err)
    assert "unknown Motion slot" in str(invalid.error)

    required_result = task_to_dict(task)
    assert isinstance(required_result, Ok)
    required_null = required_result.value
    required_null["actions"][0]["motions"]["grasp"] = None
    invalid = task_from_dict(required_null)
    assert isinstance(invalid, Err)
    assert "must not be null" in str(invalid.error)


def test_numbered_slot_series_is_recipe_ordered_and_strict() -> None:
    task = TaskConfig(
        format_version=1,
        name="pour_task",
        actions=(VALID_ACTIONS[ActionType.POUR],),
    )
    encoded = task_to_dict(task)
    assert isinstance(encoded, Ok)
    encoded = encoded.value
    slots = encoded["actions"][0]["motions"]
    assert list(slots) == ["pre_pour", "pour_001", "pour_002"]

    encoded["actions"][0]["motions"] = dict(reversed(list(slots.items())))
    decoded = task_from_dict(encoded)
    assert isinstance(decoded, Ok)
    decoded = decoded.value
    assert [motion.name for motion in decoded.actions[0].motion_list] == [
        "pour_001",
        "pour_002",
    ]

    gap_result = task_to_dict(task)
    assert isinstance(gap_result, Ok)
    gap = gap_result.value
    gap["actions"][0]["motions"]["pour_003"] = gap["actions"][0]["motions"].pop(
        "pour_002"
    )
    invalid = task_from_dict(gap)
    assert isinstance(invalid, Err)
    assert "expected Motion slot 'pour_002'" in str(invalid.error)

    null_result = task_to_dict(task)
    assert isinstance(null_result, Ok)
    null_series = null_result.value
    null_series["actions"][0]["motions"]["pour_001"] = None
    invalid = task_from_dict(null_series)
    assert isinstance(invalid, Err)
    assert "series slots must not be null" in str(invalid.error)
