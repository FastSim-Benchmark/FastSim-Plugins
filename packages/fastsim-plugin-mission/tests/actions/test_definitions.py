from __future__ import annotations

from dataclasses import replace

import pytest

from fastsim_plugin_mission.task.actions import (
    ACTION_DEFINITIONS,
    ActionSpecial,
    DefinitionValidationContext,
    PoseBinding,
    validate_action,
)
from fastsim_plugin_mission.task.actions.authoring import compile_action
from fastsim_plugin_mission.task.config import ActionConfig, ActionType
from fastsim_plugin_mission.task.effects import (
    ConfiguredFluidEffect,
    FluidEffectRenderer,
    FluidEffectVerification,
)
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import (
    AttachmentOperation,
    CuroboAttachmentMotion,
    FluidMotion,
    JointMotion,
    MotionKind,
    NavigationMotion,
    NavigationPose,
    PhysicalAttachmentMotion,
    PoseMotion,
)
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource, PoseTarget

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
GRASP_POSE = replace(POSE, frame=PoseFrame.OBJECT, object="object")
FILL_EFFECT = ConfiguredFluidEffect(
    verification=FluidEffectVerification.VISUAL_ONLY,
    renderer=FluidEffectRenderer.PARTICLE_EMITTER,
    fluid_id="water",
    emitter_id="fill_cup",
)


def c(name: str, *, arm: str = "arm") -> PoseMotion:
    return PoseMotion(
        name=name,
        kind=MotionKind.POSE,
        arm=arm,
        target=PoseTarget(
            name="world_to_ee",
            pose=GRASP_POSE if name == "grasp" else POSE,
        ),
    )


def e(name: str, *, arm: str = "arm") -> JointMotion:
    return JointMotion(
        name=name,
        kind=MotionKind.JOINTS,
        arm=arm,
        joints={"finger": 0.0},
    )


def j(name: str, joints: dict[str, float]) -> JointMotion:
    return JointMotion(name, MotionKind.JOINTS, "arm", joints)


def n(name: str) -> NavigationMotion:
    return NavigationMotion(
        name=name,
        kind=MotionKind.NAVIGATION,
        pose=NavigationPose(x=1.0, y=2.0, yaw=0.5),
    )


def f(name: str) -> FluidMotion:
    return FluidMotion(name=name, kind=MotionKind.FLUID, effect=FILL_EFFECT)


def pa(
    operation: AttachmentOperation = AttachmentOperation.ATTACH,
) -> PhysicalAttachmentMotion:
    return PhysicalAttachmentMotion(
        name="change",
        kind=MotionKind.PHYSICAL_ATTACHMENT,
        arm="arm",
        operation=operation,
        object="object",
        link="ee" if operation is AttachmentOperation.ATTACH else None,
    )


def ca(
    operation: AttachmentOperation = AttachmentOperation.ATTACH,
) -> CuroboAttachmentMotion:
    return CuroboAttachmentMotion(
        name="change",
        kind=MotionKind.CUROBO_ATTACHMENT,
        solver_profile="arm_solver",
        operation=operation,
        object="object",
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
    ActionType.REVOLUTE: compile_action(
        {"type": "revolute", "joint": "door/hinge", "angle": 0.8}, name="revolute_action",
        actor={"robot": "robot", "revolute": {"arm": "wholebody", "solver_profile": "qp", "contacts": {
            "door/hinge": {"geometry": "handle", "robot_frames": ["ee"]},
        }}}, path="$",
    ),
    ActionType.CUSTOM: action(ActionType.CUSTOM, (j("custom_step", {"j1": 0.0}),)),
    ActionType.MOVE: action(ActionType.MOVE, (c("move"),)),
    ActionType.NAVIGATE: action(ActionType.NAVIGATE, (n("navigate"),)),
    ActionType.MOVE_TO_JOINT_STATE: action(ActionType.MOVE_TO_JOINT_STATE, (j("move", {"j1": 0.0, "j2": 1.0}),)),
    ActionType.RESTORE_JOINT_STATE: action(ActionType.RESTORE_JOINT_STATE, (j("restore", {"j1": 0.0}),)),
    ActionType.RETREAT: action(ActionType.RETREAT, (c("retreat"),)),
    ActionType.GRASP: action(ActionType.GRASP, (e("close"),)),
    ActionType.RELEASE: action(ActionType.RELEASE, (e("open"),)),
    ActionType.SAFE_RELEASE: action(ActionType.SAFE_RELEASE, (e("partial_open"), c("retreat"), e("open"))),
    ActionType.ACQUIRE: action(ActionType.ACQUIRE, (c("grasp"), e("close"))),
    ActionType.PICK: action(ActionType.PICK, (c("grasp"), e("close"))),
    ActionType.PLACE: action(ActionType.PLACE, (c("place"), e("open"))),
    ActionType.INSERT: action(ActionType.INSERT, (c("insert"),)),
    ActionType.PULL: action(ActionType.PULL, (c("grasp"), e("close"), c("pull"))),
    ActionType.PUSH: action(ActionType.PUSH, (e("prepare"), c("approach"), c("push"))),
    ActionType.CLICK: action(ActionType.CLICK, (e("prepare"), c("approach"), c("press"), c("retreat"))),
    ActionType.TWIST: action(
        ActionType.TWIST,
        (c("grasp"), e("close"), c("twist_001"), c("twist_002"), e("open")),
    ),
    ActionType.POUR: action(ActionType.POUR, (c("pour_001"), c("pour_002"))),
    ActionType.FILL: action(ActionType.FILL, (c("fill"), f("dispense"))),
    ActionType.PULL_REVOLUTE: action(
        ActionType.PULL_REVOLUTE,
        (
            c("grasp"),
            e("close"),
            c("pull_arc_001"),
            c("pull_arc_002"),
            e("partial_open"),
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
            e("close"),
            c("pull_arc_001"),
            c("push_arc_001"),
            e("partial_open"),
            c("retreat"),
            e("open"),
        ),
    ),
    ActionType.PICK_AND_PLACE: action(
        ActionType.PICK_AND_PLACE,
        (c("grasp"), e("close"), c("place"), e("open")),
        special=ActionSpecial(pose_bindings=(PoseBinding(motions=("grasp", "place")),)),
    ),
    ActionType.PHYSICAL_ATTACHMENT: action(ActionType.PHYSICAL_ATTACHMENT, (pa(),)),
    ActionType.CUROBO_ATTACHMENT: action(ActionType.CUROBO_ATTACHMENT, (ca(),)),
}


def test_registry_is_closed_and_covers_all_actions() -> None:
    assert set(ACTION_DEFINITIONS) == set(ActionType)
    assert len(ACTION_DEFINITIONS) == 26


@pytest.mark.parametrize("action_type", list(ActionType))
def test_every_frozen_recipe_validates(action_type: ActionType) -> None:
    validate_action(VALID_ACTIONS[action_type])


def test_kinematic_recipes_do_not_require_attachment_tails() -> None:
    for action_type in (
        ActionType.ACQUIRE,
        ActionType.PICK,
        ActionType.PLACE,
        ActionType.TWIST,
        ActionType.PULL_REVOLUTE,
        ActionType.PICK_AND_PLACE,
    ):
        validate_action(VALID_ACTIONS[action_type])


def test_attachment_actions_accept_only_their_independent_motion_kind() -> None:
    with pytest.raises(ConfigurationError, match="must be 'physical_attachment'"):
        validate_action(action(ActionType.PHYSICAL_ATTACHMENT, (ca(),)))
    with pytest.raises(ConfigurationError, match="must be 'curobo_attachment'"):
        validate_action(action(ActionType.CUROBO_ATTACHMENT, (pa(),)))


def test_optional_recipe_segments_validate_when_present() -> None:
    pick = action(
        ActionType.CUSTOM,
        (c("pre_grasp"), c("grasp"), e("close"), c("lift"), c("orient")),
    )
    place = action(
        ActionType.PLACE,
        (c("pre_place"), c("place"), e("open"), c("retreat")),
    )
    for value in (pick, place):
        validate_action(value)


def test_recipe_rejects_wrong_order_type_and_extra_motion() -> None:
    with pytest.raises(ConfigurationError, match="expected 'approach'"):
        validate_action(action(ActionType.PUSH, (e("prepare"), c("push"), c("approach"))))
    with pytest.raises(ConfigurationError, match="must be 'pose'"):
        validate_action(action(ActionType.MOVE, (e("move"),)))
    with pytest.raises(ConfigurationError, match="unexpected Motion"):
        validate_action(action(ActionType.MOVE, (c("move"), c("extra"))))


def test_numbered_series_must_start_at_001_and_be_contiguous() -> None:
    with pytest.raises(ConfigurationError, match="expected pour_002"):
        validate_action(action(ActionType.POUR, (c("pour_001"), c("pour_003"))))


def test_arm_consistency_remains_kinematic_only() -> None:
    pick = action(ActionType.PICK, (c("grasp"), e("close", arm="gripper")))
    validate_action(pick)


def test_pick_and_place_allows_independent_pose_candidates() -> None:
    no_binding = replace(VALID_ACTIONS[ActionType.PICK_AND_PLACE], special=None)
    validate_action(no_binding)


def test_joint_capability_context_distinguishes_move_and_restore() -> None:
    context = DefinitionValidationContext(arm_joint_names={("robot", "arm"): frozenset({"j1", "j2"})})
    validate_action(VALID_ACTIONS[ActionType.MOVE_TO_JOINT_STATE], context=context)
    validate_action(VALID_ACTIONS[ActionType.RESTORE_JOINT_STATE], context=context)
    with pytest.raises(ConfigurationError, match="complete arm joint set"):
        validate_action(
            action(ActionType.MOVE_TO_JOINT_STATE, (j("move", {"j1": 0.0}),)),
            context=context,
        )
