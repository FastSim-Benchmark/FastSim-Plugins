"""Closed Action definitions and recipe validation for all V1 types."""

from __future__ import annotations

import re
from collections.abc import Mapping
from dataclasses import dataclass
from enum import StrEnum
from types import MappingProxyType

from fastsim_plugin_mission.task.config.enums import ActionType
from fastsim_plugin_mission.task.config.models import ActionConfig, TaskConfig
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.models import (
    AttachmentOperation,
    JointMotion,
    MotionConfig,
    MotionKind,
    PoseMotion,
)


class AttachmentRule(StrEnum):
    FORBIDDEN = "forbidden"
    ATTACH = "attach"
    DETACH = "detach"


@dataclass(frozen=True, slots=True)
class RecipeStep:
    """One exact, optional, or one-or-more numbered recipe step."""

    motion_kind: MotionKind
    name: str | None = None
    series_prefix: str | None = None
    optional: bool = False
    attachment: AttachmentRule = AttachmentRule.FORBIDDEN

    def __post_init__(self) -> None:
        if (self.name is None) == (self.series_prefix is None):
            raise ValueError("RecipeStep requires exactly one of name or series_prefix")
        if self.series_prefix is not None and self.optional:
            raise ValueError("numbered recipe series cannot be optional")

    @property
    def description(self) -> str:
        if self.name is not None:
            suffix = "?" if self.optional else ""
            return f"{self.motion_kind.value}:{self.name}{suffix}"
        return f"{self.motion_kind.value}:{self.series_prefix}_001..N"


@dataclass(frozen=True, slots=True)
class DefinitionValidationContext:
    """Optional robot capability facts used by semantic validation."""

    arm_joint_names: Mapping[tuple[str, str], frozenset[str]]


@dataclass(frozen=True, slots=True)
class ActionDefinition:
    """The exact flat Motion recipe for one closed Action type."""

    type: ActionType
    recipe: tuple[RecipeStep, ...]
    complete_joint_target: bool = False
    partial_joint_target: bool = False

    def validate(
        self,
        action: ActionConfig,
        *,
        path: str = "$.action",
        context: DefinitionValidationContext | None = None,
    ) -> None:
        if action.type is not self.type:
            raise ConfigurationError(
                f"{path}.type",
                f"definition {self.type.value!r} cannot validate {action.type.value!r}",
            )
        self._validate_recipe(action, path)
        self._validate_arm_consistency(action, path)
        self._validate_attachment_identity(action, path)
        self._validate_pose_bindings(action, path)
        self._validate_liquid_effect(action, path)
        self._validate_joint_capability(action, path, context)

    def compile_slots(
        self,
        slots: Mapping[str, MotionConfig | None],
        *,
        path: str,
    ) -> tuple[MotionConfig, ...]:
        """Compile named authoring slots into the recipe's execution order."""

        remaining = set(slots)
        ordered: list[MotionConfig] = []
        for step in self.recipe:
            if step.name is not None:
                slot_name = step.name
                slot_path = f"{path}.{slot_name}"
                if slot_name not in slots:
                    raise ConfigurationError(
                        path,
                        f"missing Motion slot {slot_name!r}; optional slots must be "
                        "present with null when unused",
                    )
                remaining.remove(slot_name)
                motion = slots[slot_name]
                if motion is None:
                    if not step.optional:
                        raise ConfigurationError(
                            slot_path,
                            f"required Motion slot {slot_name!r} must not be null",
                        )
                    continue
                if motion.name != slot_name:
                    raise ConfigurationError(
                        slot_path,
                        f"compiled Motion name {motion.name!r} does not match its slot",
                    )
                self._validate_step_motion(motion, step, slot_path)
                ordered.append(motion)
                continue

            assert step.series_prefix is not None
            pattern = re.compile(rf"^{re.escape(step.series_prefix)}_(\d{{3}})$")
            series: list[tuple[int, str]] = []
            for slot_name in slots:
                match = pattern.fullmatch(slot_name)
                if match is not None:
                    series.append((int(match.group(1)), slot_name))
            series.sort()
            if not series:
                raise ConfigurationError(
                    path,
                    f"expected one or more {step.description} Motion slots",
                )
            for expected_number, (number, slot_name) in enumerate(series, start=1):
                expected_name = f"{step.series_prefix}_{expected_number:03d}"
                if number != expected_number or slot_name != expected_name:
                    raise ConfigurationError(
                        f"{path}.{slot_name}",
                        f"expected Motion slot {expected_name!r}, got {slot_name!r}",
                    )
                remaining.remove(slot_name)
                motion = slots[slot_name]
                if motion is None:
                    raise ConfigurationError(
                        f"{path}.{slot_name}",
                        "numbered Motion series slots must not be null",
                    )
                if motion.name != slot_name:
                    raise ConfigurationError(
                        f"{path}.{slot_name}",
                        f"compiled Motion name {motion.name!r} does not match its slot",
                    )
                self._validate_step_motion(motion, step, f"{path}.{slot_name}")
                ordered.append(motion)

        if remaining:
            unknown = ", ".join(repr(name) for name in sorted(remaining))
            raise ConfigurationError(path, f"unknown Motion slot(s): {unknown}")
        return tuple(ordered)

    def authored_slots(
        self,
        action: ActionConfig,
        *,
        path: str,
    ) -> tuple[tuple[str, MotionConfig | None], ...]:
        """Return canonical named slots, including null optional slots."""

        self.validate(action, path=path)
        remaining = {motion.name: motion for motion in action.motion_list}
        slots: list[tuple[str, MotionConfig | None]] = []
        for step in self.recipe:
            if step.name is not None:
                slots.append((step.name, remaining.pop(step.name, None)))
                continue
            assert step.series_prefix is not None
            number = 1
            while True:
                name = f"{step.series_prefix}_{number:03d}"
                motion = remaining.pop(name, None)
                if motion is None:
                    break
                slots.append((name, motion))
                number += 1
        if remaining:
            raise ConfigurationError(
                path,
                f"cannot serialize unexpected Motion slots: {sorted(remaining)}",
            )
        return tuple(slots)

    def _validate_recipe(self, action: ActionConfig, path: str) -> None:
        motions = action.motion_list
        motion_index = 0
        for step in self.recipe:
            if step.series_prefix is not None:
                expected_number = 1
                consumed = 0
                pattern = re.compile(
                    rf"^{re.escape(step.series_prefix)}_(\d{{3}})$"
                )
                while motion_index < len(motions):
                    match = pattern.fullmatch(motions[motion_index].name)
                    if match is None:
                        break
                    number = int(match.group(1))
                    if number != expected_number:
                        raise ConfigurationError(
                            f"{path}.motions.{motions[motion_index].name}",
                            f"expected {step.series_prefix}_{expected_number:03d}, "
                            f"got {motions[motion_index].name!r}",
                        )
                    self._validate_step_motion(
                        motions[motion_index],
                        step,
                        f"{path}.motions.{motions[motion_index].name}",
                    )
                    motion_index += 1
                    expected_number += 1
                    consumed += 1
                if consumed == 0:
                    raise ConfigurationError(
                        f"{path}.motions",
                        f"expected one or more {step.description} Motions",
                    )
                continue

            if step.optional and (
                motion_index >= len(motions)
                or motions[motion_index].name != step.name
            ):
                continue
            if motion_index >= len(motions):
                raise ConfigurationError(
                    f"{path}.motions",
                    f"missing required Motion {step.description}",
                )
            motion = motions[motion_index]
            if motion.name != step.name:
                raise ConfigurationError(
                    f"{path}.motions.{motion.name}",
                    f"expected {step.name!r}, got {motion.name!r}",
                )
            self._validate_step_motion(
                motion,
                step,
                f"{path}.motions.{motion.name}",
            )
            motion_index += 1

        if motion_index != len(motions):
            motion = motions[motion_index]
            raise ConfigurationError(
                f"{path}.motions.{motion.name}",
                f"unexpected Motion {motion.name!r} after recipe completed",
            )

    @staticmethod
    def _validate_step_motion(
        motion: MotionConfig,
        step: RecipeStep,
        motion_path: str,
    ) -> None:
        if motion.kind is not step.motion_kind:
            raise ConfigurationError(
                f"{motion_path}.kind",
                f"Motion {motion.name!r} must be {step.motion_kind.value!r}",
            )
        attachment = motion.attachment
        if step.attachment is AttachmentRule.FORBIDDEN:
            if attachment is not None:
                raise ConfigurationError(
                    f"{motion_path}.attachment",
                    f"Motion {motion.name!r} must not change attachment state",
                )
            return
        required = (
            AttachmentOperation.ATTACH
            if step.attachment is AttachmentRule.ATTACH
            else AttachmentOperation.DETACH
        )
        if attachment is None or attachment.operation is not required:
            raise ConfigurationError(
                f"{motion_path}.attachment",
                f"Motion {motion.name!r} requires operation {required.value!r}",
            )

    @staticmethod
    def _validate_arm_consistency(action: ActionConfig, path: str) -> None:
        arms = {
            motion.arm
            for motion in action.motion_list
            if hasattr(motion, "arm")
        }
        if len(arms) > 1:
            raise ConfigurationError(
                f"{path}.motions",
                f"all arm-bearing Motions in one Action must use one arm; got {sorted(arms)}",
            )

    @staticmethod
    def _validate_attachment_identity(action: ActionConfig, path: str) -> None:
        attachments = [
            motion.attachment
            for motion in action.motion_list
            if motion.attachment is not None
        ]
        if not attachments:
            return
        objects = {attachment.object for attachment in attachments}
        if len(objects) > 1:
            raise ConfigurationError(
                f"{path}.motions",
                "all attachment operations in one Action must reference one object",
            )
        links = {attachment.link for attachment in attachments if attachment.link is not None}
        if len(links) > 1:
            raise ConfigurationError(
                f"{path}.motions",
                "non-empty attachment links must agree within one Action",
            )

    @staticmethod
    def _validate_pose_bindings(action: ActionConfig, path: str) -> None:
        special = action.special
        motion_by_name = {motion.name: motion for motion in action.motion_list}
        if special is not None:
            for binding_index, binding in enumerate(special.pose_bindings):
                for motion_name in binding.motions:
                    binding_path = (
                        f"{path}.special.pose_bindings[{binding_index}].motions"
                    )
                    if motion_name not in motion_by_name:
                        raise ConfigurationError(
                            binding_path,
                            f"unknown bound Motion {motion_name!r}",
                        )
                    if not isinstance(motion_by_name[motion_name], PoseMotion):
                        raise ConfigurationError(
                            binding_path,
                            f"bound Motion {motion_name!r} must be pose",
                        )
        if action.type is ActionType.PICK_AND_PLACE and (special is None or not any(
            {"grasp", "place"}.issubset(binding.motions)
            for binding in special.pose_bindings
        )):
            raise ConfigurationError(
                f"{path}.special.pose_bindings",
                "pick_and_place requires one pose binding containing 'grasp' and 'place'",
            )

    @staticmethod
    def _validate_liquid_effect(action: ActionConfig, path: str) -> None:
        liquid = None if action.special is None else action.special.liquid
        if action.type is ActionType.FILL:
            if liquid is None:
                raise ConfigurationError(
                    f"{path}.special.liquid",
                    "fill requires exactly one visual liquid effect",
                )
            return
        if liquid is not None:
            raise ConfigurationError(
                f"{path}.special.liquid",
                "visual liquid effects are only valid for fill actions",
            )

    def _validate_joint_capability(
        self,
        action: ActionConfig,
        path: str,
        context: DefinitionValidationContext | None,
    ) -> None:
        if not (self.complete_joint_target or self.partial_joint_target):
            return
        motion = action.motion_list[0]
        if not isinstance(motion, JointMotion):
            return
        if context is None:
            return
        key = (action.robot, motion.arm)
        expected = context.arm_joint_names.get(key)
        if expected is None:
            raise ConfigurationError(
                f"{path}.motions.{motion.name}.arm",
                f"no arm joint capability is available for robot={action.robot!r}, "
                f"arm={motion.arm!r}",
            )
        actual = set(motion.joints)
        if self.complete_joint_target and actual != set(expected):
            missing = sorted(set(expected) - actual)
            extra = sorted(actual - set(expected))
            raise ConfigurationError(
                f"{path}.motions.{motion.name}.joints",
                f"move_to_joint_state requires the complete arm joint set; "
                f"missing={missing}, extra={extra}",
            )
        if self.partial_joint_target and not actual.issubset(expected):
            extra = sorted(actual - set(expected))
            raise ConfigurationError(
                f"{path}.motions.{motion.name}.joints",
                f"restore_joint_state contains unknown arm joints: {extra}",
            )


def _step(
    motion_kind: MotionKind,
    name: str,
    *,
    optional: bool = False,
    attachment: AttachmentRule = AttachmentRule.FORBIDDEN,
) -> RecipeStep:
    return RecipeStep(
        motion_kind=motion_kind,
        name=name,
        optional=optional,
        attachment=attachment,
    )


def _series(motion_kind: MotionKind, prefix: str) -> RecipeStep:
    return RecipeStep(motion_kind=motion_kind, series_prefix=prefix)


C = MotionKind.POSE
J = MotionKind.JOINTS
N = MotionKind.NAVIGATION
E = MotionKind.JOINTS
A = AttachmentRule.ATTACH
D = AttachmentRule.DETACH


_DEFINITIONS = {
    ActionType.MOVE: ActionDefinition(ActionType.MOVE, (_step(C, "move"),)),
    ActionType.NAVIGATE: ActionDefinition(
        ActionType.NAVIGATE, (_step(N, "navigate"),)
    ),
    ActionType.MOVE_TO_JOINT_STATE: ActionDefinition(
        ActionType.MOVE_TO_JOINT_STATE,
        (_step(J, "move"),),
        complete_joint_target=True,
    ),
    ActionType.RESTORE_JOINT_STATE: ActionDefinition(
        ActionType.RESTORE_JOINT_STATE,
        (_step(J, "restore"),),
        partial_joint_target=True,
    ),
    ActionType.RETREAT: ActionDefinition(ActionType.RETREAT, (_step(C, "retreat"),)),
    ActionType.GRASP: ActionDefinition(ActionType.GRASP, (_step(E, "close"),)),
    ActionType.RELEASE: ActionDefinition(
        ActionType.RELEASE, (_step(E, "open", attachment=D),)
    ),
    ActionType.SAFE_RELEASE: ActionDefinition(
        ActionType.SAFE_RELEASE,
        (
            _step(E, "partial_open", attachment=D),
            _step(C, "retreat"),
            _step(E, "open"),
        ),
    ),
    ActionType.ACQUIRE: ActionDefinition(
        ActionType.ACQUIRE,
        (
            _step(C, "pre_grasp", optional=True),
            _step(C, "grasp"),
            _step(E, "close", attachment=A),
        ),
    ),
    ActionType.PICK: ActionDefinition(
        ActionType.PICK,
        (
            _step(C, "pre_grasp", optional=True),
            _step(C, "grasp"),
            _step(E, "close", attachment=A),
            _step(C, "lift"),
            _step(C, "orient", optional=True),
        ),
    ),
    ActionType.PLACE: ActionDefinition(
        ActionType.PLACE,
        (
            _step(C, "pre_place", optional=True),
            _step(C, "place"),
            _step(E, "open", attachment=D),
            _step(C, "retreat", optional=True),
        ),
    ),
    ActionType.INSERT: ActionDefinition(
        ActionType.INSERT,
        (
            _step(C, "pre_insert", optional=True),
            _step(C, "insert"),
            _step(E, "open", optional=True, attachment=D),
            _step(C, "retreat", optional=True),
        ),
    ),
    ActionType.PULL: ActionDefinition(
        ActionType.PULL,
        (
            _step(C, "pre_grasp", optional=True),
            _step(C, "grasp"),
            _step(E, "close", attachment=A),
            _step(C, "pull"),
        ),
    ),
    ActionType.PUSH: ActionDefinition(
        ActionType.PUSH,
        (
            _step(E, "prepare"),
            _step(C, "approach"),
            _step(C, "push"),
            _step(C, "retreat", optional=True),
        ),
    ),
    ActionType.CLICK: ActionDefinition(
        ActionType.CLICK,
        (
            _step(E, "prepare"),
            _step(C, "approach"),
            _step(C, "press"),
            _step(C, "retreat"),
            _step(E, "open", optional=True),
        ),
    ),
    ActionType.TWIST: ActionDefinition(
        ActionType.TWIST,
        (
            _step(C, "pre_grasp", optional=True),
            _step(C, "grasp"),
            _step(E, "close", attachment=A),
            _series(C, "twist"),
            _step(E, "open", attachment=D),
            _step(C, "retreat", optional=True),
        ),
    ),
    ActionType.POUR: ActionDefinition(
        ActionType.POUR,
        (_step(C, "pre_pour", optional=True), _series(C, "pour")),
    ),
    ActionType.FILL: ActionDefinition(
        ActionType.FILL,
        (
            _step(C, "pre_fill", optional=True),
            _step(C, "fill"),
            _step(C, "retreat", optional=True),
        ),
    ),
    ActionType.PULL_REVOLUTE: ActionDefinition(
        ActionType.PULL_REVOLUTE,
        (
            _step(C, "pre_grasp", optional=True),
            _step(C, "grasp"),
            _step(E, "close", attachment=A),
            _series(C, "pull_arc"),
            _step(E, "partial_open", attachment=D),
            _step(C, "retreat"),
            _step(E, "open"),
        ),
    ),
    ActionType.PUSH_REVOLUTE: ActionDefinition(
        ActionType.PUSH_REVOLUTE,
        (
            _step(E, "prepare"),
            _step(C, "approach"),
            _series(C, "push_arc"),
            _step(C, "clearance"),
            _step(E, "open", optional=True),
        ),
    ),
    ActionType.PULL_AND_PUSH_REVOLUTE: ActionDefinition(
        ActionType.PULL_AND_PUSH_REVOLUTE,
        (
            _step(C, "pre_grasp", optional=True),
            _step(C, "grasp"),
            _step(E, "close", attachment=A),
            _series(C, "pull_arc"),
            _series(C, "push_arc"),
            _step(E, "partial_open", attachment=D),
            _step(C, "retreat"),
            _step(E, "open"),
        ),
    ),
    ActionType.PICK_AND_PLACE: ActionDefinition(
        ActionType.PICK_AND_PLACE,
        (
            _step(C, "pre_grasp", optional=True),
            _step(C, "grasp"),
            _step(E, "close", attachment=A),
            _step(C, "lift"),
            _step(C, "pre_place", optional=True),
            _step(C, "place"),
            _step(E, "open", attachment=D),
            _step(C, "retreat", optional=True),
        ),
    ),
}


ACTION_DEFINITIONS: Mapping[ActionType, ActionDefinition] = MappingProxyType(
    _DEFINITIONS
)


def get_action_definition(action_type: ActionType) -> ActionDefinition:
    return ACTION_DEFINITIONS[action_type]


def compile_motion_slots(
    action_type: ActionType,
    slots: Mapping[str, MotionConfig | None],
    *,
    path: str,
) -> tuple[MotionConfig, ...]:
    """Compile external named Motion slots into the internal ordered tuple."""

    return get_action_definition(action_type).compile_slots(slots, path=path)


def authored_motion_slots(
    action: ActionConfig,
    *,
    path: str = "$.action",
) -> tuple[tuple[str, MotionConfig | None], ...]:
    """Expose one Action in canonical recipe-slot order for serialization."""

    return get_action_definition(action.type).authored_slots(action, path=path)


def validate_action(
    action: ActionConfig,
    *,
    path: str = "$.action",
    context: DefinitionValidationContext | None = None,
) -> None:
    get_action_definition(action.type).validate(action, path=path, context=context)


def validate_task(
    task: TaskConfig,
    *,
    context: DefinitionValidationContext | None = None,
) -> None:
    for index, action in enumerate(task.actions):
        validate_action(action, path=f"$.actions[{index}]", context=context)
