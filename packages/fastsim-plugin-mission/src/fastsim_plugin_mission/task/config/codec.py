"""Full canonical Task codecs shared by JSON and YAML."""

from __future__ import annotations

from collections.abc import Mapping
from pathlib import Path

import yaml

from fastsim_plugin_mission.task.actions.definitions import (
    authored_motion_slots,
    compile_motion_slots,
    validate_action,
)
from fastsim_plugin_mission.task.actions.special import decode_special, encode_special
from fastsim_plugin_mission.task.config._validation import (
    as_enum,
    as_mapping,
    as_non_empty_string,
    as_sequence,
    child_path,
)
from fastsim_plugin_mission.task.config.document import (
    SerializationFormat,
    dump_document,
    load_document,
    parse_document,
    validate_task_envelope,
)
from fastsim_plugin_mission.task.config.enums import ActionType
from fastsim_plugin_mission.task.config.models import ActionConfig, TaskConfig
from fastsim_plugin_mission.task.config.policy import TaskPolicy, policy_from_dict, policy_to_dict
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions.codec import decode_motion_slot, encode_motion_slot
from fastsim_plugin_mission.task.motions.models import MotionConfig
from fastsim_plugin_mission.task.result import Err, Ok, Result


def _task_from_dict(value: object) -> TaskConfig:
    root = validate_task_envelope(value)
    raw_actions = as_sequence(root["actions"], "$.actions")
    actions: list[ActionConfig] = []
    for action_index, raw_action in enumerate(raw_actions):
        action_path = child_path("$.actions", action_index)
        action = raw_action
        assert isinstance(action, Mapping)
        action_type = as_enum(
            action["type"], ActionType, child_path(action_path, "type")
        )
        motions_path = child_path(action_path, "motions")
        raw_slots = as_mapping(action["motions"], motions_path)
        decoded_slots: dict[str, MotionConfig | None] = {}
        for slot_name, raw_motion in raw_slots.items():
            as_non_empty_string(slot_name, motions_path)
            if raw_motion is None:
                decoded_slots[slot_name] = None
            else:
                decoded_slots[slot_name] = decode_motion_slot(
                    slot_name,
                    {"robot": action["robot"], **as_mapping(raw_motion, child_path(motions_path, slot_name))},
                    child_path(motions_path, slot_name),
                )
        motions = compile_motion_slots(action_type, decoded_slots, path=motions_path)
        special = None
        if "special" in action:
            special = decode_special(action["special"], child_path(action_path, "special"))
        try:
            action_config = ActionConfig(
                name=as_non_empty_string(
                    action["name"], child_path(action_path, "name")
                ),
                type=action_type,
                robot=as_non_empty_string(
                    action["robot"], child_path(action_path, "robot")
                ),
                motion_list=motions,
                special=special,
            )
        except (TypeError, ValueError) as error:
            raise ConfigurationError(action_path, str(error)) from error
        validate_action(action_config, path=action_path)
        actions.append(action_config)

    policy = policy_from_dict(root["policy"]) if "policy" in root else TaskPolicy()
    try:
        return TaskConfig(
            format_version=1,
            name=as_non_empty_string(root["name"], "$.name"),
            actions=tuple(actions),
            policy=policy,
        )
    except (TypeError, ValueError) as error:
        raise ConfigurationError("$", str(error)) from error


def _task_to_dict(task: TaskConfig) -> dict[str, object]:
    actions: list[dict[str, object]] = []
    for action_index, action in enumerate(task.actions):
        action_path = child_path("$.actions", action_index)
        motions: dict[str, object] = {}
        for slot_name, motion in authored_motion_slots(action, path=action_path):
            motions[slot_name] = (
                None if motion is None else encode_motion_slot(motion)
            )
        encoded: dict[str, object] = {
            "name": action.name,
            "type": action.type.value,
            "robot": action.robot,
            "motions": motions,
        }
        if action.special is not None:
            encoded["special"] = encode_special(action.special)
        actions.append(encoded)
    return {
        "format_version": task.format_version,
        "name": task.name,
        "actions": actions,
        "policy": policy_to_dict(task.policy),
    }


def task_from_dict(value: object) -> Result[TaskConfig, ConfigurationError]:
    """Decode an already parsed Task document without hiding failures."""

    try:
        return Ok(_task_from_dict(value))
    except ConfigurationError as error:
        return Err(error)


def task_to_dict(
    task: TaskConfig,
) -> Result[dict[str, object], ConfigurationError]:
    """Encode a Task into its canonical mapping."""

    try:
        return Ok(_task_to_dict(task))
    except ConfigurationError as error:
        return Err(error)


def loads_task(
    text: str,
    format: SerializationFormat | str,
) -> Result[TaskConfig, ConfigurationError]:
    try:
        return Ok(_task_from_dict(parse_document(text, format)))
    except (ConfigurationError, ValueError) as error:
        if isinstance(error, ConfigurationError):
            return Err(error)
        return Err(ConfigurationError("$", str(error)))


def load_task(path: str | Path) -> Result[TaskConfig, ConfigurationError]:
    try:
        return Ok(_task_from_dict(load_document(path)))
    except (ConfigurationError, OSError, UnicodeError, ValueError) as error:
        if isinstance(error, ConfigurationError):
            return Err(error)
        return Err(ConfigurationError("$", str(error)))


def dumps_task(
    task: TaskConfig,
    format: SerializationFormat | str,
) -> Result[str, ConfigurationError]:
    encoded = task_to_dict(task)
    match encoded:
        case Err(error):
            return Err(error)
        case Ok(value):
            try:
                return Ok(dump_document(value, format))
            except (TypeError, ValueError, yaml.YAMLError) as error:
                return Err(ConfigurationError("$", str(error)))


class TaskCodec:
    """Namespaced form of the canonical codec functions."""

    decode = staticmethod(task_from_dict)
    encode = staticmethod(task_to_dict)
    loads = staticmethod(loads_task)
    load = staticmethod(load_task)
    dumps = staticmethod(dumps_task)
