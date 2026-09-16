import json

import pytest

from fastsim_plugin_mission.task.config import (
    ActionType,
    SerializationFormat,
    TaskPolicy,
    dump_document,
    parse_document,
    policy_from_dict,
    validate_task_envelope,
)
from fastsim_plugin_mission.task.errors import ConfigurationError

ACTION_VALUES = {
    "move",
    "navigate",
    "move_to_joint_state",
    "restore_joint_state",
    "retreat",
    "grasp",
    "release",
    "safe_release",
    "acquire",
    "pick",
    "place",
    "insert",
    "pull",
    "push",
    "click",
    "twist",
    "pour",
    "fill",
    "pull_revolute",
    "push_revolute",
    "pull_and_push_revolute",
    "pick_and_place",
    "physical_attachment",
    "curobo_attachment",
    "revolute",
    "custom",
}


def minimal_document() -> dict[str, object]:
    return {
        "format_version": 1,
        "name": "task",
        "actions": [
            {
                "name": "move_once",
                "type": "move",
                "robot": "robot",
                "motions": {"move": {"ee": "ee", "robot": "robot", "kind": "pose"}},
            }
        ],
    }


def test_action_type_is_closed_and_complete() -> None:
    assert {item.value for item in ActionType} == ACTION_VALUES
    assert len(ActionType) == 26


@pytest.mark.parametrize("format", [SerializationFormat.JSON, SerializationFormat.YAML])
def test_json_and_yaml_share_one_envelope_validator(format: SerializationFormat) -> None:
    document = minimal_document()
    encoded = dump_document(document, format)
    decoded = parse_document(encoded, format)
    assert validate_task_envelope(decoded)["name"] == "task"


def test_json_round_trip_is_parseable() -> None:
    encoded = dump_document(minimal_document(), "json")
    assert json.loads(encoded)["format_version"] == 1


@pytest.mark.parametrize(
    ("mutate", "message"),
    [
        (lambda value: value.update({"format_version": 2}), "only format_version 1"),
        (lambda value: value.update({"goal_config": {}}), "unknown field"),
        (
            lambda value: value["actions"][0].update({"header": {}}),
            "unknown field",
        ),
        (
            lambda value: value["actions"].append(dict(value["actions"][0])),
            "duplicate Action name",
        ),
    ],
)
def test_envelope_rejects_invalid_or_legacy_shape(mutate, message: str) -> None:
    value = minimal_document()
    mutate(value)
    with pytest.raises(ConfigurationError, match=message):
        validate_task_envelope(value)


def test_mapping_field_order_is_not_semantic() -> None:
    action = minimal_document()["actions"][0]
    reordered = {"type": action["type"], "name": action["name"], **dict(action)}
    value = minimal_document()
    value["actions"] = [reordered]
    assert validate_task_envelope(value)["actions"] == [reordered]


def test_task_policy_defaults_to_snapshot_and_one_attempt() -> None:
    assert policy_from_dict({}) == TaskPolicy()


def test_retry_requires_snapshots() -> None:
    with pytest.raises(ConfigurationError, match=r"snapshot\.enabled must be true"):
        policy_from_dict(
            {
                "retry": {"max_attempts": 2},
                "snapshot": {"enabled": False},
            }
        )


def test_policy_rejects_unknown_fields_and_bool_as_integer() -> None:
    with pytest.raises(ConfigurationError, match="unknown field"):
        policy_from_dict({"retry": {"times": 2}})
    with pytest.raises(ConfigurationError, match="expected an integer"):
        policy_from_dict({"retry": {"max_attempts": True}})
