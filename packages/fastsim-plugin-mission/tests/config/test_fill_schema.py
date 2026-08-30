from __future__ import annotations

from copy import deepcopy

import pytest

from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.config import admit_task, task_from_dict, task_to_dict


def _pose_motion() -> dict[str, object]:
    return {
        "kind": "pose",
        "arm": "left_arm",
        "solver_profile": "left_curobo",
        "pose": {
            "source": "inline",
            "frame": "world",
            "data": [
                {
                    "name": "candidate",
                    "position": [0.0, 0.0, 0.5],
                    "quaternion": [1.0, 0.0, 0.0, 0.0],
                }
            ],
        },
    }


def _liquid() -> dict[str, object]:
    return {
        "verification": "visual_only",
        "renderer": "particle_emitter",
        "receiver": "cup",
        "source": {
            "kind": "entity",
            "entity": "faucet",
            "position_m": [0.0, 0.0, -0.02],
            "direction": [0.0, 0.0, -1.0],
        },
        "fluid": "water",
        "rate_ml_s": 40.0,
        "volume_ml": 20.0,
    }


def _fill_document() -> dict[str, object]:
    return {
        "format_version": 1,
        "name": "visual_fill",
        "actions": [
            {
                "name": "fill_cup",
                "type": "fill",
                "robot": "robot",
                "motions": {
                    "pre_fill": None,
                    "fill": _pose_motion(),
                    "retreat": None,
                },
                "special": {"liquid": _liquid()},
            }
        ],
    }


def test_visual_fill_round_trips_through_the_canonical_task_codec() -> None:
    decoded = task_from_dict(_fill_document())
    assert isinstance(decoded, Ok)
    action = decoded.value.actions[0]
    assert action.special is not None
    assert action.special.pose_bindings == ()
    assert action.special.liquid is not None
    assert action.special.liquid.renderer.value == "particle_emitter"
    assert action.special.liquid.fluid_id == "fluids.water"

    encoded = task_to_dict(decoded.value)
    assert isinstance(encoded, Ok)
    encoded_action = encoded.value["actions"][0]
    assert list(encoded_action["motions"]) == ["pre_fill", "fill", "retreat"]
    assert list(encoded_action["special"]) == ["liquid"]
    assert encoded_action["special"]["liquid"]["fluid"] == "fluids.water"
    assert encoded_action["special"]["liquid"]["renderer"] == "particle_emitter"
    assert task_from_dict(encoded.value) == decoded


@pytest.mark.parametrize("renderer", [None, "automatic", "fluid.emitters"])
def test_fill_renderer_is_explicit_and_closed(renderer: str | None) -> None:
    document = _fill_document()
    liquid = document["actions"][0]["special"]["liquid"]
    if renderer is None:
        del liquid["renderer"]
    else:
        liquid["renderer"] = renderer

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "renderer" in str(invalid.error)


def test_visualization_overlay_round_trips_without_a_particle_budget() -> None:
    document = _fill_document()
    liquid = document["actions"][0]["special"]["liquid"]
    liquid["renderer"] = "visualization_overlay"
    liquid["source"]["inherit_velocity"] = False

    decoded = task_from_dict(document)

    assert isinstance(decoded, Ok)
    effect = decoded.value.actions[0].special.liquid
    assert effect is not None
    assert effect.renderer.value == "visualization_overlay"
    assert effect.fluid_label == "water"
    encoded = task_to_dict(decoded.value)
    assert isinstance(encoded, Ok)
    assert encoded.value["actions"][0]["special"]["liquid"]["renderer"] == "visualization_overlay"


def test_visualization_overlay_rejects_particle_count_budget() -> None:
    document = _fill_document()
    liquid = document["actions"][0]["special"]["liquid"]
    liquid["renderer"] = "visualization_overlay"
    liquid["source"]["inherit_velocity"] = False
    del liquid["volume_ml"]
    liquid["particle_count"] = 20

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "does not admit particle_count" in str(invalid.error)


def test_visualization_overlay_rejects_source_velocity_inheritance() -> None:
    document = _fill_document()
    liquid = document["actions"][0]["special"]["liquid"]
    liquid["renderer"] = "visualization_overlay"
    liquid["source"]["inherit_velocity"] = True

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "cannot inherit source velocity" in str(invalid.error)


def test_fill_recipe_accepts_both_optional_pose_segments() -> None:
    document = _fill_document()
    motions = document["actions"][0]["motions"]
    motions["pre_fill"] = _pose_motion()
    motions["retreat"] = _pose_motion()

    decoded = task_from_dict(document)

    assert isinstance(decoded, Ok)
    assert [motion.name for motion in decoded.value.actions[0].motion_list] == [
        "pre_fill",
        "fill",
        "retreat",
    ]


def test_fill_without_liquid_is_rejected_during_canonical_decode() -> None:
    document = _fill_document()
    del document["actions"][0]["special"]

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert invalid.error.path == "$.actions[0].special.liquid"
    assert "fill requires exactly one" in invalid.error.detail


def test_pose_bindings_do_not_satisfy_the_fill_effect_requirement() -> None:
    document = _fill_document()
    motions = document["actions"][0]["motions"]
    motions["pre_fill"] = _pose_motion()
    document["actions"][0]["special"] = {"pose_bindings": [{"motions": ["pre_fill", "fill"]}]}

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert invalid.error.path == "$.actions[0].special.liquid"


def test_non_fill_action_cannot_smuggle_a_liquid_effect() -> None:
    document = _fill_document()
    action = document["actions"][0]
    action["type"] = "move"
    action["motions"] = {"move": _pose_motion()}

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert invalid.error.path == "$.actions[0].special.liquid"
    assert "only valid for fill" in invalid.error.detail


@pytest.mark.parametrize(
    ("target", "field"),
    [("special", "future_effect"), ("liquid", "measured_volume_ml")],
)
def test_fill_special_and_liquid_schemas_reject_unknown_fields(
    target: str,
    field: str,
) -> None:
    document = _fill_document()
    special = document["actions"][0]["special"]
    if target == "special":
        special[field] = True
    else:
        special["liquid"][field] = 1.0

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert field in str(invalid.error)


def test_empty_special_is_rejected() -> None:
    document = _fill_document()
    document["actions"][0]["special"] = {}

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "must contain pose_bindings, liquid, or both" in str(invalid.error)


@pytest.mark.parametrize("remove_field", [None, "volume_ml"])
def test_fill_requires_exactly_one_completion_budget(
    remove_field: str | None,
) -> None:
    document = _fill_document()
    liquid = document["actions"][0]["special"]["liquid"]
    if remove_field is None:
        liquid["duration_s"] = 1.0
    else:
        del liquid[remove_field]

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "exactly one of volume_ml, duration_s, or particle_count" in str(invalid.error)


def test_fill_accepts_the_closed_numeric_upper_boundaries() -> None:
    document = _fill_document()
    liquid = document["actions"][0]["special"]["liquid"]
    liquid.update(
        {
            "rate_ml_s": 100_000.0,
            "volume_ml": 1_000_000.0,
            "speed_m_s": 100.0,
            "spread_radius_m": 10.0,
            "spray_half_angle_deg": 90.0,
            "seed": 2**63 - 1,
        }
    )

    assert isinstance(task_from_dict(document), Ok)


def test_liquid_only_special_does_not_create_a_pose_binding_at_admission() -> None:
    decoded = task_from_dict(deepcopy(_fill_document()))
    assert isinstance(decoded, Ok)

    admitted = admit_task(decoded.value)

    assert isinstance(admitted, Ok)
    assert admitted.value.pose_bindings == ()
    assert [(item.action_name, item.motion_name) for item in admitted.value.pose_sets] == [("fill_cup", "fill")]
