from __future__ import annotations

from copy import deepcopy
from dataclasses import replace

import pytest

from fastsim_plugin_mission.task import Err, Ok
from fastsim_plugin_mission.task.config import admit_task, task_from_dict, task_to_dict
from fastsim_plugin_mission.task.effects import (
    ConfiguredFluidEffect,
    FluidEffectRenderer,
    VisualFillEffect,
)
from fastsim_plugin_mission.task.motions import FluidMotion, MotionKind


def _pose_motion() -> dict[str, object]:
    return {"robot": "robot",
        "kind": "pose",
        "ee": "left_arm",
        "solver_profile": "left_curobo",
        "target": {
            "name": "world_to_ee",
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
            "trans": [],
        },
    }


def _configured_fluid_motion() -> dict[str, object]:
    return {"robot": "robot",
        "kind": "fluid",
        "verification": "visual_only",
        "renderer": "particle_emitter",
        "fluid": "water",
        "emitter": "fill_cup",
    }


def _overlay_fluid_motion() -> dict[str, object]:
    return {"robot": "robot",
        "kind": "fluid",
        "verification": "visual_only",
        "renderer": "visualization_overlay",
        "source": {
            "kind": "entity",
            "entity": "faucet",
            "position_m": [0.0, 0.0, -0.02],
            "direction": [0.0, 0.0, -1.0],
            "inherit_velocity": False,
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
                    "dispense": _configured_fluid_motion(),
                    "retreat": None,
                },
            }
        ],
    }


def test_visual_fill_round_trips_through_the_canonical_task_codec() -> None:
    decoded = task_from_dict(_fill_document())
    assert isinstance(decoded, Ok)
    action = decoded.value.actions[0]
    assert action.special is None
    dispense = action.motion_list[1]
    assert isinstance(dispense, FluidMotion)
    assert dispense.name == "dispense"
    assert not hasattr(dispense, "arm")
    assert isinstance(dispense.effect, ConfiguredFluidEffect)
    assert dispense.effect.renderer.value == "particle_emitter"
    assert dispense.effect.fluid_id == "fluids.water"
    assert dispense.effect.emitter_id == "fill_cup"

    encoded = task_to_dict(decoded.value)
    assert isinstance(encoded, Ok)
    encoded_action = encoded.value["actions"][0]
    assert list(encoded_action["motions"]) == ["pre_fill", "fill", "dispense", "retreat"]
    assert "special" not in encoded_action
    encoded_dispense = encoded_action["motions"]["dispense"]
    assert encoded_dispense["kind"] == "fluid"
    assert "arm" not in encoded_dispense
    assert encoded_dispense["fluid"] == "fluids.water"
    assert encoded_dispense["emitter"] == "fill_cup"
    assert encoded_dispense["renderer"] == "particle_emitter"
    assert "receiver" not in encoded_dispense
    assert task_from_dict(encoded.value) == decoded


@pytest.mark.parametrize("renderer", [None, "automatic", "fluid.emitters"])
def test_fill_renderer_is_explicit_and_closed(renderer: str | None) -> None:
    document = _fill_document()
    dispense = document["actions"][0]["motions"]["dispense"]
    if renderer is None:
        del dispense["renderer"]
    else:
        dispense["renderer"] = renderer

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "renderer" in str(invalid.error)


def test_visualization_overlay_round_trips_without_a_particle_budget() -> None:
    document = _fill_document()
    dispense = _overlay_fluid_motion()
    dispense["source"]["inherit_velocity"] = False
    document["actions"][0]["motions"]["dispense"] = dispense

    decoded = task_from_dict(document)

    assert isinstance(decoded, Ok)
    motion = decoded.value.actions[0].motion_list[1]
    assert isinstance(motion, FluidMotion)
    effect = motion.effect
    assert isinstance(effect, VisualFillEffect)
    assert effect.renderer.value == "visualization_overlay"
    assert effect.fluid_label == "water"
    encoded = task_to_dict(decoded.value)
    assert isinstance(encoded, Ok)
    assert encoded.value["actions"][0]["motions"]["dispense"]["renderer"] == "visualization_overlay"


def test_visualization_overlay_rejects_particle_count_budget() -> None:
    document = _fill_document()
    dispense = _overlay_fluid_motion()
    dispense["source"]["inherit_velocity"] = False
    del dispense["volume_ml"]
    dispense["particle_count"] = 20
    document["actions"][0]["motions"]["dispense"] = dispense

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "does not admit particle_count" in str(invalid.error)


def test_visualization_overlay_rejects_source_velocity_inheritance() -> None:
    document = _fill_document()
    dispense = _overlay_fluid_motion()
    dispense["source"]["inherit_velocity"] = True
    document["actions"][0]["motions"]["dispense"] = dispense

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "cannot inherit source velocity" in str(invalid.error)


@pytest.mark.parametrize(
    ("field", "value"),
    [
        ("arm", "left_arm"),
        ("solver_profile", "left_curobo"),
        ("attachment", {"operation": "attach", "object": "cup"}),
        ("effect", _configured_fluid_motion()),
    ],
)
def test_fluid_motion_rejects_wrapped_or_kinematic_fields(field: str, value: object) -> None:
    document = _fill_document()
    document["actions"][0]["motions"]["dispense"][field] = value

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert field in str(invalid.error)


def test_fluid_motion_model_rejects_dynamic_particle_fields() -> None:
    document = _fill_document()
    document["actions"][0]["motions"]["dispense"] = _overlay_fluid_motion()
    decoded = task_from_dict(document)
    assert isinstance(decoded, Ok)
    motion = decoded.value.actions[0].motion_list[1]
    assert isinstance(motion, FluidMotion)
    assert isinstance(motion.effect, VisualFillEffect)

    with pytest.raises(ValueError, match="inline fields require renderer='visualization_overlay'"):
        FluidMotion(
            name="dispense",
            kind=MotionKind.FLUID,
            effect=replace(
                motion.effect,
                renderer=FluidEffectRenderer.PARTICLE_EMITTER,
            ), robot="robot"
        )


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
        "dispense",
        "retreat",
    ]


def test_fill_without_dispense_is_rejected_during_canonical_decode() -> None:
    document = _fill_document()
    del document["actions"][0]["motions"]["dispense"]

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert invalid.error.path == "$.actions[0].motions"
    assert "missing Motion slot 'dispense'" in invalid.error.detail


def test_pose_bindings_do_not_satisfy_the_fluid_motion_requirement() -> None:
    document = _fill_document()
    motions = document["actions"][0]["motions"]
    motions["pre_fill"] = _pose_motion()
    del motions["dispense"]
    document["actions"][0]["special"] = {"pose_bindings": [{"motions": ["pre_fill", "fill"]}]}

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert invalid.error.path == "$.actions[0].motions"
    assert "missing Motion slot 'dispense'" in invalid.error.detail


def test_non_fill_action_cannot_smuggle_a_fluid_motion() -> None:
    document = _fill_document()
    action = document["actions"][0]
    action["type"] = "move"
    action["motions"] = {
        "move": _pose_motion(),
        "dispense": _configured_fluid_motion(),
    }

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert invalid.error.path == "$.actions[0].motions"
    assert "unknown Motion slot" in invalid.error.detail


def test_special_rejects_the_removed_liquid_field() -> None:
    document = _fill_document()
    document["actions"][0]["motions"]["pre_fill"] = _pose_motion()
    document["actions"][0]["special"] = {
        "pose_bindings": [{"motions": ["pre_fill", "fill"]}],
        "liquid": _configured_fluid_motion(),
    }

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert invalid.error.path == "$.actions[0].special"
    assert "liquid" in str(invalid.error)


def test_empty_special_is_rejected() -> None:
    document = _fill_document()
    document["actions"][0]["special"] = {}

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "pose_bindings" in str(invalid.error)


@pytest.mark.parametrize("remove_field", [None, "volume_ml"])
def test_fill_requires_exactly_one_completion_budget(
    remove_field: str | None,
) -> None:
    document = _fill_document()
    dispense = _overlay_fluid_motion()
    document["actions"][0]["motions"]["dispense"] = dispense
    if remove_field is None:
        dispense["duration_s"] = 1.0
    else:
        del dispense[remove_field]

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "exactly one of volume_ml, duration_s, or particle_count" in str(invalid.error)


def test_fill_accepts_the_closed_numeric_upper_boundaries() -> None:
    document = _fill_document()
    dispense = _overlay_fluid_motion()
    document["actions"][0]["motions"]["dispense"] = dispense
    dispense.update(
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


def test_particle_emitter_rejects_legacy_inline_physical_parameters() -> None:
    document = _fill_document()
    dispense = document["actions"][0]["motions"]["dispense"]
    dispense["source"] = {"kind": "world"}
    dispense["rate_ml_s"] = 40.0
    dispense["volume_ml"] = 20.0

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "source" in str(invalid.error)


def test_particle_emitter_requires_a_declared_emitter_reference() -> None:
    document = _fill_document()
    del document["actions"][0]["motions"]["dispense"]["emitter"]

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "emitter" in str(invalid.error)


def test_fluid_motion_rejects_the_removed_receiver_field() -> None:
    document = _fill_document()
    document["actions"][0]["motions"]["dispense"]["receiver"] = "cup"

    invalid = task_from_dict(document)

    assert isinstance(invalid, Err)
    assert "receiver" in str(invalid.error)


def test_fluid_motion_does_not_create_a_pose_binding_at_admission() -> None:
    decoded = task_from_dict(deepcopy(_fill_document()))
    assert isinstance(decoded, Ok)

    admitted = admit_task(decoded.value)

    assert isinstance(admitted, Ok)
    assert admitted.value.pose_bindings == ()
    assert [(item.action_name, item.motion_name) for item in admitted.value.pose_sets] == [("fill_cup", "fill")]
