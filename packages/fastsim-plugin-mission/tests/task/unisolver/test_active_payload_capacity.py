"""Inactive placeholders never consume or truncate active payload capacities."""

from copy import deepcopy

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import (
    _active_payload_capacities,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


def robot():
    return {"robot_cfg": {"kinematics": {
        "extra_links": {"attached_object_" + name: {"parent_link_name": name}
                        for name in ("left", "right", "return")},
        "extra_collision_spheres": {"attached_object_left": 2688,
                                    "attached_object_right": 22528,
                                    "attached_object_return": 22528},
        "collision_spheres": {"base": [{"center": [0., 0., 0.], "radius": .1}]},
        "self_collision_ignore": {"base": ["finger"]},
    }}}


@pytest.mark.parametrize("anchors,capacities", [
    ((), [1, 1, 1]),
    (("left",), [2688, 1, 1]),
    (("right",), [1, 22528, 1]),
    (("left", "right"), [2688, 22528, 1]),
    (("left", "return"), [2688, 1, 22528]),
    (("left", "left"), [2688, 1, 1]),
])
def test_only_unoccupied_reservations_are_compacted(anchors, capacities):
    authored = robot()
    original = deepcopy(authored)
    active = _active_payload_capacities(authored, anchors)
    assert authored == original
    assert list(active["robot_cfg"]["kinematics"]["extra_collision_spheres"].values()) == capacities
    active["robot_cfg"]["kinematics"].pop("extra_collision_spheres")
    original["robot_cfg"]["kinematics"].pop("extra_collision_spheres")
    assert active == original  # Includes all geometry, contact pairs and anchors.


@pytest.mark.parametrize("anchors", [("unknown",),
                                    ("right", "return"), ("left", "right", "return")])
def test_undeclared_duplicate_or_overflowing_active_anchors_reject(anchors):
    with pytest.raises(ConfigurationError):
        _active_payload_capacities(robot(), anchors)


@pytest.mark.parametrize("value", [1, "true", None])
def test_option_requires_an_explicit_boolean(value):
    with pytest.raises(TypeError, match="must be a bool"):
        CuroboConfig(robot_config={}, attached_object_active_capacity_only=value)


def test_default_preserves_existing_allocation_policy():
    assert CuroboConfig(robot_config={}).attached_object_active_capacity_only is False


@pytest.mark.parametrize("value", [1, "false", None])
def test_repeat_warmup_requires_an_explicit_boolean(value):
    with pytest.raises(TypeError, match="warmup_on_model_rebuild must be a bool"):
        CuroboConfig(robot_config={}, warmup_on_model_rebuild=value)


def test_repeat_warmup_preserves_existing_positional_constructor():
    config = CuroboConfig({}, "cpu", 1 / 30, .01, False, False, True, True, 17)
    assert config.seed == 17 and config.warmup_on_model_rebuild is True
    assert config.warmup_on_first_capture is False


def test_readback_checks_effective_placeholder_without_accepting_truncated_active_geometry():
    from types import SimpleNamespace

    from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend

    backend = CuroboBackend.__new__(CuroboBackend)
    backend.robot_config = robot()
    backend.config = SimpleNamespace(attached_object_active_capacity_only=True)
    backend._fixed_model = True
    backend._arm_planning_context = SimpleNamespace(
        attachments=SimpleNamespace(attachments=(SimpleNamespace(robot_link="right"),)),
    )
    counts = {"attached_object_left": 1, "attached_object_right": 22528, "attached_object_return": 1}
    params = SimpleNamespace(get_number_of_spheres=counts.__getitem__,
                             get_link_spheres=lambda slot: [[0., 0., 0., -100.]] * counts[slot])
    assert backend._attachment_native_capacity(params, "attached_object_left") == 1
    assert backend._attachment_native_capacity(params, "attached_object_right") == 22528
    counts["attached_object_right"] = 1
    with pytest.raises(ConfigurationError, match="capacity"):
        backend._attachment_native_capacity(params, "attached_object_right")


def test_missing_reservation_rejects_before_native_construction():
    source = robot()
    del source["robot_cfg"]["kinematics"]["extra_collision_spheres"]["attached_object_left"]
    with pytest.raises(ConfigurationError, match="positive declared capacities"):
        _active_payload_capacities(source, ("left",))


@pytest.mark.parametrize("defer", [False, True])
def test_prepare_keeps_requested_warmup_pending_until_capture(monkeypatch, defer):
    from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend
    from fastsim_plugin_mission.task.unisolver.core import MotionConfiguration

    source = {"robot_cfg": {"kinematics": {
        "cspace": {"joint_names": ["joint"]}, "tool_frames": ["tool"],
    }}}
    backend = CuroboBackend.from_model(CuroboConfig(
        robot_config=source, device="cpu", warmup_on_first_capture=defer,
    ))
    calls = []

    def initialize(*args):
        assert backend._prepare_requested
        calls.append(backend._motion_configuration)
        backend._motion = object()

    monkeypatch.setattr(backend, "_ensure_motion", initialize)
    if defer:
        backend._fixed_limit_defaults = {"ready": True}
    backend.prepare()
    assert len(calls) == (0 if defer else 1)
    if defer:
        backend._motion_configuration = MotionConfiguration()
        backend.prepare()
        assert not calls  # The actual solve, not prepare(), creates and warms it.


def test_structural_profiles_cannot_defer_captured_warmup():
    from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend

    backend = CuroboBackend(CuroboConfig(
        robot_config={"robot_cfg": {"kinematics": {}}},
        warmup_on_first_capture=True,
    ))
    with pytest.raises(ConfigurationError, match="fixed-model"):
        backend.prepare()
