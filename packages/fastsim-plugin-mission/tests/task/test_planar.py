from __future__ import annotations

import math
from dataclasses import FrozenInstanceError
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.planar import (
    PlanarMapping,
    lift_yaw_path,
    principal_yaw,
    validate_unwound_yaw_path,
)
from fastsim_plugin_mission.task.unisolver import FrameId, JointState, JointTrajectory


@pytest.mark.parametrize("yaw", [-3.5799241065979004, -math.pi, -2.0, 0.0, 2.0, 7 * math.pi])
def test_rebased_capture_origin_has_canonical_positive_zero(yaw):
    names = ("x", "y", "yaw", "arm")
    state = JointState("robot", FrameId("world"), names,
                       (0.5815926790237427, 0.07951616495847702, yaw, -1e-18), revision=1)
    rebased, anchor = MissionPlugin._rebase_arm_joint_state(state, names[:3])
    assert anchor == state.position[:3]
    # Captured holds use positive zero. The same origin must retain that exact
    # representation when later motion-limit configuration refreshes identity.
    assert tuple(value.hex() for value in rebased.position[:3]) == (0.0.hex(),) * 3
    assert rebased.position[3:] == state.position[3:]


@pytest.mark.parametrize("yaw", [0.0, math.pi / 2, -math.pi, 7 * math.pi, 1e-18])
def test_mapping_preserves_pose_and_derivative_roundtrips(yaw):
    mapping = PlanarMapping((2.0, -3.0, yaw))
    row = (0.7, -0.2, 0.4, 1.2, -0.5)
    assert mapping.to_local(mapping.to_parent(row)) == pytest.approx(row)
    assert mapping.derivative_to_local(mapping.derivative_to_parent(row)) == pytest.approx(row)
    assert mapping.to_parent(row)[3:] == row[3:]
    # The fixed-anchor derivative equals the finite difference of mapped positions.
    h = 1e-5
    next_row = tuple(x + h * v for x, v in zip(row, row, strict=True))
    derivative = tuple((b - a) / h for a, b in zip(mapping.to_parent(row), mapping.to_parent(next_row), strict=True))
    assert derivative == pytest.approx(mapping.derivative_to_parent(row), abs=1e-9)


def test_mapping_uses_parent_rotation_and_owns_immutable_anchor():
    anchor = [1.0, 2.0, math.pi / 2]
    mapping = PlanarMapping(anchor)
    anchor[0] = 99.0
    assert mapping.to_parent((0.5, -0.25, 0.2)) == pytest.approx((1.25, 2.5, math.pi / 2 + 0.2))
    with pytest.raises(FrozenInstanceError):
        mapping.anchor = (0.0, 0.0, 0.0)


@pytest.mark.parametrize("row", [(0.0, 0.0), (math.nan, 0.0, 0.0), (0.0, math.inf, 0.0), (False, 0.0, 0.0)])
def test_invalid_mapping_rows_are_rejected(row):
    with pytest.raises(ValueError):
        PlanarMapping(row)
    with pytest.raises(ValueError):
        PlanarMapping((0.0, 0.0, 0.0)).to_parent(row)


def test_nonrepresentable_mapping_is_rejected():
    with pytest.raises(ValueError):
        PlanarMapping((1e308, 0.0, 0.0)).to_parent((1e308, 0.0, 0.0))


def test_navigation_lifts_wraps_and_preserves_small_and_half_turns():
    assert lift_yaw_path(3.0, (-3.0, -2.9)) == pytest.approx((2 * math.pi - 3, 2 * math.pi - 2.9))
    assert principal_yaw(1e-18) == 1e-18
    assert principal_yaw(math.pi) == math.pi
    assert principal_yaw(-math.pi) == -math.pi
    assert lift_yaw_path(0.0, ()) == ()


@pytest.mark.parametrize("sign", [-1, 1])
def test_curobo_rejects_out_and_back_full_turn_at_production_boundary(sign):
    names = ("x", "y", "yaw", "arm")
    frame = FrameId("world")
    yaws = tuple(sign * i * math.pi / 4 for i in (*range(9), *range(7, -1, -1)))
    trajectory = JointTrajectory(frame, names, tuple((0.0, 0.0, yaw, 0.0) for yaw in yaws), dt=1.0)
    with pytest.raises(PluginContractError, match="periodic branch or complete turn"):
        MissionPlugin._validate_profiled_arm_trajectory(
            trajectory,
            target=SimpleNamespace(joint_ids=names, position_units=("m", "m", "rad", "rad")),
            start=JointState("robot", frame, names, (0.0,) * 4, revision=1),
            goal=None,
            solver_profile="test",
            planned_carrier_joint_ids=names[:3],
            tolerance=1e-5,
        )


@pytest.mark.parametrize("yaws", [(0.0, math.pi, 0.0), (2.0, 2.0 - math.pi, 2.0), (0.0,)])
def test_unwound_policy_accepts_half_turn_boundary(yaws):
    validate_unwound_yaw_path(yaws, tolerance=1e-5)


@pytest.mark.parametrize("yaws", [(), (math.nan,), (0.0, math.pi + 2e-5, 0.0), (0.0, 3.0, -3.0, 0.0)])
def test_unwound_policy_rejects_invalid_or_crossing_paths(yaws):
    with pytest.raises(ValueError):
        validate_unwound_yaw_path(yaws, tolerance=1e-5)
