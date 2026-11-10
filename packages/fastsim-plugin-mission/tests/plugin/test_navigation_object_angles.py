"""Actual navigation-world logical witnesses use the SDK's explicit object policy."""
import math

import pytest

from fastsim_plugin_mission.navigation_world import (
    NavigationWorldError,
    NavigationWorldErrorCode,
    NavigationWorldRevalidationCode,
)
from tests.plugin.test_navigation_logical_payloads import (
    _OBJECT,
    _build,
    _capture,
    _fresh,
    _revalidate,
    _selector,
)


@pytest.mark.parametrize("degrees,accepted", [(0.4, True), (0.6, False)])
def test_explicit_object_angle_policy_controls_navigation_world(degrees, accepted):
    planned = _capture()
    planned.object_angular_tolerances = ((_OBJECT, math.radians(.5)),)
    selector = _selector()
    builder, world = _build(planned, (selector,))
    half = math.radians(degrees) / 2
    fresh = _capture(quaternion=(0, 0, math.sin(half), math.cos(half)))
    fresh.object_angular_tolerances = planned.object_angular_tolerances
    outcome = _revalidate(builder, world, planned, _fresh(fresh), (selector,))
    assert outcome.is_current is accepted
    if not accepted:
        assert outcome.rejected and outcome.code is NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED


def test_angle_policy_preserves_one_mm_euclidean_translation():
    planned = _capture()
    planned.object_angular_tolerances = ((_OBJECT, math.radians(.5)),)
    selector = _selector()
    builder, world = _build(planned, (selector,))
    fresh = _capture(object_xyz=(1.0008, .0008, 1.5))
    fresh.object_angular_tolerances = planned.object_angular_tolerances
    outcome = _revalidate(builder, world, planned, _fresh(fresh), (selector,))
    assert outcome.rejected and outcome.code is NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED


def test_another_objects_policy_cannot_relax_the_payload():
    planned = _capture()
    planned.object_angular_tolerances = (("objects.wall", math.radians(.5)),)
    selector = _selector()
    builder, world = _build(planned, (selector,))
    fresh = _capture(quaternion=(0, 0, math.sin(.002), math.cos(.002)))
    fresh.object_angular_tolerances = planned.object_angular_tolerances
    outcome = _revalidate(builder, world, planned, _fresh(fresh), (selector,))
    assert outcome.rejected and outcome.code is NavigationWorldRevalidationCode.ROBOT_GEOMETRY_CHANGED


def test_policy_change_between_captures_is_rejected():
    planned = _capture()
    planned.object_angular_tolerances = ((_OBJECT, math.radians(.5)),)
    selector = _selector()
    builder, world = _build(planned, (selector,))
    fresh = _capture()
    fresh.object_angular_tolerances = ((_OBJECT, math.radians(.6)),)
    outcome = _revalidate(builder, world, planned, _fresh(fresh), (selector,))
    assert outcome.rejected and outcome.code is NavigationWorldRevalidationCode.SOURCE_MISMATCH


@pytest.mark.parametrize("quaternion,accepted", [((0, 0, 0, 1), True), ((0, 0, 0, -1), True),
    ((0, 0, math.sin(.0001), math.cos(.0001)), False)])
def test_explicit_zero_requires_exact_equivalent_orientation(quaternion, accepted):
    planned = _capture()
    planned.object_angular_tolerances = ((_OBJECT, 0.),)
    selector = _selector()
    builder, world = _build(planned, (selector,))
    fresh = _capture(quaternion=quaternion)
    fresh.object_angular_tolerances = planned.object_angular_tolerances
    outcome = _revalidate(builder, world, planned, _fresh(fresh), (selector,))
    assert outcome.is_current is accepted


def test_missing_shared_policy_is_not_silently_defaulted():
    planned = _capture()
    del planned.object_angular_tolerances
    with pytest.raises(NavigationWorldError) as error:
        _build(planned, (_selector(),))
    assert error.value.code is NavigationWorldErrorCode.CAPTURE_INCOMPLETE
