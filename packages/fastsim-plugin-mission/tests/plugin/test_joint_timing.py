from itertools import pairwise
from types import SimpleNamespace as NS

import pytest
from fastsim.plugins import PluginContractError

from fastsim_plugin_mission.joint_timing import physical_joint_path_timing


def catalog(linear=.01, angular=.5):
    return NS(articulations=(NS(entity_id="robot", joints=(
        NS(authored_name="slide", position_unit="m", max_velocity=linear),
        NS(authored_name="hinge", position_unit="rad", max_velocity=angular),
    )),))


def timing(scene=None, path=((0.0, 0.0), (.016, .5)), **kwargs):
    return physical_joint_path_timing(
        catalog() if scene is None else scene, entity_id="robot", axes=("slide", "hinge"),
        position_units=kwargs.pop("position_units", ("m", "rad")), path=path,
        requested_interval_s=kwargs.pop("requested_interval_s", .5),
        physics_hz=kwargs.pop("physics_hz", 60.0), rate_policy=kwargs.pop("rate_policy", "exact"),
        max_command_rate_hz=kwargs.pop("max_command_rate_hz", 60.0),
        timeout_s=kwargs.pop("timeout_s", 30.0), **kwargs,
    )


def test_all_joint_types_share_the_same_velocity_parameterization():
    result = timing()
    assert result.interval_s == pytest.approx(1.6)
    assert result.missing_velocity_limits == ()
    assert timing(catalog(linear=.04)).interval_s == 1.0  # The hinge, rather than its name, now limits motion.
    assert timing(catalog(linear=.04, angular=2)).interval_s == .5


def test_every_segment_participates_and_authored_duration_is_a_lower_bound():
    assert timing(path=((0., 0.), (.001, .01), (.02, .02))).interval_s == pytest.approx(1.9)
    assert timing(path=((0., 0.), (.001, .01)), requested_interval_s=2).interval_s == 2


def test_missing_limit_is_explicit_and_held_coordinates_do_not_need_limits():
    result = timing(catalog(linear=None, angular=None), path=((0., .4), (.016, .4)))
    assert result.interval_s == .5
    assert result.missing_velocity_limits == ("slide",)
    result = timing(catalog(linear=None, angular=None), path=((.1, .4), (.1, .4)))
    assert result.missing_velocity_limits == ()


@pytest.mark.parametrize("limit", [0, -1, float("nan"), float("inf")])
def test_invalid_effective_limit_is_rejected(limit):
    with pytest.raises(PluginContractError, match="velocity limits"):
        timing(catalog(linear=limit))


@pytest.mark.parametrize("kwargs", [
    {"position_units": ("rad", "rad")}, {"path": ((0., 0.), (.1,))},
    {"path": ((0., 0.), (float("nan"), .1))}, {"path": ((0., 0.),)},
    {"requested_interval_s": 0},
])
def test_invalid_path_or_units_are_rejected(kwargs):
    with pytest.raises(PluginContractError):
        timing(**kwargs)


def test_exact_catalog_name_mapping_is_required():
    scene = catalog()
    scene.articulations[0].joints[0].authored_name = "other"
    with pytest.raises(PluginContractError, match="captured names"):
        timing(scene)


@pytest.mark.parametrize("hz", [30.0, 60.0, 120.0, 240.0, 59.94])
def test_nonintegral_velocity_duration_rounds_up_on_exact_grid(hz):
    import math

    required = 1.6004020387862334
    result = timing(catalog(linear=1.0), path=((0., 0.), (required, 0.)), physics_hz=hz,
                    max_command_rate_hz=hz)
    assert result.velocity_limited_interval_s == required
    assert result.interval_s == pytest.approx(math.ceil(required * hz) / hz)
    assert result.interval_s >= required
    assert required / result.interval_s <= 1.0


def test_accumulate_keeps_continuous_time_but_checks_mapped_timeout():
    required = 1.6004020387862334
    result = timing(catalog(linear=1.0), path=((0., 0.), (required, 0.)), rate_policy="accumulate")
    assert result.interval_s == required
    assert result.scheduled_duration_s == pytest.approx(97 / 60)
    with pytest.raises(PluginContractError, match="completion budget"):
        timing(catalog(linear=1.0), path=((0., 0.), (required, 0.)),
               rate_policy="accumulate", timeout_s=1.61)


def test_float_edge_does_not_shorten_a_required_duration():
    import math

    for duration in (1.6, math.nextafter(1.6, 0), math.nextafter(1.6, math.inf)):
        result = timing(path=((0., 0.), (0., 0.)), requested_interval_s=duration)
        assert result.interval_s >= duration
        assert result.interval_s == pytest.approx(1.6 if duration <= 1.6 else 97 / 60)


def test_short_segments_respect_physics_and_target_rate():
    for policy in ("exact", "accumulate"):
        result = timing(path=((0., 0.), (0., 0.), (0., 0.)), requested_interval_s=.001,
                        max_command_rate_hz=10, rate_policy=policy)
        assert result.interval_s == .1
        assert result.scheduled_duration_s == .2
        with pytest.raises(PluginContractError, match="completion budget"):
            timing(path=((0., 0.), (.01, 0.), (.03, 0.)), timeout_s=3)


@pytest.mark.parametrize("kwargs", [
    {"physics_hz": None}, {"rate_policy": None}, {"physics_hz": 0}, {"physics_hz": True},
    {"physics_hz": float("nan")}, {"rate_policy": "nearest"}, {"max_command_rate_hz": 0},
    {"timeout_s": float("inf")},
])
def test_missing_or_invalid_clock_is_rejected(kwargs):
    with pytest.raises(PluginContractError):
        timing(**kwargs)


@pytest.mark.parametrize("policy", ["exact", "accumulate"])
@pytest.mark.parametrize("hz", [30., 60., 120., 240., 59.94])
def test_multisegment_timeline_is_admitted_by_core(policy, hz):
    from fastsim.control import (
        ActuatorResource,
        CommandSpaceId,
        ControlFrame,
        ControllerId,
        ControlTrack,
        InterpolationMode,
        ResourceGroupId,
    )
    from fastsim.control.scheduling import compile_track_schedule
    from fastsim.runtime import EntityId

    path = ((.03, .2), (.016004020387862334, .7), (.05, -.3))
    result = timing(path=path, rate_policy=policy, physics_hz=hz, max_command_rate_hz=hz)
    track = ControlTrack(
        track_id="timing-test", resource=ActuatorResource(EntityId("robot"), ResourceGroupId("arm")),
        controller=ControllerId("joint-position@1"), command_space=CommandSpaceId("joint-position@1"),
        frames=tuple(ControlFrame(i * result.interval_s, ("slide", "hinge"), row, ("m", "rad"))
                     for i, row in enumerate(path)), interpolation=InterpolationMode.LINEAR,
    )
    schedule = compile_track_schedule(track, physics_dt_seconds=1 / hz, rate_policy=policy)
    assert schedule.due_tick_offsets[0] == 0
    assert all(b > a for a, b in pairwise(schedule.due_tick_offsets))
    assert result.interval_s >= .5
    for left, right in pairwise(path):
        assert abs(right[0] - left[0]) / result.interval_s <= .01
        assert abs(right[1] - left[1]) / result.interval_s <= .5
