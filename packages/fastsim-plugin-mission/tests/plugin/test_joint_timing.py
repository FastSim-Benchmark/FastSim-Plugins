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
        requested_interval_s=kwargs.pop("requested_interval_s", .5), **kwargs,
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
