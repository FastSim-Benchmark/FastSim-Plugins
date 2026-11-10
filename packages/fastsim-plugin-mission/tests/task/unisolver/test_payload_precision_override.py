"""Per-object precision may tighten, never relax, shared attachment fitting."""

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig

from .test_curobo_backend import robot_config


def config(**extra):
    return CuroboConfig(robot_config=robot_config(), device="cpu",
        attached_object_sphere_fit_type="bounded", attached_object_max_protrusion_m=.001,
        attached_object_max_bottom_protrusion_m=.001, **extra)


def test_exact_object_precision_is_in_fit_cache_identity():
    backend = CuroboBackend(config(attached_object_max_protrusion_overrides={"plug": .0003}))
    assert backend._attachment_fit_policy_key("plug")[3:5] == (.0003, .0003)
    assert backend._attachment_fit_policy_key("phone")[3:5] == (.001, .001)
    assert backend._attachment_fit_policy_key("plug-extra")[3:5] == (.001, .001)


@pytest.mark.parametrize("value", [True, 0., .00001, -.001, .002, float("nan"), "0.0003"])
def test_invalid_or_weaker_override_rejects(value):
    with pytest.raises(ValueError, match="protrusion overrides"):
        config(attached_object_max_protrusion_overrides={"plug": value})


def test_tighter_bounds_reach_native_fitter():
    from .test_curobo_attachment import _bindings, _context, _robot_config

    class Captured(RuntimeError):
        pass

    def capture(mesh, **kwargs):
        assert kwargs["max_protrusion_m"] == .0003
        assert kwargs["max_bottom_protrusion_m"] == .0003
        raise Captured("native fitter called")

    backend = CuroboBackend(CuroboConfig(robot_config=_robot_config(slots=16), device="cpu",
        attached_object_sphere_fit_type="bounded", attached_object_max_protrusion_m=.001,
        attached_object_max_bottom_protrusion_m=.001,
        attached_object_max_protrusion_overrides={"payload": .0003}))
    _, payload, attachment = _context(1, attached=True)
    with pytest.raises(Captured):
        backend._fit_attachment_spheres(_bindings(fit_spheres=capture), payload, attachment, 16)


def test_small_anchor_capacity_fits_only_requested_object_budget():
    from .test_curobo_attachment import _bindings, _bounded_fit_spheres, _context, _robot_config
    _, payload, attachment = _context(1, attached=True)
    backend = CuroboBackend(CuroboConfig(
        robot_config=_robot_config(slots=16), device="cpu",
        attached_object_sphere_budget=64,
        attached_object_sphere_budget_overrides={payload.object_id: 16},
        attached_object_sphere_capacity_overrides={attachment.robot_link: 16},
        attached_object_sphere_fit_type="bounded", attached_object_max_protrusion_m=.002,
    ))
    fit = backend._fit_attachment_spheres(_bindings(fit_spheres=_bounded_fit_spheres), payload, attachment, 16)
    assert fit.actual_count == 2
    assert fit.full_volume_covered
    from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError
    with pytest.raises(ConfigurationError, match="capacity differs"):
        backend._fit_attachment_spheres(_bindings(fit_spheres=_bounded_fit_spheres), payload, attachment, 8)
