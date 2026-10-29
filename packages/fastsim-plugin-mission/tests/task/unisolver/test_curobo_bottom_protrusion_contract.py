from __future__ import annotations

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig


@pytest.mark.parametrize("bottom", [0, 0.001, 0.002, 0.002001, 0.0149, 0.015])
def test_bottom_protrusion_accepts_public_range(bottom: float) -> None:
    config = CuroboConfig(robot_config={}, attached_object_max_bottom_protrusion_m=bottom)
    assert config.attached_object_max_bottom_protrusion_m == bottom
    assert type(config.attached_object_max_bottom_protrusion_m) is float


def test_bottom_protrusion_default_remains_two_mm() -> None:
    config = CuroboConfig(robot_config={})
    assert config.attached_object_max_bottom_protrusion_m == 0.002
    assert config.attached_object_sphere_fit_type == "fast"
    assert config.attached_object_max_protrusion_m is None


@pytest.mark.parametrize("bottom", [
    -0.001, 0.015001, float("nan"), float("inf"), -float("inf"),
    True, False, "0.015", None,
])
def test_bottom_protrusion_rejects_invalid_values(bottom: object) -> None:
    with pytest.raises(ValueError, match=r"attached_object_max_bottom_protrusion_m.*\[0, 0\.015\]"):
        CuroboConfig(robot_config={}, attached_object_max_bottom_protrusion_m=bottom)


@pytest.mark.parametrize("bottom", [0.0149, 0.015])
@pytest.mark.parametrize("mode", ["default", "override"])
def test_bounded_accepts_explicit_larger_bottom_bound(bottom: float, mode: str) -> None:
    mode_settings = ({"attached_object_sphere_fit_type": "bounded"} if mode == "default"
                     else {"attached_object_sphere_fit_overrides": {"objects.cup": "bounded"}})
    config = CuroboConfig(
        robot_config={}, attached_object_max_bottom_protrusion_m=bottom,
        attached_object_max_protrusion_m=0.015, **mode_settings,
    )
    assert config.attached_object_max_bottom_protrusion_m == bottom
    assert config.attached_object_max_protrusion_m == 0.015


def test_bounded_default_bottom_remains_two_mm() -> None:
    config = CuroboConfig(
        robot_config={}, attached_object_sphere_fit_type="bounded",
        attached_object_max_protrusion_m=0.015,
    )
    assert config.attached_object_max_bottom_protrusion_m == 0.002


@pytest.mark.parametrize("bottom", [0, 1e-5])
def test_bounded_still_rejects_nonpositive_effective_bottom_budget(bottom: float) -> None:
    with pytest.raises(ValueError, match="outward and bottom bounds > 1e-5"):
        CuroboConfig(
            robot_config={}, attached_object_sphere_fit_type="bounded",
            attached_object_max_bottom_protrusion_m=bottom,
            attached_object_max_protrusion_m=0.015,
        )
