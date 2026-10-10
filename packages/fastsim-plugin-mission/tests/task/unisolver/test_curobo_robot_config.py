from __future__ import annotations

from pathlib import Path
from types import MappingProxyType

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo.config import (
    CuroboConfig,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.robot_config import (
    load_robot_config,
    robot_config_with_locked_joint_positions,
)
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError

_URDF = """\
<robot name="overlay-test">
  <link name="base_link"/>
  <link name="mobile_x"/>
  <link name="mobile_y"/>
  <link name="mobile_base_link"/>
  <link name="fixed_link"/>
  <link name="mimic_link"/>
  <link name="orphan_root"/>
  <link name="orphan_child"/>
  <joint name="joint_mobile_forward" type="prismatic">
    <parent link="base_link"/><child link="mobile_x"/>
  </joint>
  <joint name="joint_mobile_side" type="prismatic">
    <parent link="mobile_x"/><child link="mobile_y"/>
  </joint>
  <joint name="joint_mobile_yaw" type="revolute">
    <parent link="mobile_y"/><child link="mobile_base_link"/>
  </joint>
  <joint name="fixed_mount" type="fixed">
    <parent link="mobile_base_link"/><child link="fixed_link"/>
  </joint>
  <joint name="mimic_joint" type="revolute">
    <parent link="fixed_link"/><child link="mimic_link"/>
    <mimic joint="joint_mobile_yaw"/>
  </joint>
  <joint name="orphan_joint" type="prismatic">
    <parent link="orphan_root"/><child link="orphan_child"/>
  </joint>
</robot>
"""


@pytest.mark.parametrize("overrides", [
    None, [], {"": "rim"}, {" payload": "rim"}, {"payload ": "rim"}, {1: "rim"},
    {"payload": "RIM"}, {"payload": "unknown"}, {"payload": True}, {"payload": ["rim"]},
])
def test_attachment_fit_override_requires_exact_ids_and_supported_modes(overrides):
    with pytest.raises((TypeError, ValueError), match="attached_object_sphere_fit_overrides"):
        CuroboConfig(robot_config={}, attached_object_sphere_fit_overrides=overrides)


def test_attachment_fit_override_is_a_detached_immutable_mapping():
    authored = {"objects.plate": "rim", "objects.cup": "fast"}
    config = CuroboConfig(robot_config={}, attached_object_sphere_fit_overrides=MappingProxyType(authored))
    authored["objects.plate"] = "fast"
    assert config.attached_object_sphere_fit_overrides["objects.plate"] == "rim"
    with pytest.raises(TypeError):
        config.attached_object_sphere_fit_overrides["objects.plate"] = "fast"
    assert not CuroboConfig(robot_config={}).attached_object_sphere_fit_overrides


@pytest.mark.parametrize("budget", [1, 3, 51, 8192])
@pytest.mark.parametrize("policy", [
    {"attached_object_sphere_fit_type": "rim"},
    {"attached_object_sphere_fit_overrides": {"objects.plate": "rim"}},
])
def test_rim_fit_policy_requires_budget_between_four_and_fifty(budget, policy):
    with pytest.raises(ValueError, match="\\[4, 50\\]"):
        CuroboConfig(robot_config={}, attached_object_sphere_budget=budget, **policy)


@pytest.mark.parametrize("budget", [4, 50])
def test_rim_fit_policy_accepts_budget_boundaries(budget):
    config = CuroboConfig(robot_config={}, attached_object_sphere_budget=budget,
                          attached_object_sphere_fit_overrides={"objects.plate": "rim"})
    assert config.attached_object_sphere_budget == budget


def test_bounded_override_retains_its_required_outward_certificate_configuration():
    with pytest.raises(ValueError, match="bounded"):
        CuroboConfig(robot_config={}, attached_object_sphere_fit_overrides={"payload": "bounded"})
    config = CuroboConfig(robot_config={}, attached_object_sphere_fit_overrides={"payload": "bounded"},
                          attached_object_max_protrusion_m=.002)
    assert config.attached_object_sphere_fit_type == "fast"
    assert config.attached_object_max_protrusion_m == .002


def _mapping(urdf_path: str | Path) -> dict[str, object]:
    return {
        "robot_cfg": {
            "kinematics": {
                "urdf_path": str(urdf_path),
                "base_link": "base_link",
                "lock_joints": {
                    "joint_mobile_forward": 1.0,
                    "selected_gripper_leader": 0.0,
                },
                "cspace": {"joint_names": ["joint_arm", "selected_gripper_leader"]},
            }
        }
    }


def _mapping_with_attachment(urdf_path: str | Path) -> dict[str, object]:
    result = _mapping(urdf_path)
    kinematics = result["robot_cfg"]["kinematics"]
    kinematics["extra_links"] = {
        "attached_object": {
            "parent_link_name": "tool",
            "link_name": "attached_object",
            "fixed_transform": [0, 0, 0, 1, 0, 0, 0],
            "joint_type": "FIXED",
            "joint_name": "attachment_joint",
        }
    }
    kinematics["extra_collision_spheres"] = {"attached_object": 8}
    return result


def test_attached_object_sphere_budget_is_positive_exact_int() -> None:
    assert CuroboConfig(robot_config={"robot_cfg": {"kinematics": {}}}).attached_object_sphere_budget == 16
    with pytest.raises(TypeError, match="must be an int"):
        CuroboConfig(
            robot_config={"robot_cfg": {"kinematics": {}}},
            attached_object_sphere_budget=True,  # type: ignore[arg-type]
        )
    with pytest.raises(ValueError, match="must be positive"):
        CuroboConfig(
            robot_config={"robot_cfg": {"kinematics": {}}},
            attached_object_sphere_budget=0,
        )


@pytest.mark.parametrize("planes", [
    [], {"": [[0, 0, 1], 0]}, {" payload": [[0, 0, 1], 0]},
    {"payload": [[0, 0, 0], 0]}, {"payload": [[0, 0, 2], 0]},
    {"payload": [[0, 1], 0]}, {"payload": [[0, 0, 1], float("nan")]},
    {"payload": [[False, 0, 1], 0]}, {"payload": [[0, 0, 1], True]},
])
def test_attachment_clip_plane_rejects_ambiguous_or_nonfinite_geometry(planes) -> None:
    with pytest.raises((TypeError, ValueError)):
        CuroboConfig(robot_config={}, attached_object_sphere_clip_planes=planes)


def test_attachment_clip_plane_copies_and_freezes_authored_values() -> None:
    planes = {"payload": [[0, 0, 1], -0.07]}
    config = CuroboConfig(robot_config={}, attached_object_sphere_clip_planes=planes)
    planes["payload"][0][2] = 2
    assert config.attached_object_sphere_clip_planes["payload"] == ((0.0, 0.0, 1.0), -0.07)
    with pytest.raises(TypeError):
        config.attached_object_sphere_clip_planes["other"] = ((0, 0, 1), 0)
    assert not CuroboConfig(robot_config={}).attached_object_sphere_clip_planes


def test_removed_surface_radius_is_not_a_configuration_option() -> None:
    with pytest.raises(TypeError, match="attached_object_sphere_radius"):
        CuroboConfig(robot_config={}, attached_object_sphere_radius=.001)


@pytest.mark.parametrize("field", ["world_filter_link", "reference_link"])
def test_physical_reference_is_not_a_backend_configuration_option(field) -> None:
    source = {"robot_cfg": {"kinematics": {}}}
    with pytest.raises(TypeError, match=field):
        CuroboConfig(robot_config=source, **{field: "mobile_base_link"})


def test_planned_carrier_is_not_a_backend_configuration_option() -> None:
    source = {"robot_cfg": {"kinematics": {}}}

    with pytest.raises(TypeError, match="planned_carrier"):
        CuroboConfig(robot_config=source, planned_carrier=True)  # type: ignore[call-arg]


def test_object_collision_exclusions_are_not_a_backend_configuration() -> None:
    with pytest.raises(TypeError, match="collision_exclusion_objects"):
        CuroboConfig(**{"robot_config": {"robot_cfg": {"kinematics": {}}},
                        "collision_exclusion_objects": ["coffee_machine"]})


def test_motion_plan_max_attempts_is_positive() -> None:
    source = {"robot_cfg": {"kinematics": {}}}
    assert CuroboConfig(robot_config=source).motion_plan_max_attempts == 30
    assert CuroboConfig(robot_config=source, motion_plan_max_attempts=3).motion_plan_max_attempts == 3
    with pytest.raises(ValueError, match="motion_plan_max_attempts must be positive"):
        CuroboConfig(robot_config=source, motion_plan_max_attempts=0)


def test_attachment_budget_overlays_declared_link_without_mutating_source(
    tmp_path: Path,
) -> None:
    urdf_path = tmp_path / "robot.urdf"
    urdf_path.write_text(_URDF, encoding="utf-8")
    source = _mapping_with_attachment(urdf_path)

    resolved = load_robot_config(
        CuroboConfig(
            robot_config=source,
            attached_object_sphere_budget=18,
        )
    )

    assert resolved["robot_cfg"]["kinematics"]["extra_collision_spheres"] == {"attached_object": 18}
    assert resolved["robot_cfg"]["kinematics"]["tool_frames"] == [
        "tool",
        "attached_object",
    ]
    assert source["robot_cfg"]["kinematics"]["extra_collision_spheres"] == {"attached_object": 8}
    assert "tool_frames" not in source["robot_cfg"]["kinematics"]


def test_attachment_budget_does_not_allocate_an_undeclared_extra_link(
    tmp_path: Path,
) -> None:
    urdf_path = tmp_path / "robot.urdf"
    urdf_path.write_text(_URDF, encoding="utf-8")

    resolved = load_robot_config(CuroboConfig(robot_config=_mapping(urdf_path)))

    assert "extra_collision_spheres" not in resolved["robot_cfg"]["kinematics"]


def test_overlay_accepts_reachable_independent_urdf_joints_and_wins_conflicts(
    tmp_path: Path,
) -> None:
    urdf_path = tmp_path / "robot.urdf"
    urdf_path.write_text(_URDF, encoding="utf-8")
    source = _mapping(urdf_path)

    resolved = load_robot_config(
        CuroboConfig(
            robot_config=source,
            locked_joints={
                "joint_mobile_forward": 0.0,
                "joint_mobile_side": 0.0,
                "joint_mobile_yaw": 0.0,
                "selected_gripper_leader": -0.7,
            },
        )
    )

    locks = resolved["robot_cfg"]["kinematics"]["lock_joints"]
    assert locks == {
        "joint_mobile_forward": 0.0,
        "joint_mobile_side": 0.0,
        "joint_mobile_yaw": 0.0,
        "selected_gripper_leader": -0.7,
    }
    assert source["robot_cfg"]["kinematics"]["lock_joints"] == {
        "joint_mobile_forward": 1.0,
        "selected_gripper_leader": 0.0,
    }


@pytest.mark.parametrize(
    "joint_name",
    ("fixed_mount", "mimic_joint", "orphan_joint", "misspelled_joint"),
)
def test_overlay_rejects_non_independent_or_unreachable_urdf_joints(
    tmp_path: Path,
    joint_name: str,
) -> None:
    urdf_path = tmp_path / "robot.urdf"
    urdf_path.write_text(_URDF, encoding="utf-8")

    with pytest.raises(
        ConfigurationError,
        match="must be independent movable joints reachable from base_link",
    ):
        load_robot_config(
            CuroboConfig(
                robot_config=_mapping(urdf_path),
                locked_joints={joint_name: 0.0},
            )
        )


def test_path_config_resolves_relative_urdf_before_validating_overlay(
    tmp_path: Path,
) -> None:
    (tmp_path / "robot.urdf").write_text(_URDF, encoding="utf-8")
    config_path = tmp_path / "robot.yml"
    config_path.write_text(
        """\
robot_cfg:
  kinematics:
    urdf_path: robot.urdf
    base_link: base_link
    lock_joints: {}
    cspace:
      joint_names: [joint_arm]
""",
        encoding="utf-8",
    )

    resolved = load_robot_config(
        CuroboConfig(
            robot_config=config_path,
            locked_joints={"joint_mobile_forward": 0.0},
        )
    )

    kinematics = resolved["robot_cfg"]["kinematics"]
    assert kinematics["urdf_path"] == str((tmp_path / "robot.urdf").resolve())
    assert kinematics["lock_joints"]["joint_mobile_forward"] == 0.0


def test_mapping_config_requires_absolute_urdf_for_outside_cspace_overlay() -> None:
    with pytest.raises(ConfigurationError, match="require an absolute urdf_path"):
        load_robot_config(
            CuroboConfig(
                robot_config=_mapping("robot.urdf"),
                locked_joints={"joint_mobile_forward": 0.0},
            )
        )


def test_runtime_lock_values_preserve_declared_names_order_and_source() -> None:
    source = {
        "robot_cfg": {
            "kinematics": {
                "lock_joints": {"joint_z": 0.3, "joint_a": -0.2},
                "cspace": {"joint_names": ["active"]},
            }
        }
    }

    candidate = robot_config_with_locked_joint_positions(
        source,
        (("joint_a", 0.7), ("joint_z", -0.4)),
    )

    assert candidate["robot_cfg"]["kinematics"]["lock_joints"] == {
        "joint_z": -0.4,
        "joint_a": 0.7,
    }
    assert tuple(candidate["robot_cfg"]["kinematics"]["lock_joints"]) == (
        "joint_z",
        "joint_a",
    )
    assert source["robot_cfg"]["kinematics"]["lock_joints"] == {
        "joint_z": 0.3,
        "joint_a": -0.2,
    }


@pytest.mark.parametrize(
    "positions",
    (
        (("joint_z", -0.4), ("joint_a", 0.7)),
        (("joint_a", 0.7),),
        (("joint_a", 0.7), ("joint_z", 0)),
    ),
)
def test_runtime_lock_values_reject_noncanonical_or_incomplete_state(positions) -> None:
    source = {
        "robot_cfg": {
            "kinematics": {
                "lock_joints": {"joint_z": 0.3, "joint_a": -0.2},
            }
        }
    }

    with pytest.raises((TypeError, ValueError, ConfigurationError)):
        robot_config_with_locked_joint_positions(source, positions)
