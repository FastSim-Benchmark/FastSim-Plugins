from __future__ import annotations

from pathlib import Path

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo.config import (
    CuroboConfig,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.robot_config import (
    load_robot_config,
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
                "cspace": {
                    "joint_names": ["joint_arm", "selected_gripper_leader"]
                },
            }
        }
    }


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
