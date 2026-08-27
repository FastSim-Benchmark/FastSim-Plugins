from __future__ import annotations

import pytest
from fastsim_kinematics_solver_spi import JointType, KinematicsModelError

from _models import DOUBLE_ARM_URDF, TWO_LINK_URDF
from fastsim_kinematics_solver_portable import parse_urdf


def test_parser_reads_fixed_revolute_continuous_origin_axis_and_limits() -> None:
    model = parse_urdf(TWO_LINK_URDF)
    chain = model.select_chain("base", "tool")
    assert model.name == "two_link"
    assert tuple(joint.name for joint in chain.joints) == ("shoulder", "elbow", "tool_fixed")
    assert tuple(joint.joint_type for joint in chain.joints) == (
        JointType.REVOLUTE,
        JointType.CONTINUOUS,
        JointType.FIXED,
    )
    assert chain.joints[0].lower is not None
    assert chain.joints[1].axis_xyz == pytest.approx((0.0, 0.0, 1.0))
    assert chain.joints[2].origin_xyz_m == (1.0, 0.0, 0.0)
    assert chain.active_joint_ids == ("shoulder", "elbow")
    assert chain.active_joint_units == ("rad", "rad")


def test_double_arm_tree_selects_only_requested_branch() -> None:
    model = parse_urdf(DOUBLE_ARM_URDF)
    left = model.select_chain("base", "left_tool")
    right = model.select_chain("base", "right_tool")
    assert left.active_joint_ids == ("left_joint",)
    assert right.active_joint_ids == ("right_joint",)
    assert left.joints[0].origin_xyz_m == (0.0, 0.5, 0.0)
    assert right.joints[0].origin_xyz_m == (0.0, -0.5, 0.0)


@pytest.mark.parametrize(
    ("urdf", "message"),
    [
        (
            "<robot name='r'><link name='a'/><link name='b'/><joint name='j' type='revolute'>"
            "<parent link='a'/><child link='b'/></joint></robot>",
            "requires finite lower and upper limits",
        ),
        (
            "<robot name='r'><link name='a'/><link name='b'/><joint name='j' type='floating'>"
            "<parent link='a'/><child link='b'/></joint></robot>",
            "unsupported type",
        ),
        (
            "<robot name='r'><link name='a'/><link name='b'/><joint name='j' type='continuous'>"
            "<parent link='a'/><child link='b'/><axis xyz='0 0 0'/></joint></robot>",
            "non-zero norm",
        ),
        (
            "<robot name='r'><link name='a'/><link name='b'/><joint name='j' type='continuous'>"
            "<parent link='a'/><child link='b'/><mimic joint='other'/></joint></robot>",
            "unsupported mimic",
        ),
    ],
)
def test_parser_rejects_semantically_invalid_models(urdf: str, message: str) -> None:
    with pytest.raises(KinematicsModelError, match=message):
        parse_urdf(urdf)


def test_chain_selection_rejects_cross_branch_and_unknown_frames() -> None:
    model = parse_urdf(DOUBLE_ARM_URDF)
    with pytest.raises(KinematicsModelError, match="no directed chain"):
        model.select_chain("left_shoulder", "right_tool")
    with pytest.raises(KinematicsModelError, match="does not exist"):
        model.select_chain("base", "missing")
