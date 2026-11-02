"""Planar identity is independent of canonical mapping and URDF element order."""
import hashlib
import json

import pytest

from fastsim_plugin_mission.robot_configuration import _Joint
from fastsim_plugin_mission.task.solver.robot_models import _planar_prefix, decode_robot_models


@pytest.mark.parametrize("canonical", [False, True])
@pytest.mark.parametrize("reverse_xml", [False, True])
def test_planar_chain_survives_serialization(tmp_path, canonical, reverse_xml):
    specs = [("z_forward", "anchor", "x", "prismatic"),
             ("z_side", "x", "y", "prismatic"),
             ("z_yaw", "y", "base", "revolute"),
             ("a_arm", "base", "tool", "revolute")]
    declarations = [f'<joint name="{name}" type="{kind}"><parent link="{parent}"/>'
                    f'<child link="{child}"/><limit lower="-1" upper="1" velocity="1" effort="1"/></joint>'
                    for name, parent, child, kind in specs]
    path = tmp_path / "robot.urdf"
    path.write_text('<robot name="test">' + ''.join(f'<link name="{name}"/>' for name in
                    ("world", "anchor", "x", "y", "base", "tool"))
                    + '<joint name="fixed" type="fixed"><parent link="world"/><child link="anchor"/></joint>'
                    + ''.join(reversed(declarations) if reverse_xml else declarations) + '</robot>')
    model = {"schema": "fastsim-robot/2", "urdf": str(path),
             "urdf_sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
             "joints": {name: {"default": 0, "weight": 1} for name, *_ in specs}}
    raw = {"robot": {"model": model, "tool_frames": ["tool"], "limits": {"acceleration": 1, "jerk": 1}}}
    if canonical:
        raw = json.loads(json.dumps(raw, sort_keys=True))
    robot = decode_robot_models(raw)["robot"]
    assert robot.planar_joints == ("z_forward", "z_side", "z_yaw")
    assert robot.joint_names == ("z_forward", "z_side", "z_yaw", "a_arm")
    assert robot.root_link == "world"


@pytest.mark.parametrize("extra", ["branch", "gap", "wrong_unit"])
def test_nonplanar_or_ambiguous_chain_is_rejected(extra):
    def joint(parent, child, unit):
        return _Joint(parent, child, unit, -1, 1, 1)
    joints = {"x": joint("world", "x_link", "m"), "y": joint("x_link", "y_link", "m"),
              "yaw": joint("y_link", "base", "rad")}
    parents = {value.child: value.parent for value in joints.values()}
    if extra == "branch":
        joints["other"] = joint("world", "other_link", "m")
        parents["other_link"] = "world"
    elif extra == "gap":
        joints["y"] = joint("fixed_link", "y_link", "m")
        parents.update(fixed_link="x_link", y_link="fixed_link")
    else:
        joints["yaw"] = joint("y_link", "base", "m")
    assert _planar_prefix(joints, parents) == ()
