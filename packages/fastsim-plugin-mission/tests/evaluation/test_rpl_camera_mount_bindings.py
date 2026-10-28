"""Camera bindings relocate extrinsics, preserving sensor identity and optics."""
from copy import deepcopy
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import pytest
import yaml

from fastsim_plugin_mission.evaluation import rpl_runtime
from test_rpl_runtime import setup, prepare
from test_rpl_split_targets import source_project


BINDINGS = {side + "_hand": dict(mount="robots.g2.links." + link,
    pose=dict(xyz_m=[0., .060028718, .040449759], quat_xyzw=[0., -1., 0., 0.]))
    for side, link in (("left", "op3_e_base_link"), ("right", "op3_e_r_base_link"))}


def test_only_mount_and_pose_change_while_optics_masks_channels_and_timing_are_unchanged(setup):
    original = yaml.safe_load((Path(rpl_runtime.__file__).parent / "rpl_profiles/g2-official.yaml").read_text())
    setup.cfg["rpl_runtime"]["camera_mount_bindings"] = deepcopy(BINDINGS)
    cfg = prepare(setup)
    folder = Path(cfg["rpl_runtime_resolved"]["directory"])
    deployment = yaml.safe_load((folder / "deployment.yaml").read_text())
    for name, sensor in deployment["sensor_definitions"].items():
        expected = deepcopy(original["sensor_definitions"][name])
        expected.update(BINDINGS.get(name, {}))
        assert sensor == expected
    assert deployment["cameras"] == original["cameras"]
    contract = yaml.safe_load((folder / "contract.json").read_text())
    assert contract["machine_binding"]["camera_mount_bindings"] == BINDINGS
    setup.cfg["rpl_runtime"]["camera_mount_bindings"]["left_hand"]["pose"]["xyz_m"][0] = .01
    with pytest.raises(ValueError, match="existing output"):
        prepare(setup)


@pytest.mark.parametrize("value", [[], {}, {"unknown": BINDINGS["left_hand"]},
    {"left_hand": dict(BINDINGS["left_hand"], use="sensor://replace")},
    {"left_hand": dict(mount="robots.g2", pose=BINDINGS["left_hand"]["pose"])},
    {"left_hand": dict(mount="robots.g2.links.x", pose=dict(xyz_m=[0, 0, float("nan")], quat_xyzw=[0, 0, 0, 1]))},
    {"left_hand": dict(mount="robots.g2.links.x", pose=dict(xyz_m=[0, 0, True], quat_xyzw=[0, 0, 0, 1]))},
    {"left_hand": dict(mount="robots.g2.links.x", pose=dict(xyz_m=[0, 0, 0], quat_xyzw=[0, 0, 0, 2]))}])
def test_bad_or_optics_overriding_camera_binding_is_rejected(setup, value):
    setup.cfg["rpl_runtime"]["camera_mount_bindings"] = value
    with pytest.raises(ValueError, match="camera|sensor"):
        prepare(setup)


def test_camera_mount_link_must_exist_in_actual_core_selected_source_manifest(tmp_path):
    source, project, path, cfg = source_project(tmp_path, alter=lambda s: s.update(
        links=["op3_e_base_link", "op3_e_r_base_link", "head_link3"]))
    cfg["rpl_runtime"]["camera_mount_bindings"] = deepcopy(BINDINGS)
    before = path.read_bytes()
    receipt = rpl_runtime.validate_camera_mount_bindings(source, project, cfg, source_path=path)
    assert receipt["sensors"]["left_hand"]["component"] == "robot://test/g2"
    assert len(receipt["sensors"]["left_hand"]["manifest_sha256"]) == 64
    assert path.read_bytes() == before
    cfg["rpl_runtime"]["camera_mount_bindings"]["left_hand"]["mount"] = "robots.g2.links.flange_link"
    with pytest.raises(ValueError, match="link is not declared"):
        rpl_runtime.validate_camera_mount_bindings(source, project, cfg, source_path=path)


def matrix(xyz, quat):
    x, y, z, w = quat
    value = np.eye(4)
    value[:3, :3] = [[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]]
    value[:3, 3] = xyz
    return value


def rpy_matrix(xyz, rpy):
    r, p, y = rpy
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    value = np.eye(4)
    value[:3, :3] = [[cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr], [-sp, cp*sr, cp*cr]]
    value[:3, 3] = xyz
    return value


@pytest.mark.parametrize("side", ["left", "right"])
def test_declared_op3e_camera_pose_matches_official_urdf_static_chain_and_world_pose(side):
    # Exact static-joint excerpts of official g2_crsB_op3_e.urdf:
    # SHA256 9a34473e0349e6cbab611b25c9b7983a8510b526060f7c451268ef9d1b93f855.
    # Parent/child names and origin values are retained, not inferred from names.
    joint = ET.fromstring('''<joint name="flange_op3_joint" type="fixed">
      <origin rpy="1.5707963267948966 0 1.5707963267948966" xyz="0.020 0 0" />
      <parent link="flange_link"/><child link="op3_e_base_link"/></joint>'''
      if side == "left" else '''<joint name="right_flange_op3_joint" type="fixed">
      <origin rpy="1.5707963267948966 0 1.5707963267948966" xyz="0.020 0 0" />
      <parent link="flange_r_link"/><child link="op3_e_r_base_link"/></joint>''')
    origin = joint.find("origin")
    static = rpy_matrix([float(x) for x in origin.get("xyz").split()], [float(x) for x in origin.get("rpy").split()])
    profile = yaml.safe_load((Path(rpl_runtime.__file__).parent / "rpl_profiles/g2-official.yaml").read_text())
    old = profile["sensor_definitions"][side + "_hand"]["pose"]
    new = BINDINGS[side + "_hand"]["pose"]
    old_camera, new_camera = matrix(old["xyz_m"], old["quat_xyzw"]), matrix(new["xyz_m"], new["quat_xyzw"])
    np.testing.assert_allclose(static @ new_camera, old_camera, atol=1e-14, rtol=0)
    # Equality remains valid for arbitrary articulated upstream world poses.
    world_flange = rpy_matrix([2.1, -3.2, .7], [.3, -.4, .5])
    np.testing.assert_allclose(world_flange @ static @ new_camera, world_flange @ old_camera, atol=1e-14, rtol=0)
    templates = Path(__file__).resolve().parents[2] / "examples/cloud/nine-tasks"
    for name in ("pick-place-joint-groups.yaml", "1b-runtime.yaml", "1e-runtime.yaml"):
        actual = yaml.safe_load((templates / name).read_text())["rpl_runtime"]["camera_mount_bindings"]
        assert actual[side + "_hand"] == BINDINGS[side + "_hand"]
