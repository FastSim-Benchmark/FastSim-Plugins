"""Refinement proves the original joint polyline without another closure solve."""

import math
import xml.etree.ElementTree as ET
from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions.release_opening import ReleaseOpening
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import EffectorPreset, WholeBodyQPConfig


def obstacle(name, center, *, velocity=0., allowed=()):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    return Obstacle(name, coal.Sphere(.003), pin.SE3(np.eye(3), np.array(center)),
                    allowed_frames=frozenset(allowed), linear_velocity=np.array([velocity, 0., 0.]))


def make_sweep(tmp_path, *, offset=0., self_center=None, passive=False, extra=0):
    from fastsim_wholebody_qp import RobotModel

    path = tmp_path / "refinement.urdf"
    jaw_joint = "passive" if passive else "grip"
    parts = [f'''<robot name="refinement"><link name="base"/><link name="palm"/><link name="tool"/>
      <link name="jaw"><collision><origin xyz="{offset} 0 0"/>
        <geometry><sphere radius="0.003"/></geometry></collision></link>
      <joint name="wrist" type="prismatic"><parent link="base"/><child link="palm"/>
        <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="tool_fixed" type="fixed"><parent link="palm"/><child link="tool"/></joint>
      <joint name="{jaw_joint}" type="revolute"><parent link="palm"/><child link="jaw"/>
        <axis xyz="0 0 1"/><limit lower="-2" upper="2" effort="10" velocity="1"/></joint>''']
    if passive:
        parts.append('''<link name="driver"/><joint name="grip" type="revolute">
          <parent link="palm"/><child link="driver"/><axis xyz="0 0 1"/>
          <limit lower="-2" upper="2" effort="10" velocity="1"/></joint>''')
    if self_center is not None:
        xyz = " ".join(str(value) for value in self_center)
        parts.append(f'''<link name="other"><collision><geometry><sphere radius="0.003"/></geometry>
          </collision></link><joint name="other_fixed" type="fixed"><parent link="base"/>
          <child link="other"/><origin xyz="{xyz}"/></joint>''')
    for index in range(extra):
        parts.append(f'''<link name="inactive_link_{index}"/>
          <joint name="inactive_{index}" type="prismatic"><parent link="base"/>
          <child link="inactive_link_{index}"/><axis xyz="1 0 0"/>
          <limit lower="-1" upper="1" effort="10" velocity="1"/></joint>''')
    path.write_text("".join(parts)+"</robot>")
    robot = RobotModel(path, "tool")
    config = WholeBodyQPConfig(str(path), "tool", safe_distance=.002)
    pull = EffectorPreset("tool", ("jaw",), open_joints={"grip": 1.})
    catalog = SimpleNamespace(
        links=(SimpleNamespace(link_id="jaw", authored_name="jaw", entity_id="robot"),),
        articulations=(SimpleNamespace(entity_id="robot", joints=tuple(
            SimpleNamespace(joint_id=item.get("name"), authored_name=item.get("name"))
            for item in ET.parse(path).getroot().findall("joint"))),),
        point_closures=(),
    )
    sweep = ReleaseOpening(config, robot, pull, "handle", catalog, ())
    measured = {name: 0. for name in robot.independent}
    return sweep, measured, obstacle("handle", (1., 0., 0.))


@pytest.mark.parametrize("kind", ["scene", "self", "contact"])
def test_loose_motion_bound_refines_without_weakening_clearance(tmp_path, kind):
    # A sphere centered on its revolute axis does not move. Its enclosing
    # point-motion bound is positive and conservatively too large for this gap.
    center = (.008001, 0., 0.) if kind != "contact" else (.004001, 0., 0.)
    sweep, measured, handle = make_sweep(tmp_path, self_center=center if kind == "self" else None)
    objects = (obstacle("handle", center),) if kind == "contact" else (handle,)
    if kind == "scene":
        objects += (obstacle("rim", center),)
    assert sweep.admit(measured, {"grip": .005}, objects, .1)
    assert sweep.status == "admitted_model_path"
    assert sweep.refinement_count == 16 and sweep.sample_count == 33
    if kind == "scene":
        assert sweep.minimum_clearance_m == pytest.approx(.002001)
    if kind == "contact":
        assert sweep.minimum_clearance_m == pytest.approx(-.001999)


@pytest.mark.parametrize("kind", ["scene", "self"])
def test_true_midpoint_collision_is_not_certified_from_clear_endpoints(tmp_path, kind):
    angle = .5/16
    center = ((.1+.007999)*math.cos(angle), (.1+.007999)*math.sin(angle), 0.)
    sweep, measured, handle = make_sweep(tmp_path, offset=.1, self_center=center if kind == "self" else None)
    objects = (handle,) if kind == "self" else (handle, obstacle("rim", center))
    assert not sweep.admit(measured, {"grip": 1.}, objects, .1)
    assert sweep.status == "opening_"+kind+"_sweep"
    assert sweep.refinement_count >= 1


@pytest.mark.parametrize("kind", ["scene", "self"])
def test_actual_endpoint_violation_rejects_without_refinement(tmp_path, kind):
    center = (.007999, 0., 0.)
    sweep, measured, handle = make_sweep(tmp_path, self_center=center if kind == "self" else None)
    objects = (handle,) if kind == "self" else (handle, obstacle("rim", center))
    assert not sweep.admit(measured, {"grip": .005}, objects, .1)
    assert sweep.status == "opening_"+kind+"_sweep" and sweep.refinement_count == 0


def test_shared_refinement_budget_is_bounded_and_resets_each_admission(tmp_path):
    sweep, measured, handle = make_sweep(tmp_path)
    assert not sweep.admit(measured, {"grip": .005}, (handle, obstacle("rim", (.008, 0., 0.))), .1)
    assert sweep.status == "opening_refinement_budget" and sweep.refinement_count == 64
    assert sweep.admit(measured, {"grip": .005}, (handle,), .1)
    assert sweep.refinement_count == 0 and sweep.sample_count == 17
    with pytest.raises(ValueError, match="positive physical duration"):
        sweep.admit(measured, {"grip": .005}, (handle,), 0.)
    assert sweep.refinement_count == 0


def test_every_child_retains_full_scheduled_obstacle_motion(tmp_path):
    sweep, measured, handle = make_sweep(tmp_path)
    moving = obstacle("rim", (.009001, 0., 0.), velocity=.01)
    assert sweep.admit(measured, {"grip": .005}, (handle, moving), .1)
    # Full 1 mm padding leaves only 1 um: all 16 moving intervals need a split.
    assert sweep.refinement_count == 16 and sweep.sample_count == 33
    blocked = replace(moving, linear_velocity=moving.linear_velocity*1.002)
    assert not sweep.admit(measured, {"grip": .005}, (handle, blocked), .1)
    assert sweep.status == "opening_scene_sweep" and sweep.refinement_count == 0


def test_nonhandle_permission_remains_explicit_and_handle_cannot_inherit_it(tmp_path):
    sweep, measured, handle = make_sweep(tmp_path)
    allowed = obstacle("rim", (.006, 0., 0.), allowed=("jaw",))
    assert sweep.admit(measured, {"grip": .005}, (handle, allowed), .1)
    assert sweep.refinement_count == 0
    assert not sweep.admit(measured, {"grip": .005}, (replace(allowed, name="handle"),), .1,
                           retain_grasp_contact=False)
    assert sweep.status == "opening_scene_sweep"


def test_initial_seed_correction_is_refined_without_new_projection_or_raw_coordinate_changes(tmp_path):
    import numpy as np

    sweep, measured, handle = make_sweep(tmp_path, passive=True, extra=28)
    assert len(measured) == 31
    measured.update({name: .01+index*.001 for index, name in enumerate(measured) if name.startswith("inactive_")})
    original = dict(measured)
    before = tuple(pose.homogeneous.copy() for pose in sweep.robot.data.oMi)
    calls, checked = [], []

    def project(seed, driven):
        calls.append((dict(seed), dict(driven)))
        # Fixed projected rows isolate the interval prover, including its raw
        # to first-row correction. This stub is not a physical closure solver.
        return SimpleNamespace(success=True, positions={**seed, **driven, "passive": .005})

    sweep.projector = SimpleNamespace(project=project)
    poses = sweep._poses

    def observe(row):
        checked.append(dict(row))
        return poses(row)

    sweep._poses = observe
    assert sweep.admit(measured, {"grip": .005}, (handle, obstacle("rim", (.008001, 0., 0.))), .1)
    assert len(calls) == 17 and calls[0][0] == original
    assert sweep.refinement_count == 31 and sweep.sample_count == 48
    assert checked[0] == original
    for row in checked:
        assert set(row) == set(original)
        assert all(row[name] == value for name, value in original.items() if name not in {"grip", "passive"})
    assert measured == original
    for saved, pose in zip(before, sweep.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(saved, pose.homogeneous)
