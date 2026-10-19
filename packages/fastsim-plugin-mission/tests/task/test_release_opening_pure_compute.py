"""Draft regressions for local pure arithmetic; no safety interval is removed."""

import math
import xml.etree.ElementTree as ET
from dataclasses import replace
from itertools import product
from types import SimpleNamespace

import pytest
from tests.task import test_release_opening_refinement as fixtures

from fastsim_plugin_mission.task.motions.release_opening import ReleaseOpening
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import EffectorPreset, WholeBodyQPConfig


def original_bound(sweep, index, first, second):
    """The preceding closed form, including its continuous coordinate normalization."""
    import numpy as np

    item = sweep.geometries[index]
    item.geometry.computeLocalAABB()
    box = item.geometry.aabb_local
    corners = np.array(tuple(product(*zip(box.min_, box.max_, strict=True))))
    radius = float(np.max(np.linalg.norm(corners, axis=1)))+float(np.linalg.norm(item.placement.translation))
    first = sweep.robot.positions(sweep.robot.configuration(first))
    second = sweep.robot.positions(sweep.robot.configuration(second))
    total, joint = 0., item.parentJoint
    while joint:
        name = sweep.robot.model.names[joint]
        kind = sweep._types[name]
        change = abs(second[name]-first[name])
        if kind == "prismatic":
            total += change
            radius += max(abs(first[name]), abs(second[name]))
        elif kind in {"revolute", "continuous"}:
            total += change*radius
        else:
            raise ValueError("release sweep supports scalar URDF joints only")
        radius += float(np.linalg.norm(sweep.robot.model.jointPlacements[joint].translation))
        joint = sweep.robot.model.parents[joint]
    if not math.isfinite(total):
        raise ValueError("release sweep requires finite geometry motion bounds")
    return total


def mixed_chain(tmp_path):
    from fastsim_wholebody_qp import RobotModel

    path = tmp_path / "mixed-sweep.urdf"
    path.write_text('''<robot name="mixed"><link name="base"/><link name="slide"/><link name="roll"/>
      <link name="tool"><collision><origin xyz="0.02 0 0"/><geometry><sphere radius="0.003"/></geometry>
      </collision><collision><origin xyz="0 0.02 0"/><geometry><sphere radius="0.002"/></geometry>
      </collision><collision><origin xyz="0 0 0.02"/><geometry><sphere radius="0.001"/></geometry>
      </collision></link><joint name="slide" type="prismatic"><parent link="base"/><child link="slide"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="roll" type="revolute"><parent link="slide"/><child link="roll"/>
      <origin xyz="0.03 0.04 0"/><axis xyz="0 0 1"/>
      <limit lower="-2" upper="2" effort="10" velocity="1"/></joint>
      <joint name="spin" type="continuous"><parent link="roll"/><child link="tool"/>
      <origin xyz="0.02 0 0.01"/><axis xyz="0 1 0"/><limit effort="10" velocity="1"/></joint></robot>''')
    robot = RobotModel(path, "tool")
    config = WholeBodyQPConfig(str(path), "tool", safe_distance=.002, excluded_frame_pairs=(("tool", "tool"),))
    pull = EffectorPreset("tool", ("tool",), open_joints={"roll": 1.})
    catalog = SimpleNamespace(
        links=(SimpleNamespace(link_id="tool", authored_name="tool", entity_id="robot"),),
        articulations=(SimpleNamespace(entity_id="robot", joints=tuple(
            SimpleNamespace(joint_id=item.get("name"), authored_name=item.get("name"))
            for item in ET.parse(path).getroot().findall("joint"))),), point_closures=(),
    )
    return ReleaseOpening(config, robot, pull, "handle", catalog, ())


@pytest.mark.parametrize("spin", [(6*math.pi+.2, 6*math.pi+.3), (math.pi-.01, math.pi+.01)])
def test_pure_bound_matches_original_mixed_joint_formula_bitwise(tmp_path, spin):
    sweep = mixed_chain(tmp_path)
    first, second = {"slide": .2, "roll": -.1, "spin": spin[0]}, {"slide": .3, "roll": .15, "spin": spin[1]}
    a = sweep.robot.positions(sweep.robot.configuration(first))
    b = sweep.robot.positions(sweep.robot.configuration(second))
    if spin[0] < math.pi:
        assert abs(a["spin"]-b["spin"]) > 6.
    for index in range(len(sweep.geometries)):
        original = original_bound(sweep, index, first, second)
        assert sweep._motion_bound(index, first, second) == original
        assert sweep._motion_bound_values(sweep._motion_geometry(index), a, b) == original


def test_each_interval_normalizes_two_endpoints_not_two_per_collider(tmp_path, monkeypatch):
    sweep = mixed_chain(tmp_path)
    measured = {"slide": .2, "roll": 0., "spin": 6*math.pi+.2}
    handle = fixtures.obstacle("handle", (1., 1., 1.))
    original = sweep.robot.positions
    calls = []

    def positions(q):
        calls.append(q)
        return original(q)

    monkeypatch.setattr(sweep.robot, "positions", positions)
    assert sweep._admit_reference_path(measured, {"roll": .0002}, {"roll": .0005}, (handle,), .1)
    assert sweep.sample_count == 51 and sweep.refinement_count == 0
    assert len(calls) == 2*51
    assert len(sweep.geometries) == 3


def test_refinement_reuses_only_local_geometry_and_full_duration_padding(tmp_path, monkeypatch):
    sweep, measured, handle = fixtures.make_sweep(tmp_path)
    moving = fixtures.obstacle("rim", (.009001, 0., 0.), velocity=.01)
    bounds, motion, durations = [], [], []
    original_geometry, original_motion = sweep._motion_geometry, sweep._obstacle_motion
    original_interval = sweep._certify_interval

    def geometry(index):
        bounds.append(index)
        return original_geometry(index)

    def padding(obstacle, duration):
        motion.append((obstacle.name, duration))
        return original_motion(obstacle, duration)

    def interval(first, second, previous, current, obstacles, floors, duration):
        durations.append(duration)
        return original_interval(first, second, previous, current, obstacles, floors, duration)

    monkeypatch.setattr(sweep, "_motion_geometry", geometry)
    monkeypatch.setattr(sweep, "_obstacle_motion", padding)
    monkeypatch.setattr(sweep, "_certify_interval", interval)
    assert sweep.admit(measured, {"grip": .005}, (handle, moving), .1)
    assert sweep.sample_count == 33 and sweep.refinement_count == 16
    assert durations == [.1]*17
    assert len(bounds) == 17*len(sweep.geometries)
    assert len(motion) == 17*2 and all(duration == .1 for _, duration in motion)
    blocked = replace(moving, linear_velocity=moving.linear_velocity*1.002)
    assert not sweep.admit(measured, {"grip": .005}, (handle, blocked), .1)
    assert sweep.status == "opening_scene_sweep" and sweep.refinement_count == 0


def test_each_new_admission_reads_changed_geometry_and_motion_again(tmp_path, monkeypatch):
    import numpy as np

    sweep, measured, handle = fixtures.make_sweep(tmp_path)
    original_geometry, original_motion = sweep._motion_geometry, sweep._obstacle_motion
    geometry_calls, obstacle_calls = [], []

    def geometry(index):
        result = original_geometry(index)
        geometry_calls.append(result)
        return result

    def motion(obstacle, duration):
        result = original_motion(obstacle, duration)
        obstacle_calls.append(result)
        return result

    monkeypatch.setattr(sweep, "_motion_geometry", geometry)
    monkeypatch.setattr(sweep, "_obstacle_motion", motion)
    assert sweep.admit(measured, {"grip": .0005}, (handle,), .1)
    first = len(geometry_calls), len(obstacle_calls)
    placement = sweep.geometries[0].placement.copy()
    placement.translation[0] += .0001
    sweep.geometries[0].placement = placement
    moving = replace(handle, linear_velocity=handle.linear_velocity+np.array([.001, 0., 0.]))
    assert sweep.admit(measured, {"grip": .0005}, (moving,), .2)
    assert len(geometry_calls) == 2*first[0] and len(obstacle_calls) == 2*first[1]
    assert geometry_calls[first[0]][0] != geometry_calls[0][0]
    assert obstacle_calls[first[1]] > obstacle_calls[0]


def test_unused_permission_does_not_evaluate_invalid_obstacle_motion(tmp_path, monkeypatch):
    sweep, measured, handle = fixtures.make_sweep(tmp_path)
    allowed = fixtures.obstacle("allowed", (.006, 0., 0.), allowed=("jaw",))
    original = sweep._obstacle_motion
    checked = []

    def motion(obstacle, duration):
        checked.append(obstacle.name)
        if obstacle.name == "allowed":
            raise ValueError("an unused permission must not evaluate motion")
        return original(obstacle, duration)

    monkeypatch.setattr(sweep, "_obstacle_motion", motion)
    assert sweep.admit(measured, {"grip": .005}, (handle, allowed), .1)
    assert checked == ["handle"]*17
