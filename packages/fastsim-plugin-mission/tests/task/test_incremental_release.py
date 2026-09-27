"""Whole-tool release certificates from actual collision distance queries."""

from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.motions.incremental_release import IncrementalRelease
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import EffectorPreset, WholeBodyQPConfig


@pytest.fixture
def scene(tmp_path):
    pytest.importorskip("fastsim_wholebody_qp")
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle
    from fastsim_wholebody_qp.model import RobotModel

    path = tmp_path / "release.urdf"
    path.write_text("""<robot name="release"><link name="base"/>
    <link name="carrier"><collision><origin xyz="0.04 0 -0.04"/>
      <geometry><sphere radius="0.02"/></geometry></collision></link>
    <link name="palm"><collision><origin xyz="0.04 0 0"/>
      <geometry><sphere radius="0.008"/></geometry></collision></link>
    <link name="tool"/>
    <link name="jaw_a"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
    <link name="jaw_b"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
    <joint name="carrier_x" type="prismatic"><parent link="base"/><child link="carrier"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    <joint name="wrist_x" type="prismatic"><parent link="carrier"/><child link="palm"/>
      <axis xyz="1 0 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    <joint name="tool_fixed" type="fixed"><parent link="palm"/><child link="tool"/></joint>
    <joint name="grip" type="prismatic"><parent link="palm"/><child link="jaw_a"/>
      <origin xyz="0 0.006 0"/><axis xyz="0 1 0"/>
      <limit lower="0" upper="0.04" effort="10" velocity="0.1"/></joint>
    <joint name="opposed" type="prismatic"><parent link="palm"/><child link="jaw_b"/>
      <origin xyz="0 -0.006 0"/><axis xyz="0 1 0"/><mimic joint="grip" multiplier="-1"/>
      <limit lower="-0.04" upper="0" effort="10" velocity="0.1"/></joint>
    </robot>""")
    config = WholeBodyQPConfig(str(path), "tool", safe_distance=.002)
    pull = EffectorPreset("tool", ("jaw_a", "jaw_b"), open_joints={"grip": .04})
    robot = RobotModel(path, "tool")
    motion = SimpleNamespace(contact=SimpleNamespace(geometry="handle"))
    handle = Obstacle("handle", coal.Sphere(.003), pin.SE3.Identity(),
                      allowed_frames=frozenset(("jaw_a", "jaw_b", "palm")))
    observed = SimpleNamespace(timestamp=0., positions={"carrier_x": 0., "wrist_x": 0., "grip": 0.})
    release = IncrementalRelease(config, motion, robot, pull)
    release.start(observed)
    return release, observed, handle, np.array([0., 0., -.08])


def measured(state, *, time=.02, grip=None):
    positions = dict(state.positions)
    if grip is not None:
        positions["grip"] = grip
    return SimpleNamespace(timestamp=time, positions=positions)


def blocker(name, center, *, radius=.003, allowed_frames=()):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    return Obstacle(name, coal.Sphere(radius), pin.SE3(np.eye(3), np.array(center)),
                    allowed_frames=frozenset(allowed_frames))


def test_partial_measured_opening_clears_both_fingers_without_full_aperture(scene):
    release, state, handle, withdrawal = scene
    assert not release.update(state, (handle,), withdrawal)
    assert release.targets == {"grip": pytest.approx(.0005)}
    assert not release.update(measured(state, grip=.0005), (handle,), withdrawal)
    assert release.targets == {"grip": pytest.approx(.001)}
    assert release.update(measured(state, time=.04, grip=.0025), (handle,), withdrawal)
    assert release.handle_clearance == pytest.approx(.0025)
    assert release.path_clear and not release.targets


def test_commanded_opening_is_not_measured_release_and_cannot_accumulate(scene):
    release, state, handle, withdrawal = scene
    for step in range(5):
        assert not release.update(measured(state, time=step * .02), (handle,), withdrawal)
        assert release.targets == {"grip": pytest.approx(.0005)}
    assert release.progress_time == 0.
    assert release.handle_clearance == pytest.approx(0.)


def test_palm_blocked_in_middle_of_exit_rejects_clear_endpoints(scene):
    release, state, handle, withdrawal = scene
    obstacle = blocker("shelf_edge", (.04, 0., -.04))
    assert not release.update(measured(state, grip=.003), (handle, obstacle), withdrawal)
    assert release.handle_clearance > release.config.safe_distance
    assert release.other_clearance > release.config.safe_distance
    assert not release.path_clear
    # Ancestor carrier geometry is not dragged along with the terminal hand.
    frames = {release.robot.model.frames[item.parentFrame].name for item in release.geometry}
    assert frames == {"palm", "jaw_a", "jaw_b"}


def test_nonhandle_finger_exit_obstacle_is_not_ignored(scene):
    release, state, handle, withdrawal = scene
    obstacle = blocker("door_rim", (0., .009, -.04))
    assert not release.update(measured(state, grip=.003), (handle, obstacle), withdrawal)
    assert release.other_clearance > release.config.safe_distance
    assert not release.path_clear


def test_only_explicit_nonhandle_pair_exemption_is_honored(scene):
    release, state, handle, withdrawal = scene
    obstacle = blocker("shelf_edge", (.04, 0., -.04), allowed_frames=("palm",))
    assert release.update(measured(state, grip=.003), (handle, obstacle), withdrawal)
    assert release.path_clear
    # The same exemption never hides the captured handle during release.
    handle = blocker("handle", (0., .009, -.04), allowed_frames=("jaw_a", "jaw_b", "palm"))
    assert not release.update(measured(state, time=.04, grip=.003), (handle,), withdrawal)
    assert not release.path_clear


def test_pose_correction_pauses_jaw_and_is_bounded_by_handle_room(scene):
    import numpy as np

    release, state, handle, withdrawal = scene
    obstacle = blocker("rim", (0., .0165, 0.))
    assert not release.update(measured(state, grip=.003), (handle, obstacle), withdrawal)
    assert release.other_clearance < release.config.safe_distance
    assert not release.targets
    assert 0 < np.linalg.norm(release.pose_offset) <= release.config.alignment_tolerance_m
    assert np.linalg.norm(release.pose_offset) <= release.handle_clearance - release.config.safe_distance + 1e-12
    assert release.pose_offset[1] < 0


def test_shared_robot_and_measurement_have_no_speculative_side_effects(scene):
    import numpy as np

    release, state, handle, withdrawal = scene
    before = [pose.copy() for pose in release.robot.data.oMi]
    positions = dict(state.positions)
    assert release.update(measured(state, grip=.003), (handle,), withdrawal)
    for first, second in zip(before, release.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(first.homogeneous, second.homogeneous)
    assert state.positions == positions
    assert handle.allowed_frames == frozenset(("jaw_a", "jaw_b", "palm"))


def test_already_open_start_requires_fresh_evidence(scene):
    release, state, handle, withdrawal = scene
    opened = measured(state, time=1., grip=.003)
    release.start(opened)
    assert not release.update(opened, (handle,), withdrawal)
    assert release.path_clear
    assert release.update(measured(opened, time=1.02), (handle,), withdrawal)


@pytest.mark.parametrize("time", [0., -.1, float("nan")])
def test_stale_or_invalid_measurement_is_rejected(scene, time):
    release, state, handle, withdrawal = scene
    release.update(state, (handle,), withdrawal)
    with pytest.raises(ValueError, match="fresh measured state"):
        release.update(measured(state, time=time), (handle,), withdrawal)


@pytest.mark.parametrize("obstacles", [(), ("duplicate",)])
def test_missing_or_ambiguous_handle_never_uses_joint_limit_as_success(scene, obstacles):
    release, state, handle, withdrawal = scene
    obstacles = () if not obstacles else (handle, handle)
    with pytest.raises(ValueError, match="exactly one captured handle"):
        release.update(measured(state, grip=.04), obstacles, withdrawal)


@pytest.mark.parametrize("aperture", [.04, .041])
def test_gripper_limit_never_overrides_handle_collision_or_commands_reclosure(scene, aperture):
    release, state, _, withdrawal = scene
    handle = blocker("handle", (0., aperture + .006, 0.))
    assert not release.update(measured(state, grip=aperture), (handle,), withdrawal)
    assert not release.targets and not release.path_clear


@pytest.mark.parametrize("withdrawal", [(0., 0.), (0., float("inf"), 0.)])
def test_invalid_withdrawal_is_rejected(scene, withdrawal):
    release, state, handle, _ = scene
    with pytest.raises(ValueError, match="finite 3-vector"):
        release.update(state, (handle,), withdrawal)


def test_zero_length_exit_still_requires_actual_clearance(scene):
    release, state, handle, _ = scene
    assert not release.update(state, (handle,), (0., 0., 0.))
    assert release.update(measured(state, grip=.003), (handle,), (0., 0., 0.))


@pytest.mark.parametrize("frame,joints", [("base", {"grip": .04}), ("tool", {"carrier_x": .04}),
                                          ("tool", {"wrist_x": .04}), ("tool", {"opposed": -.04})])
def test_release_cannot_actuate_carrier_or_mimic_joints(scene, frame, joints):
    release, _, _, _ = scene
    pull = replace(release.pull, frame=frame, open_joints=joints)
    with pytest.raises(ValueError):
        IncrementalRelease(release.config, release.motion, release.robot, pull)
