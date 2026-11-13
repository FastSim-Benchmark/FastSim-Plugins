"""A monitoring projection preserves measured guards without a full QP scene."""

from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest

from fastsim_plugin_mission.plugin import PluginContractError
from fastsim_plugin_mission.task.motions.single_grasp_acceptance import SingleGraspMonitor, SingleGraspObservation
from tests.plugin import test_wholebody_geometry as fixtures

coherent_door_capture = fixtures.coherent_door_capture


@pytest.fixture
def single_capture(coherent_door_capture):
    capture, view, far = coherent_door_capture
    motion = replace(capture.motion, handoff=None, secondary_ee=None, secondary_frame=None)
    capture.begin_motion(replace(motion, door=replace(motion.door, target_angle_rad=0.0)), ())
    return capture, view, far


def test_projection_matches_full_contact_inputs_and_preserves_full_scene(single_capture, monkeypatch):
    capture, view, far = single_capture
    full = capture.state(view)
    swept = capture.swept_obstacle_names
    calls = []
    original = capture._obstacle_parts

    def parts(entry, *args):
        calls.append(entry.geometry_id)
        return original(entry, *args)

    monkeypatch.setattr(capture, "_obstacle_parts", parts)
    observation = capture.grasp_observation(view)
    assert isinstance(observation, SingleGraspObservation)
    assert not hasattr(observation, "obstacles")
    assert observation.positions == full.positions
    assert observation.timestamp == full.timestamp
    assert observation.measured_angle == full.measured_angle
    for name in ["world_from_model", "hinge_pose", "door_pose"]:
        np.testing.assert_array_equal(getattr(observation, name).homogeneous, getattr(full, name).homogeneous)
    np.testing.assert_array_equal(observation.hinge_axis, full.hinge_axis)
    assert calls == [capture.motion.contact.geometry]
    expected = [o for o in full.obstacles if o.name == capture.motion.contact.geometry]
    assert len(expected) == len(observation.contact_obstacles) == 1
    actual = observation.contact_obstacles[0]
    assert actual.shape is expected[0].shape
    np.testing.assert_array_equal(actual.pose.homogeneous, expected[0].pose.homogeneous)
    assert actual.allowed_frames == expected[0].allowed_frames
    assert capture.swept_obstacle_names == swept
    assert far in {o.name for o in capture.state(view).obstacles}


@pytest.mark.parametrize(
    "failure", ["generation", "missing_far_pose", "moving_far_without_twist", "root_drift", "nonfinite_far_pose"]
)
def test_projection_keeps_capture_and_noncontact_scene_checks(single_capture, failure):
    from fastsim.api.geometry import GeometryMotionClass

    capture, view, far = single_capture
    capture.state(view)
    if failure == "generation":
        view.generation += 1
    elif failure == "missing_far_pose":
        view.geometry_transforms.transforms = tuple(
            t for t in view.geometry_transforms.transforms if t.geometry_id != far
        )
    elif failure == "moving_far_without_twist":
        next(e for e in capture.entries if e.geometry_id == far).motion_class = GeometryMotionClass.DYNAMIC
    elif failure == "nonfinite_far_pose":
        transform = next(t for t in view.geometry_transforms.transforms if t.geometry_id == far)
        transform.world_pose = SimpleNamespace(
            frame_id="world", xyz_m=(float("nan"), 0.0, 0.0), quat_xyzw=(0.0, 0.0, 0.0, 1.0)
        )
    else:
        ref = next(s for s in view.scene_state.link_states if s.link_id == "robot-base")
        ref.pose = SimpleNamespace(frame_id="world", xyz_m=(10.1, -2.0, 0.0), quat_xyzw=(0.0, 0.0, 0.0, 1.0))
    with pytest.raises(PluginContractError):
        capture.grasp_observation(view)


def test_projection_rejects_handoff_mode(coherent_door_capture):
    capture, view, _ = coherent_door_capture
    with pytest.raises(PluginContractError, match="one retained grasp"):
        capture.grasp_observation(view)


def test_projected_monitor_matches_full_monitor_and_keeps_freshness_and_contact_loss(single_capture):
    capture, view, _ = single_capture
    basis = capture.state(view)
    execution = SimpleNamespace(
        robot=capture.robot,
        config=capture.config,
        motion=capture.motion,
        _captured_model_positions=lambda s: (dict(s.positions), {}, {}),
    )
    full_monitor = SingleGraspMonitor(execution, basis)
    grasp_monitor = SingleGraspMonitor(execution, basis)
    for monitor in [full_monitor, grasp_monitor]:
        monitor.witness.observe = lambda _: {"established": True, "retained": True}
    for t in [1.1, 1.1, 1.3, 1.7]:
        view.observation_ref.sim_time_s = t
        full = capture.state(view)
        projected = capture.grasp_observation(view)
        assert full_monitor.observe(full) == grasp_monitor.observe_grasp(projected)
    assert full_monitor.last["terminal_ready"] and grasp_monitor.last["terminal_ready"]
    grasp_monitor.witness.observe = lambda _: {"established": True, "retained": False}
    view.observation_ref.sim_time_s = 1.8
    with pytest.raises(RuntimeError, match="lost established opposing"):
        grasp_monitor.observe_grasp(capture.grasp_observation(view))
