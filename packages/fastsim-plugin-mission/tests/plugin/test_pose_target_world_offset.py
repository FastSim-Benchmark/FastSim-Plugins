"""Captured world translation is shared by the live Lula and cuRobo paths."""

import math
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.scene import Pose as ScenePose
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource
from fastsim_plugin_mission.task.unisolver import FrameId, Pose, RobotRootState, Transform
from tests.plugin.test_logical_payload_pose import _fixture


@pytest.mark.parametrize('angle', [.3, -.4, 1.2])
def test_actual_lula_live_object_root_and_attachment_chain_keep_world_delta(angle):
    plugin, target, planning, motion, _ = _fixture()
    # Perturb object XY, settling and roll; tool pose stays the measured state.
    object_pose = ScenePose('world', (1.002, 1.999, 2.997),
                            (math.sin(angle/2), 0., 0., math.cos(angle/2)))
    planning.scene_state.entity_states = (
        SimpleNamespace(entity_id='cup', pose=object_pose),
        SimpleNamespace(entity_id='robot', pose=ScenePose('world', (0., 0., 0.), (0., 0., 0., 1.))),
    )
    root = PoseEntry('live-root', (0., 0., 0.), (1., 0., 0., 0.))
    motion = replace(motion, target=replace(motion.target,
        pose=PoseConfig(PoseSource.INLINE, PoseFrame.OBJECT, (root,), object='cup'),
        world_offset_m=(0., 0., .02)))
    frame = FrameId.world()
    goals = plugin._captured_lula_pose_goals(planning, SimpleNamespace(), target,
        motion, (root,), frame, RobotRootState('robot', Pose(frame, (0., 0., 0.), (1., 0., 0., 0.))))
    goal = goals[0].poses['tcp']
    assert goal.position == pytest.approx((1., 3., 3.22), abs=1e-12)
    assert goal.quaternion == pytest.approx((0., 0., 0., 1.), abs=1e-12)


def test_curobo_and_lula_share_same_world_offset_chain_owner():
    plugin, target, planning, motion, _ = _fixture()
    motion = replace(motion, target=replace(motion.target, world_offset_m=(.01, -.02, .03)))
    root = Transform((4., 5., 6.))
    transformed, = plugin._apply_pose_target_trans(planning, target, motion, (root,))
    ordinary, = plugin._apply_pose_target_trans(planning, target,
        replace(motion, target=replace(motion.target, world_offset_m=(0., 0., 0.))), (root,))
    expected = tuple(x+d for x, d in zip(ordinary.position, (.01, -.02, .03), strict=True))
    assert transformed.position == pytest.approx(expected, abs=1e-12)
    assert transformed.quaternion == pytest.approx(ordinary.quaternion, abs=1e-12)
