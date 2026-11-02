"""Native mobile Lula timing with a rotated world and fixed nonzero yaw."""
import math
import os
from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.captured_limits import captured_lula_limits
from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.unisolver.arm import EndEffectorGoal, FkRequest, PlanStatus, PosePlanRequest
from fastsim_plugin_mission.task.unisolver.core import FrameId, JointState, MotionConfiguration, Pose, RobotRootState


@pytest.mark.skipif(not os.environ.get('FASTSIM_TEST_FIXED_MODEL_NATIVE'), reason='requires native Lula')
@pytest.mark.parametrize('physical_yaw', [1.3, -5.295729160308838, 5.295729160308838])
def test_mobile_xy_native_trajectory_and_position_mode_switch(tmp_path, physical_yaw):
    from fastsim_plugin_mission.task.unisolver.backends.lula import LulaBackend, LulaConfig

    names = ('x', 'y', 'yaw', 'arm')
    links = ('world', 'x_link', 'y_link', 'base', 'tool')
    axes = ('1 0 0', '0 1 0', '0 0 1', '0 0 1')
    path = tmp_path / 'mobile.urdf'
    xml = '<robot name="mobile">' + ''.join(f'<link name="{name}"/>' for name in links)
    for i, name in enumerate(names):
        kind = 'revolute' if name == 'yaw' else 'prismatic'
        bound = 3.14 if name == 'yaw' else 1.0
        xml += (f'<joint name="{name}" type="{kind}"><parent link="{links[i]}"/>'
                f'<child link="{links[i+1]}"/><axis xyz="{axes[i]}"/>'
                f'<limit lower="{-bound}" upper="{bound}" velocity=".5" effort="10"/></joint>')
    path.write_text(xml + '</robot>')
    config = LulaConfig(None, path, 'tool', robot_root_frame='world', tool_frames=('tool',),
                        robot_description={'api_version': 1.0, 'cspace': list(names),
                                           'default_q': [0., 0., 1.3, .8],
                                           'acceleration_limits': [1.] * 4, 'jerk_limits': [4.] * 4,
                                           'cspace_to_urdf_rules': [], 'collision_spheres': []},
                        joint_weights=dict.fromkeys(names, 1.), cspace_velocity_limits=(.3,) * 4,
                        cspace_acceleration_limits=(1.,) * 4, cspace_jerk_limits=(4.,) * 4)
    backend = LulaBackend.from_model(config)
    try:
        physical = JointState('mobile', FrameId.world(), names, (.2, -.3, physical_yaw, .8))
        state, anchor = MissionPlugin._translate_lula_carrier_state(physical, names[:3], ('yaw',))
        yaw = state.position[2]
        root = RobotRootState('mobile', Pose(state.frame_id, (3., -2., .4),
                                            (math.cos(.3), 0., 0., math.sin(.3))))
        endpoint = replace(state, position=(.03, -.02, yaw, .88))
        goal = backend.solve_fk(FkRequest(endpoint, ('tool',), root)).end_effector_pose
        request = PosePlanRequest(state, (EndEffectorGoal({'tool': goal}),), robot_root=root)
        ordinary = MotionConfiguration(held_positions={'yaw': yaw}, position_bounds={'arm': (-.85, .85)})
        target = SimpleNamespace(joint_ids=names, positions=physical.position,
                                 position_units=('m', 'm', 'rad', 'm'),
                                 lower_limits=(-10., -10., -math.tau, -1.),
                                 upper_limits=(10., 10., math.tau, 1.))
        ordinary = captured_lula_limits(ordinary, target, dict(zip(names, target.position_units, strict=True)),
                                        names[:3], translation_anchor=anchor)
        backend.configure_motion(ordinary)
        assert backend.plan_to_pose(request).status is not PlanStatus.SUCCESS
        backend.configure_motion(replace(ordinary, position_bounds={**ordinary.position_bounds, 'arm': (-.9, .9)}))
        result = backend.plan_to_pose(request)
        assert result.status is PlanStatus.SUCCESS, result
        trajectory = result.trajectory
        assert trajectory is not None
        assert trajectory.position[-1] == pytest.approx(endpoint.position, abs=.002)
        for row in trajectory.position:
            assert row[2] == pytest.approx(yaw, abs=1e-10)
            assert -.9 <= row[3] <= .9
        for row in trajectory.velocity:
            assert max(abs(v) for v in row) <= .30001
        restored = MissionPlugin._restore_planar_base_trajectory(trajectory, anchor)
        assert all(row[2] == pytest.approx(physical_yaw, abs=1e-10) for row in restored.position)
        backend.configure_motion(ordinary)
        assert backend.plan_to_pose(request).status is not PlanStatus.SUCCESS
    finally:
        backend.close()
