import numpy as np
import pytest
from fastsim_plugin_mission.task.motions.full_door_trajectory import smooth_progress
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import (
    WholeBodyQPConfig,
)


def test_global_time_law_has_no_internal_stops():
    u = np.linspace(0, 1, 601)
    s = smooth_progress(u)
    assert s[0] == 0 and s[-1] == 1
    assert np.all(np.diff(s) > 0)
    # Analytic first and second derivatives are zero only at endpoints.
    speed = 30 * u**2 * (1 - u) ** 2
    acceleration = 60 * u * (1 - u) * (1 - 2 * u)
    assert speed[0] == speed[-1] == acceleration[0] == acceleration[-1] == 0
    assert np.all(speed[1:-1] > 0)


@pytest.mark.parametrize("value", [-1, float("nan"), float("inf"), True, 121])
def test_invalid_duration(value):
    with pytest.raises(ValueError):
        WholeBodyQPConfig("robot.urdf", "tool", full_trajectory_duration_s=value)


def test_modes_exclusive():
    with pytest.raises(ValueError):
        WholeBodyQPConfig(
            "robot.urdf",
            "tool",
            full_trajectory_duration_s=20,
            pipelined_execution=True,
        )


@pytest.mark.parametrize("value", [4, 242, True, 5.5])
def test_invalid_knots(value):
    with pytest.raises(ValueError):
        WholeBodyQPConfig("robot.urdf", "tool", full_trajectory_knots=value)



from tests.task.test_single_grasp_door import single_grasp


@pytest.mark.parametrize('angle,valid',[(.001,True),(.8,False)])
def test_iteration_budget_defers_to_dense_validation_without_velocity_gate(single_grasp,monkeypatch,angle,valid):
    from dataclasses import replace
    import coal
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle
    from fastsim_plugin_mission.task.motions import full_door_trajectory as module
    _,execution,state,_=single_grasp
    execution.config=replace(execution.config,full_trajectory_knots=5,full_trajectory_duration_s=20.)
    execution.motion=replace(execution.motion,door=replace(execution.motion.door,target_angle_rad=angle))
    obstacles=tuple(Obstacle(shape=coal.Sphere(.1),pose=pin.SE3(np.eye(3),np.array([x,50.,0.])),
                            linear_velocity=np.array([.002,0.,0.]),name=name)
                    for x,name in [(50.,'door-shape'),(60.,'settling-box')])
    state=replace(state,obstacles=obstacles)
    monkeypatch.setattr(module,'bounded_collision_step',lambda P,g,*a:(np.zeros(len(g)),None))
    if valid:
        plan=module.build_full_door_plan(execution,state,('door-shape',),1/30,{})
        assert plan.diagnostics['sqp_iterations_by_phase']['nominal']==80
        assert plan.diagnostics['convergence_validation_candidates']
        assert plan.diagnostics['max_grasp_rotation_residual_rad']>.00002
        assert plan.diagnostics['max_grasp_rotation_residual_rad']<execution.config.alignment_tolerance_rad
        assert plan.diagnostics['collision_samples']>1000
    else:
        with pytest.raises(RuntimeError,match='whole trajectory grasp residual'):
            module.build_full_door_plan(execution,state,('door-shape',),1/30,{})


def test_full_path_freezes_scene_once_without_changing_input(request, monkeypatch):
    from dataclasses import replace

    import coal
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    from fastsim_plugin_mission.task.motions import full_door_trajectory as module

    _, execution, state, _ = request.getfixturevalue("single_grasp")
    execution.config = replace(execution.config, full_trajectory_knots=5, full_trajectory_duration_s=1.)
    execution.motion = replace(execution.motion, door=replace(execution.motion.door, target_angle_rad=.001))
    obstacles = tuple(Obstacle(name=name, shape=coal.Sphere(.1),
                               pose=pin.SE3(np.eye(3), np.array([x, 50., 0.])),
                               linear_velocity=np.array([.002, 0., 0.]))
                      for name, x in [('door-shape', 50.), ('static', 60.)])
    state = replace(state, obstacles=obstacles)
    replaced = []
    def counted(value, **changes):
        replaced.append(value)
        return replace(value, **changes)
    monkeypatch.setattr(module, 'replace', counted)
    plan = module.build_full_door_plan(execution, state, ('door-shape',), 1/30, {})
    assert plan.diagnostics['collision_samples'] >= 61
    assert len(replaced) == len(obstacles)
    for obstacle in obstacles:
        np.testing.assert_array_equal(obstacle.linear_velocity, [.002, 0., 0.])
