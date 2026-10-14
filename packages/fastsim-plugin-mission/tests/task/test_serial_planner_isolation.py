"""Look-ahead cannot reset live QP history or bypass admitted motion limits."""

from dataclasses import replace

import pytest
from tests.task.test_geometric_door_handoff import release_scene as _release_scene_fixture
from tests.task.test_geometric_door_handoff import scene as _scene_fixture
from tests.task.test_revolute_door_motion import start_door
from tests.task.test_serial_handoff import serial_scene as _serial_scene_fixture

from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution

scene = _scene_fixture
release_scene = _release_scene_fixture
serial_scene = _serial_scene_fixture


@pytest.mark.parametrize("block_geometry", [False, True])
def test_rejected_preflight_never_resets_live_session(serial_scene, monkeypatch, block_geometry):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    backend, motion, observed = serial_scene
    execution = start_door(backend, motion)
    try:
        execution.step(observed)
        policy = execution.handoff

        def reset_live_is_a_bug(**kwargs):
            pytest.fail("Look-ahead reset the active measured-state controller")

        monkeypatch.setattr(execution.solver, "reset", reset_live_is_a_bug)
        plan_calls = []
        original_plan = policy.planner.plan

        def record_plan(*args, **kwargs):
            plan_calls.append(1)
            return original_plan(*args, **kwargs)

        monkeypatch.setattr(policy.planner, "plan", record_plan)
        # A clear inside endpoint requires Z motion absent from this two-X-axis
        # robot, so geometric admission reaches a genuine kinematic rejection.
        panel = replace(observed.obstacles[0], pose=pin.SE3(np.eye(3), np.array([0., 1., -.075])))
        obstacles = (panel, *observed.obstacles[1:])
        if block_geometry:
            # No route even leaves the measured tool pose. This must still
            # restore speculative state without resetting live warm starts.
            wall = Obstacle("sealed_aperture", coal.Box(5., 5., 5.), pin.SE3.Identity())
            obstacles = (*obstacles, wall)
        admitted = policy._plan_entry(
            observed, panel, np.array([0., 0., 1.]), observed.hinge_pose,
            observed.hinge_axis, 1., backend._robot.pose(policy.pull.frame), obstacles,
        )
        assert not admitted
        if block_geometry:
            assert not plan_calls
            assert policy.plan_status == "no_clear_tool_route"
        else:
            assert plan_calls, "The numerical rejection branch must actually be exercised"
            assert policy.plan_status.startswith("withdrawal_")
        # A normal next live command must remain usable after either rejection.
        command = execution.step(replace(observed, timestamp=.02))
        assert not command.done and command.phase == "pull"
    finally:
        execution.close()


@pytest.mark.parametrize("limit", [.01, .025])
def test_preflight_path_obeys_explicit_motion_velocity_limit(serial_scene, limit):
    import numpy as np

    backend, motion, observed = serial_scene
    execution = RevoluteDoorExecution(
        backend.config, motion, backend._robot, backend.start(), backend._solver_config,
        planning_velocity_limits={"left_x": limit},
    )
    try:
        execution.step(observed)
        planner = execution.handoff.planner
        robot = backend._robot
        q = robot.configuration(observed.positions)
        robot.update(q)
        target = robot.pose("left")
        target.translation[0] += .03
        result = planner.plan(q, ({"left": target},), (), {"grip": 0., "right_x": 0.})
        assert result.success, result.status
        positions = np.array([robot.positions(item)["left_x"] for item in result.configurations])
        velocities = np.diff(positions) / backend.config.dt
        assert len(velocities) > 1 and positions[-1] - positions[0] > .025
        # The native OSQP solve uses 1e-5 absolute/relative feasibility tolerances.
        assert np.max(np.abs(velocities)) <= limit + 1e-5
        # This is a measured path constraint, not an assertion about a copied
        # configuration dictionary or a solver's private speed array.
        assert result.duration_s >= (positions[-1] - positions[0]) / limit - 1e-7
    finally:
        execution.close()


@pytest.mark.parametrize("failure", [False, True])
def test_closing_or_failing_motion_closes_owned_preflight_backend(serial_scene, failure):
    backend, motion, observed = serial_scene
    execution = start_door(backend, motion)
    try:
        execution.step(observed)
        planning = execution._planning_backend
        planning_session = execution.handoff.planner.execution
        if failure:
            with pytest.raises((ValueError, RuntimeError), match=r"fresh|timestamp|time"):
                execution.step(replace(observed, timestamp=-.01))
        else:
            execution.close()
        with pytest.raises(RuntimeError, match="backend is closed"):
            planning.start()
        with pytest.raises(RuntimeError, match="execution is closed"):
            planning_session.reset(posture=backend._robot.configuration(observed.positions))
        # The motion owns the speculative backend but only a session on the
        # shared live backend, which remains available to subsequent motions.
        following = backend.start()
        following.close()
    finally:
        execution.close()


@pytest.mark.parametrize("preflight", ["numerical", "geometry"])
def test_planning_requires_fresh_capture_before_live_step_without_resetting_or_advancing(
    serial_scene, monkeypatch, preflight,
):
    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle

    from fastsim_plugin_mission.task.motions.door_execution import DoorRevalidationRequired

    backend, motion, observed = serial_scene
    numerical = backend.start()
    initial = {**observed.positions, "right_x": .001}
    execution = RevoluteDoorExecution(
        backend.config, motion, backend._robot, numerical, backend._solver_config,
        initial_command_positions=initial, revalidate_after_planning=True,
    )
    live_steps, live_resets, plans = [], [], []
    original_step, original_reset = numerical.step, numerical.reset

    def live_step(problem):
        live_steps.append(problem)
        return original_step(problem)

    def live_reset(**kwargs):
        live_resets.append(kwargs)
        return original_reset(**kwargs)

    monkeypatch.setattr(numerical, "step", live_step)
    monkeypatch.setattr(numerical, "reset", live_reset)
    policy = execution.handoff

    def plan_once(state, _goal, current, _axis, _hinge, _delta, **kwargs):
        # The scheduling stub preserves the real policy's capture timestamp,
        # which the host confirms before discarding a planning-only result.
        policy.last_time = state.timestamp
        policy.frame_targets = {policy.push.frame: backend._robot.pose(policy.push.frame)}
        if not plans:
            # Only scheduling is stubbed: exercise actual numerical planning
            # or actual geometric rejection, including their lifecycle counters.
            if preflight == "geometry":
                blocker = Obstacle("sealed_aperture", coal.Box(5., 5., 5.), pin.SE3.Identity())
                result = policy._plan_entry(
                    state, state.obstacles[0], np.array([0., 0., 1.]), state.hinge_pose,
                    state.hinge_axis, 1., current, (*state.obstacles, blocker),
                )
                assert not result and policy.plan_status == "no_clear_tool_route"
                assert policy.planner.planning_runs == 0
            else:
                result = policy.planner.plan(
                    backend._robot.configuration(state.positions),
                    ({policy.pull.frame: current, **policy.frame_targets},),
                    state.obstacles, policy.held_positions,
                )
            plans.append(result)
        return None, (), state.obstacles

    monkeypatch.setattr(policy, "update", plan_once)
    try:
        with pytest.raises(DoorRevalidationRequired):
            execution.step(observed)
        assert plans and not live_steps
        assert len(live_resets) == 1  # Initial posture only.
        assert not execution.closed and not numerical.closed
        np.testing.assert_array_equal(execution.command_q, backend._robot.configuration(initial))
        command = execution.step(replace(observed, timestamp=.1))
        assert not command.done and command.phase == "pull"
        assert len(live_steps) == len(plans) == len(live_resets) == 1
        assert not execution.closed
    finally:
        execution.close()
