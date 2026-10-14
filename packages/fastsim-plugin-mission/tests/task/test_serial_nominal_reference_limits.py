"""Frozen numerical references use the existing roundoff budget, never raw clipping."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_prepared_command as fixtures

from fastsim_plugin_mission.task.motions.door_execution import RevoluteDoorExecution

np = fixtures.np
pin = fixtures.pin
coal = fixtures.coal
Obstacle = fixtures.Obstacle
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller


@pytest.fixture
def numerical(tmp_path):
    from fastsim_wholebody_qp import RobotModel

    path = tmp_path / "nominal-limits.urdf"
    path.write_text('''<robot name="nominal"><link name="base"/><link name="arm"/><link name="tool"/>
      <link name="passive_tip"/>
      <joint name="arm_axis" type="revolute"><parent link="base"/><child link="arm"/><axis xyz="0 0 1"/>
        <limit lower="-1.5359" upper="1.5359" effort="10" velocity="1"/></joint>
      <joint name="continuous" type="continuous"><parent link="arm"/><child link="tool"/>
        <axis xyz="0 0 1"/><limit effort="10" velocity="1"/></joint>
      <joint name="passive" type="prismatic"><parent link="tool"/><child link="passive_tip"/>
        <axis xyz="1 0 0"/><limit lower="-.1" upper=".1" effort="0" velocity="1"/></joint></robot>''')
    robot = RobotModel(path, "tool")
    return SimpleNamespace(robot=robot, config=SimpleNamespace(dt=.1))


def reference(owner, positions, name, generated):
    robot = owner.robot
    values = {axis: 0. for axis in robot.independent}
    values.update(positions)
    q = robot.configuration(values)
    joint = robot.model.joints[robot.model.getJointId(name)]
    velocity = np.zeros(robot.model.nv)
    velocity[joint.idx_v] = (generated-values[name])/owner.config.dt
    nominal = RevoluteDoorExecution._nominal_reference(owner, q, velocity)
    return q, velocity, nominal


@pytest.mark.parametrize("sign", [-1., 1.])
def test_recorded_tiny_nominal_excursion_is_projected_to_the_original_bound(numerical, sign):
    start, generated = sign*1.5358999967575073, sign*1.5359000028140044
    q, velocity, nominal = reference(numerical, {"arm_axis": start}, "arm_axis", generated)
    joint = numerical.robot.model.joints[numerical.robot.model.getJointId("arm_axis")]
    original = pin.integrate(numerical.robot.model, q, velocity*numerical.config.dt)
    assert original[joint.idx_q] == generated
    assert abs(original[joint.idx_q])-1.5359 == pytest.approx(2.8140044e-9, abs=2e-16)
    assert nominal[joint.idx_q] == sign*1.5359
    assert numerical.robot.model.effortLimit[joint.idx_v] > 0.


@pytest.mark.parametrize("name", ["arm_axis", "passive"])
@pytest.mark.parametrize("sign", [-1., 1.])
@pytest.mark.parametrize("factor", [.999, 1.001])
def test_only_the_existing_roundoff_budget_can_project_active_or_passive_references(numerical, name, sign, factor):
    robot = numerical.robot
    joint = robot.model.joints[robot.model.getJointId(name)]
    bound = float(robot.model.upperPositionLimit[joint.idx_q])
    budget = float(32*np.finfo(np.float32).eps*max(1., bound))
    start, generated = sign*(bound-.001), sign*(bound+factor*budget)
    if factor < 1.:
        _, _, nominal = reference(numerical, {name: start}, name, generated)
        assert nominal[joint.idx_q] == sign*bound
    else:
        with pytest.raises(RuntimeError, match=r"nominal reference exceeds.*beyond roundoff"):
            reference(numerical, {name: start}, name, generated)
    if name == "passive":
        assert robot.model.effortLimit[joint.idx_v] == 0.


def test_continuous_coordinates_keep_the_exact_integrated_manifold_result(numerical):
    robot = numerical.robot
    q = robot.configuration({"arm_axis": 1.5358999967575073, "continuous": np.pi-.0003, "passive": .03})
    arm = robot.model.joints[robot.model.getJointId("arm_axis")]
    continuous = robot.model.joints[robot.model.getJointId("continuous")]
    passive = robot.model.joints[robot.model.getJointId("passive")]
    velocity = np.zeros(robot.model.nv)
    velocity[arm.idx_v] = (1.5359000028140044-q[arm.idx_q])/numerical.config.dt
    velocity[continuous.idx_v] = .006
    integrated = pin.integrate(robot.model, q, velocity*numerical.config.dt)
    nominal = RevoluteDoorExecution._nominal_reference(numerical, q, velocity)
    section = slice(continuous.idx_q, continuous.idx_q+continuous.nq)
    np.testing.assert_array_equal(nominal[section], integrated[section])
    assert pin.isNormalized(robot.model, nominal, 1e-12)
    assert nominal[passive.idx_q] == q[passive.idx_q]
    assert nominal[arm.idx_q] == 1.5359


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_nonfinite_prediction_is_rejected_without_fk_or_input_changes(numerical, value):
    robot = numerical.robot
    q = robot.configuration({"arm_axis": .1, "continuous": .2, "passive": .03})
    robot.update(q)
    before = tuple(pose.homogeneous.copy() for pose in robot.data.oMi)
    original = q.copy()
    velocity = np.zeros(robot.model.nv)
    velocity[robot.model.joints[robot.model.getJointId("arm_axis")].idx_v] = value
    with pytest.raises(ValueError, match=r"finite|configuration"):
        RevoluteDoorExecution._nominal_reference(numerical, q, velocity)
    np.testing.assert_array_equal(q, original)
    for expected, pose in zip(before, robot.data.oMi, strict=True):
        np.testing.assert_array_equal(expected, pose.homogeneous)


@pytest.fixture
def prepared_bound(controller, monkeypatch):
    execution, policy, observed, calls, _, velocities = controller
    robot = execution.robot
    left = robot.model.joints[robot.model.getJointId("left_x")]
    upper = float(robot.model.upperPositionLimit[left.idx_q])
    observed = replace(observed, timestamp=execution.config.dt,
                       positions={**observed.positions, "left_x": upper-3.2424927e-9})
    robot.update(robot.configuration(observed.positions))
    policy.phase = "release"
    policy.reference_world = observed.world_from_model.copy()
    policy.waiting_world = observed.world_from_model*robot.pose(policy.push.frame)
    policy.certified_angle = policy.stationary_angle = observed.measured_angle
    policy.door_stationary = True
    policy.release.start(observed)
    qw, qx, qy, qz = observed.secondary_goals[0].quaternion
    normal = (observed.world_from_model.rotation.T@pin.Quaternion(qw, qx, qy, qz).matrix())[:, 2]
    _, surface = policy._contact(observed.obstacles[0], normal, observed.hinge_pose, observed.hinge_axis, 1.)
    policy.region_point = observed.world_from_model.act(surface)
    previous = robot.configuration({**observed.positions, "left_x": upper-.001})
    execution.command_q = previous.copy()
    velocities[0][left.idx_v] = (upper+2.8140044e-9-observed.positions["left_x"])/execution.config.dt
    calculations, unloaded = [], []
    compute = execution._nominal_reference
    unload = policy.check_release_unload_command

    def calculate(q, velocity):
        result = compute(q, velocity)
        calculations.append(result.copy())
        return result

    def check_unload(state, raw, nominal, command, prior, obstacles):
        unloaded.append((raw.copy(), nominal.copy(), command.copy(), prior.copy()))
        return unload(state, raw, nominal, command, prior, obstacles)

    monkeypatch.setattr(execution, "_nominal_reference", calculate)
    monkeypatch.setattr(policy, "check_release_unload_command", check_unload)
    command = execution.step(observed)
    mappings = execution._prepared_revalidation_positions()
    assert mappings is not None and len(calculations) == len(unloaded) == 1
    assert calculations[0][left.idx_q] == upper == mappings[1]["left_x"]
    np.testing.assert_array_equal(calculations[0], unloaded[0][1])
    np.testing.assert_array_equal(unloaded[0][0], robot.configuration(observed.positions))
    np.testing.assert_array_equal(unloaded[0][3], previous)
    np.testing.assert_array_equal(unloaded[0][2], robot.configuration(mappings[0]))
    assert mappings[0]["left_x"] == command.positions["left_x"] < upper
    assert mappings[2]["left_x"] == upper-.001
    count = len(calls)

    def forbidden(*_args, **_kwargs):
        pytest.fail("C1 validation must not solve, integrate another nominal reference, or update policy")

    monkeypatch.setattr(execution.solver, "step", forbidden)
    monkeypatch.setattr(execution.solver, "reset", forbidden)
    monkeypatch.setattr(execution, "_nominal_reference", forbidden)
    monkeypatch.setattr(policy, "update", forbidden)
    return execution, policy, observed, mappings, command, previous, calls, count


def test_c0_and_c1_keep_one_legal_nominal_with_unchanged_physical_and_previous_references(prepared_bound):
    execution, policy, observed, mappings, command, _, calls, count = prepared_bound
    before = fixtures.history(policy)
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    retained = fixtures.revalidate(execution, fresh, mappings)
    assert retained.positions == command.positions
    assert execution._prepared_revalidation_positions() == mappings
    assert fixtures.history(policy) == before and len(calls) == count


@pytest.mark.parametrize("condition", ["raw_geometry", "carrier", "waiting", "angle", "changed_nominal"])
def test_legal_nominal_projection_cannot_bypass_fresh_raw_geometry_or_original_constraints(prepared_bound, condition):
    execution, policy, observed, mappings, _, _, calls, count = prepared_bound
    before = fixtures.history(policy)
    previous_command = execution.command_q.copy()
    fresh = replace(observed, timestamp=observed.timestamp+execution.config.dt)
    if condition == "raw_geometry":
        fresh = replace(fresh, positions={**fresh.positions, "grip": .040003})
        execution.robot.update(execution.robot.configuration(fresh.positions))
        pose = execution.robot.pose("finger").copy()
        direction = pose.rotation@np.array([0., 1., 0.])
        pose.translation += direction*(.004+.002-1e-6)
        blocker = Obstacle("raw_finger_rim", coal.Sphere(.001), pose)
        fresh = replace(fresh, obstacles=(*fresh.obstacles, blocker))
    elif condition == "carrier":
        fresh = replace(fresh, positions={**fresh.positions, "carrier_x": fresh.positions["carrier_x"]+.0021})
    elif condition == "waiting":
        fresh = replace(fresh, positions={**fresh.positions, "left_x": fresh.positions["left_x"]-.0021})
    elif condition == "angle":
        fresh = replace(fresh, measured_angle=fresh.measured_angle+2*execution._prepared_command.angular_room)
    else:
        mappings[1]["left_x"] += 2.8140044e-9
    with pytest.raises(RuntimeError):
        fixtures.revalidate(execution, fresh, mappings)
    assert len(calls) == count and fixtures.history(policy) == before
    np.testing.assert_array_equal(execution.command_q, previous_command)
