"""Panel sliding is different from losing the unilateral contact."""

from types import SimpleNamespace as NS

import pytest
from tests.task.test_revolute_door_motion import document

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import decode_motion, encode_motion


@pytest.fixture
def push_scene():
    coal = pytest.importorskip("coal")
    pin = pytest.importorskip("pinocchio")
    np = pytest.importorskip("numpy")
    from fastsim_wholebody_qp import Obstacle

    from fastsim_plugin_mission.task.motions.push_contact import PanelPushContact

    robot = NS(
        model=NS(frames=[NS(name="finger")]),
        geometry=NS(geometryObjects=[NS(parentFrame=0, parentJoint=0, placement=pin.SE3.Identity(),
                                       geometry=coal.Box(.02, .02, .02))]),
        data=NS(oMi=[pin.SE3(np.eye(3), np.array([-.021, .5, 0.]))]),
    )
    panel = Obstacle("panel", coal.Box(.02, 2., 1.), pin.SE3.Identity())
    witness = PanelPushContact(robot, NS(geometry="panel", robot_frames=("finger",)), .002)
    return robot, panel, witness, pin.SE3.Identity(), np.array([0., 0., 1.])


def test_push_roundtrip_and_default_grasp():
    data = document()
    assert decode_motion(data, "$").contact.mode == "grasp"
    data["contact"]["mode"] = "push"
    motion = decode_motion(data, "$")
    assert decode_motion(encode_motion(motion), "$") == motion


@pytest.mark.parametrize("mode", [None, "", "slide", True, 1])
def test_invalid_push_mode(mode):
    data = document()
    data["contact"]["mode"] = mode
    with pytest.raises(ConfigurationError):
        decode_motion(data, "$")


def test_surface_sliding_retains_push_contact(push_scene):
    robot, panel, witness, hinge, axis = push_scene
    witness.observe((panel,), hinge, axis, -1.)
    robot.data.oMi[0].translation[1] += .1
    point, surface = witness.observe((panel,), hinge, axis, -1.)
    assert abs(point[0] - surface[0]) == pytest.approx(.001)
    assert witness.diagnostics["gap_m"] == pytest.approx(.001)


@pytest.mark.parametrize("offset,message", [(-.01, "lost contact"), (.01, "penetration")])
def test_push_rejects_normal_separation_and_penetration(push_scene, offset, message):
    robot, panel, witness, hinge, axis = push_scene
    witness.observe((panel,), hinge, axis, -1.)
    robot.data.oMi[0].translation[0] += offset
    with pytest.raises(RuntimeError, match=message):
        witness.observe((panel,), hinge, axis, -1.)


def test_push_rejects_wrong_side_and_missing_panel(push_scene):
    _, panel, witness, hinge, axis = push_scene
    with pytest.raises(RuntimeError, match="requested direction"):
        witness.observe((panel,), hinge, axis, 1.)
    with pytest.raises(ValueError, match="exactly one"):
        witness.observe((), hinge, axis, -1.)


def test_execution_allows_panel_sliding_but_still_checks_contact(tmp_path):
    from dataclasses import replace

    import coal
    import numpy as np
    import pinocchio as pin
    from fastsim_wholebody_qp import Obstacle
    from tests.task.test_revolute_door_motion import start_door, state

    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
    from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

    path = tmp_path / "pusher.urdf"
    path.write_text('''<robot name="pusher"><link name="base"/><link name="carrier"/>
      <link name="right"><collision><geometry><sphere radius="0.01"/></geometry></collision></link>
      <joint name="x" type="prismatic"><parent link="base"/><child link="carrier"/>
        <origin xyz="-0.021 0.5 0"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="y" type="prismatic"><parent link="carrier"/><child link="right"/>
        <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    </robot>''')
    backend = WholeBodyQPBackend(WholeBodyQPConfig(str(path), "right"))
    data = document()
    data["contact"].update(mode="push", geometry="panel")
    data["door"]["target_angle_rad"] = -.8
    motion = decode_motion(data, "$")
    panel = Obstacle("panel", coal.Box(.02, 2., 1.), pin.SE3.Identity(), allowed_frames=frozenset({"right"}))
    observed = replace(state(), positions={"x": 0., "y": 0.}, hinge_pose=pin.SE3.Identity(),
                       obstacles=(panel,), hinge_axis=np.array([0., 0., 1.]))
    execution = start_door(backend, motion)
    command = execution.step(observed)
    assert command.phase == "push" and command.positions["x"] > 0
    slid = replace(observed, positions={"x": 0., "y": .01}, timestamp=.1)
    assert not execution.step(slid).done
    assert execution.diagnostics["push_contact"]["gap_m"] == pytest.approx(.001)
    with pytest.raises(RuntimeError, match="lost contact"):
        execution.step(replace(slid, positions={"x": -.01, "y": .01}, timestamp=.2))
    backend.close()
