"""A completed unilateral push may separate, but an unfinished push may not."""
from dataclasses import replace

import pytest
from tests.task.test_revolute_door_motion import document, start_door, state

from fastsim_plugin_mission.task.motions import decode_motion
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.backend import WholeBodyQPBackend
from fastsim_plugin_mission.task.unisolver.backends.wholebody_qp.config import WholeBodyQPConfig

coal = pytest.importorskip("coal")
np = pytest.importorskip("numpy")
pin = pytest.importorskip("pinocchio")
Obstacle = pytest.importorskip("fastsim_wholebody_qp").Obstacle


@pytest.fixture
def closing_push(tmp_path):
    path = tmp_path / "pusher.urdf"
    path.write_text('''<robot name="pusher"><link name="base"/><link name="carrier"/>
      <link name="right"><collision><geometry><sphere radius="0.01"/></geometry></collision></link>
      <joint name="x" type="prismatic"><parent link="base"/><child link="carrier"/>
        <origin xyz="-0.021 -0.5 0"/><axis xyz="1 0 0"/>
        <limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
      <joint name="y" type="prismatic"><parent link="carrier"/><child link="right"/>
        <axis xyz="0 1 0"/><limit lower="-1" upper="1" effort="10" velocity="1"/></joint>
    </robot>''')
    backend = WholeBodyQPBackend(WholeBodyQPConfig(str(path), "right"))
    data = document()
    data["contact"].update(mode="push", geometry="panel")
    data["door"]["target_angle_rad"] = 0.
    execution = start_door(backend, decode_motion(data, "$"))
    panel = Obstacle("panel", coal.Box(.02, 2., 1.), pin.SE3.Identity(), allowed_frames=frozenset({"right"}))
    observed = replace(state(-.1), positions={"x": 0., "y": 0.},
                       hinge_pose=pin.SE3.Identity(), obstacles=(panel,))
    try:
        assert not execution.step(observed).done
        yield execution, observed
    finally:
        execution.close()
        backend.close()


@pytest.mark.parametrize("gap", [.001, .006657])
def test_completed_push_returns_measured_hold_without_contact_requirement(closing_push, gap):
    execution, observed = closing_push
    terminal = replace(observed, timestamp=.1, measured_angle=0., positions={"x": .001-gap, "y": 0.})
    command = execution.step(terminal)
    assert command.done and command.phase == "push"
    assert command.positions == terminal.positions
    assert execution.diagnostics["push_contact"]["gap_m"] == pytest.approx(gap)


@pytest.mark.parametrize("angle", [-.08621568977832794, -.006])
def test_unfinished_push_still_rejects_separation(closing_push, angle):
    execution, observed = closing_push
    with pytest.raises(RuntimeError, match="panel push lost contact"):
        execution.step(replace(observed, timestamp=.1, measured_angle=angle,
                               positions={"x": -.005657, "y": 0.}))
    assert not execution.goal.done


def test_completed_push_still_rejects_penetration(closing_push):
    execution, observed = closing_push
    with pytest.raises(RuntimeError, match="penetration tolerance"):
        execution.step(replace(observed, timestamp=.1, measured_angle=0., positions={"x": .01, "y": 0.}))


def test_completed_push_still_requires_admitted_panel(closing_push):
    execution, observed = closing_push
    with pytest.raises(ValueError, match="exactly one admitted contact geometry"):
        execution.step(replace(observed, timestamp=.1, measured_angle=0., obstacles=()))


def test_completed_push_cannot_use_stale_observation(closing_push):
    execution, observed = closing_push
    with pytest.raises(ValueError, match=r"fresh|timestamp|increasing"):
        execution.step(replace(observed, measured_angle=0., positions={"x": -.005657, "y": 0.}))
