"""The real QP cannot accumulate past a measured jaw-release increment."""

from dataclasses import replace

import pytest
from tests.task.test_revolute_door_motion import start_door
from tests.task.test_serial_handoff import release_scene as _release_scene
from tests.task.test_serial_handoff import scene as _scene
from tests.task.test_serial_handoff import serial_scene as _serial_scene

np = pytest.importorskip("numpy")

scene = _scene
release_scene = _release_scene
serial_scene = _serial_scene


@pytest.fixture
def releasing_execution(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    execution = start_door(backend, motion)
    policy = execution.handoff
    # Isolate admission of this stage; jaw geometry, release policy and QP are
    # real. Keeping subsequent physical measurements unchanged models a jam.
    monkeypatch.setattr(policy, "_plan_entry", lambda *args: False)
    execution.step(observed)
    policy.phase = "release"
    policy.hold = backend._robot.pose(policy.pull.frame).copy()
    policy.withdrawal = np.array([0., 0., -.01])
    policy.certified_angle = observed.measured_angle
    policy.stationary_since = observed.timestamp-1.
    policy.stationary_angle = observed.measured_angle
    policy.release.start(observed)
    try:
        yield execution, observed, backend.config
    finally:
        execution.close()


def test_blocked_jaw_never_accumulates_more_than_one_measured_increment(releasing_execution):
    execution, observed, config = releasing_execution
    increment = config.alignment_tolerance_m*.25
    commands = []
    for step in range(1, 21):
        command = execution.step(replace(observed, timestamp=step*config.dt))
        assert execution.handoff.phase == "release"
        assert execution.handoff.release_targets["grip"] == pytest.approx(increment)
        commands.append(command.positions["grip"])
    assert max(commands) > .8*increment, "The real controller must exercise the aperture boundary."
    assert all(0. <= value <= increment+1e-12 for value in commands)
    # Only a new physical measurement may advance that aperture boundary.
    advanced = replace(observed, positions={**observed.positions, "grip": increment*.5})
    for step in range(21, 41):
        command = execution.step(replace(advanced, timestamp=step*config.dt))
        assert increment*.5 <= command.positions["grip"] <= increment*1.5+1e-12
    assert command.positions["grip"] > increment


def test_release_pause_removes_the_previous_outward_reference(releasing_execution):
    execution, observed, config = releasing_execution
    for step in range(1, 21):
        command = execution.step(replace(observed, timestamp=step*config.dt))
    assert command.positions["grip"] > 0.
    # Actual door motion invalidates release admission. The already-integrated
    # outward reference must not survive the new measured-aperture hold.
    moving = replace(observed, timestamp=21*config.dt, obstacles=tuple(
        replace(item, angular_velocity=np.array([0., 10., 0.]))
        if item.name == execution.motion.handoff.push_geometry else item
        for item in observed.obstacles
    ))
    command = execution.step(moving)
    assert execution.handoff.phase == "release" and not execution.handoff.door_stationary
    assert command.positions["grip"] == pytest.approx(observed.positions["grip"], abs=1e-12)
