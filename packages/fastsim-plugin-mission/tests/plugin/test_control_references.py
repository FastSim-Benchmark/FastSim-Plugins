from types import SimpleNamespace

from fastsim.control import TerminalPolicy

from fastsim_plugin_mission._control_references import ControlReferences


def chunk(*, axis="arm", value=0.12, generation=1, session="session", terminal=TerminalPolicy.HOLD):
    return SimpleNamespace(
        run_id="run", generation=generation, session_id=session,
        execution=SimpleNamespace(terminal=terminal),
        tracks=(SimpleNamespace(resource=SimpleNamespace(entity_id=SimpleNamespace(value="robot")),
                                frames=(SimpleNamespace(axes=(axis,), values=(value,)),)),),
    )


def result(applied=2):
    return SimpleNamespace(applied_frames=applied, planned_frames=2)


def test_applied_reference_survives_gripper_and_unapplied_rejection():
    refs = ControlReferences()
    refs.record(chunk(), result())
    refs.record(chunk(axis="gripper", value=-0.01), result())
    refs.record(chunk(value=0), result(0))
    assert refs.positions("run", 1, "session", "robot") == {"arm": 0.12, "gripper": -0.01}
    assert refs.positions("run", 2, "session", "robot") == {}
    assert refs.positions("run", 1, "other", "robot") == {}
    assert refs.positions("other", 1, "session", "robot") == {}
    assert refs.positions("run", 1, "session", "other") == {}


def test_partial_or_zero_terminal_invalidates_only_affected_axes():
    refs = ControlReferences()
    refs.record(chunk(), result())
    refs.record(chunk(axis="gripper"), result())
    refs.record(chunk(value=0.2), result(1))
    assert refs.positions("run", 1, "session", "robot") == {"gripper": 0.12}
    refs.record(chunk(axis="gripper", terminal=TerminalPolicy.ZERO), result())
    assert refs.positions("run", 1, "session", "robot") == {}
    refs.record(chunk(), result())
    refs.clear()
    assert refs.positions("run", 1, "session", "robot") == {}


def test_completed_physical_control_replaces_only_its_applied_axes():
    refs = ControlReferences()
    refs.record(chunk(), result())
    refs.record_completed_positions("run", 1, "session", "robot", {"arm": .18, "gripper": -.016})
    assert refs.positions("run", 1, "session", "robot") == {"arm": .18, "gripper": -.016}
    assert refs.positions("run", 2, "session", "robot") == {}
    assert refs.positions("run", 1, "other", "robot") == {}
