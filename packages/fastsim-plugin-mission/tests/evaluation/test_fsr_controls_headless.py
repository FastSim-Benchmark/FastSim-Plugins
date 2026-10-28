"""Headless FSR admission uses robot commands and authored joints only."""

from copy import deepcopy
import hashlib
import json
import sys
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.evaluation.fsr_inputs import admit_controls


ROBOT = "robots.anonymous_arm"
AXES = ("slide_axis", "hinge_axis")
UNITS = ("m", "rad")


def _robot_manifest():
    return {"semantics": {
        "groups": {"tool_motion": list(AXES)},
        "joint_units": dict(zip(AXES, UNITS, strict=True)),
    }}


def _recording(monkeypatch, tmp_path, *, render=False, robot=ROBOT, applied=True):
    """Use a tiny reader boundary double; the pinned input is still real bytes."""
    path = tmp_path / "reference.fsr"
    path.write_bytes(b"headless-fsr-control-admission-test")
    sha256 = hashlib.sha256(path.read_bytes()).hexdigest()
    streams, decoded = {}, {}

    def add(stream, sequence, time_s, document):
        reference = SimpleNamespace(record_sequence=sequence, sim_time_s=time_s)
        streams.setdefault(stream, []).append(reference)
        decoded[sequence] = document

    def authored(entity):
        return {"tracks": [{"resource": {"entity_id": entity}, "command_space": "joint.position@1",
                            "frames": [{"axes": list(AXES), "units": list(UNITS), "values": [.2, -.4]}]}]}

    def command(time_s):
        return {"apply_sim_time_s": time_s, "commands": [{
            "resource": {"entity_id": robot}, "command_space": "joint.position@1",
            "axes": list(AXES), "units": list(UNITS), "values": [.2, -.4],
        }]}

    # Neither a robot from an abandoned branch nor its longer clock is admissible.
    add("control.authored", 101, 0, authored("robots.abandoned"))
    add("control.applied", 102, 100, command(100))
    add("control.authored", 1, 0, authored(robot))
    if applied:
        add("control.applied", 2, 2.0, command(1.5))
        add("control.applied", 3, 2.1, command(2.25))
    initial = {"articulations": [{
        "entity_id": robot, "joint_names": list(AXES), "joint_positions": [.07, -.3],
        "joint_position_units": list(UNITS),
    }], "rigids": [{"entity_id": "objects.reference_payload", "position_m": [99, 99, 99]}]}
    if render:
        # Render sampling may stop before the final applied robot command.
        add("render.state", 4, 0.25, deepcopy(initial))
    manifest = {"rates": {"physics_hz": 60}, "seed": 17, "observations": [{
        "entity_id": robot, "schema": "robot.joint-position-axis@1", "key": "observation-" + axis,
        "provenance": {"joint_name": axis},
    } for axis in AXES]}

    class Reader:
        def __init__(self, stream, *, validation="finalized"):
            assert validation == "finalized"
            self.manifest = deepcopy(manifest)
            self.footer = {"state": "finalized"}

        def iter_records(self, stream):
            return iter(streams.get(stream, ()))

    class TypedReader:
        @classmethod
        def from_validated_reader(cls, reader):
            return cls()

        def read(self, reference):
            return SimpleNamespace(decoded=deepcopy(decoded[reference.record_sequence]))

    monkeypatch.setitem(sys.modules, "fastsim_recording_format", SimpleNamespace(
        FSRReader=Reader, FSRTypedReader=TypedReader,
        resolve_terminal_branch=lambda reader: SimpleNamespace(contains=lambda sequence: sequence < 100),
    ))
    return path, sha256, initial


def test_headless_fsr_uses_source_robot_joints_and_terminal_applied_clock_without_state_restoration(monkeypatch, tmp_path):
    path, sha256, _initial = _recording(monkeypatch, tmp_path)
    source_positions = dict(zip(AXES, [.04, -.15], strict=True))
    before = deepcopy(source_positions)
    output = tmp_path / "admitted"
    policy = admit_controls(path, sha256, _robot_manifest(), output, source_initial_positions=source_positions)
    assert source_positions == before
    assert policy["robot_entity_id"] == ROBOT
    assert policy["initial_positions"] == source_positions
    assert policy["axes"] == sorted(AXES)
    assert policy["targets"] == {"target_0": {
        "resource_group": "tool_motion", "axes": list(AXES), "units": list(UNITS),
    }}
    assert policy["duration_s"] == 2.25
    assert policy["physics_hz"] == 60
    assert policy["sha256"] == sha256
    assert not (output / "snapshot.json").exists()
    assert json.loads((output / "control-binding.json").read_text())["initial_positions"] == source_positions


def test_render_state_remains_authoritative_but_does_not_truncate_applied_clock(monkeypatch, tmp_path):
    path, sha256, initial = _recording(monkeypatch, tmp_path, render=True)
    output = tmp_path / "admitted"
    policy = admit_controls(path, sha256, _robot_manifest(), output,
                            source_initial_positions=dict(zip(AXES, [8., 9.], strict=True)))
    assert policy["initial_positions"] == dict(zip(AXES, [.07, -.3], strict=True))
    assert policy["duration_s"] == 2.25
    assert json.loads((output / "snapshot.json").read_text()) == initial


@pytest.mark.parametrize("source_positions", [None, {}, {"slide_axis": .1}])
def test_headless_fsr_never_fills_missing_controlled_joint_positions_with_zero(monkeypatch, tmp_path, source_positions):
    path, sha256, _initial = _recording(monkeypatch, tmp_path)
    with pytest.raises(ValueError, match="(?i)(initial|source|joint|axis|axes)"):
        admit_controls(path, sha256, _robot_manifest(), tmp_path / "admitted",
                       source_initial_positions=source_positions)


@pytest.mark.parametrize("value", [float("nan"), float("inf"), -float("inf")])
def test_headless_fsr_rejects_nonfinite_source_joint_positions(monkeypatch, tmp_path, value):
    path, sha256, _initial = _recording(monkeypatch, tmp_path)
    with pytest.raises(ValueError, match="(?i)(finite|initial|position)"):
        admit_controls(path, sha256, _robot_manifest(), tmp_path / "admitted",
                       source_initial_positions={"slide_axis": value, "hinge_axis": 0.})


@pytest.mark.parametrize("manifest_units", [{"slide_axis": "rad", "hinge_axis": "rad"}, {"hinge_axis": "rad"}])
def test_headless_fsr_requires_explicit_matching_component_joint_units(monkeypatch, tmp_path, manifest_units):
    path, sha256, _initial = _recording(monkeypatch, tmp_path)
    manifest = _robot_manifest()
    manifest["semantics"]["joint_units"] = manifest_units
    with pytest.raises(ValueError, match="(?i)(unit|axis|axes)"):
        admit_controls(path, sha256, manifest, tmp_path / "admitted",
                       source_initial_positions=dict(zip(AXES, [.04, -.15], strict=True)))


def test_headless_fsr_cannot_admit_commands_for_an_object(monkeypatch, tmp_path):
    path, sha256, _initial = _recording(monkeypatch, tmp_path, robot="objects.reference_payload")
    with pytest.raises(ValueError, match="(?i)(robot|entit)"):
        admit_controls(path, sha256, _robot_manifest(), tmp_path / "admitted",
                       source_initial_positions=dict(zip(AXES, [.04, -.15], strict=True)))


def test_headless_fsr_cannot_invent_a_duration_without_applied_commands(monkeypatch, tmp_path):
    path, sha256, _initial = _recording(monkeypatch, tmp_path, applied=False)
    with pytest.raises(ValueError, match="(?i)(applied|duration|control)"):
        admit_controls(path, sha256, _robot_manifest(), tmp_path / "admitted",
                       source_initial_positions=dict(zip(AXES, [.04, -.15], strict=True)))
