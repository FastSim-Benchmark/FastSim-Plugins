"""A finer physical jaw step preserves full fresh admission and real progress."""

import xml.etree.ElementTree as ET
from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task import test_serial_prepared_command as fixtures
from tests.task.test_incremental_release import scene as _opening_scene

from fastsim_plugin_mission.task.motions import release_opening

np = pytest.importorskip("numpy")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
prepared = fixtures.prepared
opening_scene = _opening_scene


@pytest.fixture
def physical_ordinary(prepared, monkeypatch):
    execution, policy, observed, _, _, _, _ = prepared
    assert policy.phase == "release" and policy.door_stationary and not policy.release_unloading
    # The command-assembly fixture has a tangent non-contact palm/handle pair.
    # Use a clear captured handle placement for this full opening admission;
    # keep every self pair, geometry threshold, and contact-frame policy intact.
    handle = observed.obstacles[1]
    placement = handle.pose.copy()
    placement.translation += np.array([0., -.003, 0.])
    observed = replace(observed, obstacles=(observed.obstacles[0], replace(handle, pose=placement)))
    document = ET.parse(execution.robot.urdf).getroot()
    catalog = SimpleNamespace(
        links=tuple(SimpleNamespace(link_id=link.get("name"), authored_name=link.get("name"), entity_id="robot")
                    for link in document.findall("link")),
        articulations=(SimpleNamespace(entity_id="robot", joints=tuple(
            SimpleNamespace(joint_id=joint.get("name"), authored_name=joint.get("name"))
            for joint in document.findall("joint"))),),
        point_closures=(),
    )
    calls = []
    original = release_opening.ReleaseOpening

    class RecordingOpening(original):
        def admit(self, raw, targets, obstacles, duration, *, retain_grasp_contact=True):
            calls.append((dict(raw), dict(targets), tuple(obstacles), duration, retain_grasp_contact))
            return super().admit(raw, targets, obstacles, duration,
                                 retain_grasp_contact=retain_grasp_contact)

    monkeypatch.setattr(release_opening, "ReleaseOpening", RecordingOpening)
    return execution, policy, observed, catalog, calls


def admit(case, *, observed=None, requested=None):
    execution, _, source, catalog, _ = case
    observed = source if observed is None else observed
    requested = {"grip": .04} if requested is None else requested
    return execution.admit_physical_release(observed, catalog, requested, .1)


@pytest.mark.parametrize("direction", [1., -1.])
def test_ordinary_c2_caps_real_model_sweep_but_preserves_full_raw_pose(physical_ordinary, direction):
    execution, policy, observed, _, calls = physical_ordinary
    current = .002
    raw = replace(observed, positions={**observed.positions, "grip": current})
    limit = .04 if direction > 0 else 0.
    policy.pull = replace(policy.pull, open_joints={"grip": limit})
    policy.release.pull = policy.pull
    policy.release._directions["grip"] = direction
    before = dict(raw.positions)
    goal = policy.waiting_world.homogeneous.copy()
    angle = policy.certified_angle
    result = admit(physical_ordinary, observed=raw, requested={"grip": limit})
    assert result == {"grip": pytest.approx(current+direction*policy.release.tolerances["grip"]/16)}, (
        execution.diagnostics["release_opening_status"], execution._release_opening.minimum_clearance_m,
        execution._release_opening.sample_count,
    )
    assert len(calls) == 1
    full, target, obstacles, duration, contact = calls[0]
    assert full == before and set(full) == set(execution.robot.independent)
    assert target == result and obstacles == raw.obstacles and duration == .1 and contact is True
    assert execution._release_opening.sample_count == 17
    assert execution.diagnostics["release_opening_status"] == "admitted_model_path"
    assert raw.positions == before and policy.certified_angle == angle
    np.testing.assert_array_equal(policy.waiting_world.homogeneous, goal)


def test_numerical_request_keeps_quarter_tolerance_without_physical_ratchet(physical_ordinary):
    execution, policy, observed, _, calls = physical_ordinary
    request = policy.release._next_opening_targets(observed)
    assert request["grip"]-observed.positions["grip"] == policy.release.tolerances["grip"]/4
    first = admit(physical_ordinary, requested=request)
    second = admit(physical_ordinary, requested=request)
    assert first == second == {"grip": pytest.approx(observed.positions["grip"]+.000125)}
    assert len(calls) == 2 and all(row[0] == observed.positions for row in calls)
    assert policy.release.progress_time == policy.release._started
    assert execution._release_opening.sample_count == 17


@pytest.mark.parametrize("near_limit", [False, True])
def test_remaining_request_or_open_limit_smaller_than_cap_is_not_overshot(physical_ordinary, near_limit):
    _, _, observed, _, calls = physical_ordinary
    current = .03998 if near_limit else .002
    requested = .06 if near_limit else current+.00002
    raw = replace(observed, positions={**observed.positions, "grip": current})
    result = admit(physical_ordinary, observed=raw, requested={"grip": requested})
    assert result["grip"] == pytest.approx(.04 if near_limit else requested)
    assert calls[0][1] == result and len(calls) == 1


@pytest.mark.parametrize("failure", ["cleared", "phase", "stationary", "angle", "quiet"])
def test_finer_cap_does_not_change_original_fresh_door_and_phase_rejections(physical_ordinary, failure):
    execution, policy, observed, _, calls = physical_ordinary
    raw = observed
    if failure == "cleared":
        policy.primary_cleared = True
    elif failure == "phase":
        policy.phase = "withdraw"
    elif failure == "stationary":
        policy.door_stationary = False
    elif failure == "angle":
        # Native ordinary release observed this cumulative drift; a smaller
        # subsequent request cannot establish a new certification anchor.
        raw = replace(observed, measured_angle=observed.measured_angle+.00653)
    else:
        panel = replace(observed.obstacles[0], angular_velocity=np.array([0., 0., 1.]))
        raw = replace(observed, obstacles=(panel, observed.obstacles[1]))
    angle = policy.certified_angle
    assert admit(physical_ordinary, observed=raw) == {"grip": raw.positions["grip"]}
    assert not calls and policy.certified_angle == angle and execution._release_opening is None


@pytest.mark.parametrize("requested", [{}, {"missing": .04}, {"grip": .04, "extra": 0.}])
def test_physical_request_must_still_cover_exactly_the_declared_jaw_axes(physical_ordinary, requested):
    with pytest.raises(ValueError, match="every declared jaw axis"):
        admit(physical_ordinary, requested=requested)
    assert not physical_ordinary[-1]


@pytest.mark.parametrize("target", [0., -.01])
def test_nonopening_request_keeps_complete_actual_hold_without_projection(physical_ordinary, target):
    _, _, observed, _, calls = physical_ordinary
    raw = replace(observed, positions={**observed.positions, "grip": .002})
    assert admit(physical_ordinary, observed=raw, requested={"grip": target}) == {"grip": .002}
    assert not calls


def test_smaller_step_still_requires_the_same_closure_identity(physical_ordinary):
    execution, _, _, catalog, _ = physical_ordinary
    admit(physical_ordinary)
    changed = SimpleNamespace(point_closures=(SimpleNamespace(entity_id="robot", closure_id="changed"),))
    with pytest.raises(ValueError, match="closure topology changed"):
        execution.admit_physical_release(physical_ordinary[2], changed, {"grip": .04}, .1)
    assert catalog.point_closures == ()


@pytest.mark.parametrize("tracked_fraction", [1., .968])
def test_real_opening_accumulates_across_two_fine_steps_before_clock_credit(opening_scene, tracked_fraction):
    release, observed, _, _ = opening_scene
    cap = release.tolerances["grip"]/16
    first = SimpleNamespace(timestamp=.1, positions={**observed.positions, "grip": cap*tracked_fraction})
    second = SimpleNamespace(timestamp=.2, positions={**observed.positions, "grip": 2*cap*tracked_fraction})
    assert not release.observe_progress(first)
    assert release._progress_positions["grip"] == observed.positions["grip"]
    assert release.progress_time == observed.timestamp
    assert release.observe_progress(second)
    assert release.progress_time == second.timestamp
    assert release._progress_positions["grip"] == second.positions["grip"]
    assert not release.observe_progress(second)


def test_fine_requests_or_reverse_motion_do_not_credit_a_stationary_driver(opening_scene):
    release, observed, _, _ = opening_scene
    first = SimpleNamespace(timestamp=.1, positions=dict(observed.positions))
    assert release._next_opening_targets(first)
    assert not release.observe_progress(first) and release.progress_time == observed.timestamp
    reverse = SimpleNamespace(timestamp=.2, positions={**observed.positions, "grip": -.0002})
    assert not release.observe_progress(reverse) and release.progress_time == observed.timestamp
    assert release._progress_positions["grip"] == observed.positions["grip"]
