"""Only a new certified entry tracker owns the private feed-forward remainder."""

from dataclasses import replace

import pytest
from tests.task import test_serial_execution_guard_receipt as fixtures

from fastsim_plugin_mission.task.motions.feedback_joint_tracker import FeedbackJointTracker

scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene
shared_carrier_scene = fixtures.shared_carrier_scene
controller = fixtures.controller
parking_prepared = fixtures.parking_prepared
entry_prepared = fixtures.entry_prepared
entering = fixtures.entering


@pytest.mark.parametrize("phase", ["enter", "withdraw"])
def test_reference_remainder_is_enabled_only_once_for_certified_entry(entering, monkeypatch, phase):
    execution, policy, state, _calls = entering
    policy.phase = phase
    enabled = []
    enable = FeedbackJointTracker._enable_reference_remainder

    def recorded(tracker):
        enabled.append(tracker)
        return enable(tracker)

    monkeypatch.setattr(FeedbackJointTracker, "_enable_reference_remainder", recorded)
    execution.step(state)
    tracker = execution._transfer_tracker
    assert enabled == ([tracker] if phase == "enter" else [])
    execution.step(replace(state, timestamp=state.timestamp+execution.config.dt))
    assert execution._transfer_tracker is tracker
    assert enabled == ([tracker] if phase == "enter" else [])
