"""C0 state and command timings describe executed callbacks, not SDK success."""

import asyncio
import math

import pytest

from . import test_serial_command_revalidation as runtime


@pytest.mark.parametrize("mode", ["valid", "guard"])
def test_c0_timings_survive_success_and_later_fresh_guard_refusal(monkeypatch, tmp_path, mode):
    run = asyncio.run(runtime.run_case(monkeypatch, tmp_path, mode))
    assert (run.failure is None) is (mode == "valid")
    progress = [payload for topic, payload in run.plugin._events.events
                if topic == "mission.revolute_door.progress"]
    assert progress
    for payload in progress:
        for name in ("c0_state_wall_s", "c0_command_wall_s"):
            value = payload["diagnostics"][name]
            assert isinstance(value, float) and math.isfinite(value) and value >= 0.
    if mode == "guard":
        assert len(run.session.submissions) == 1
        assert "fresh geometry rejected" in str(run.failure)
