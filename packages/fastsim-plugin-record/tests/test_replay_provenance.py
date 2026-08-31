from __future__ import annotations

from types import SimpleNamespace

import pytest

from fastsim_plugin_record.pumps import ReplayProvenanceTracker


def _event(*, instance: str = "replay", digest: str = "a" * 64, mode: str = "render") -> object:
    return SimpleNamespace(
        local_topic="prepared",
        publisher_instance=instance,
        payload={
            "mode": mode,
            "schema": "fastsim-replay-provenance/1",
            "source_fsr_sha256": digest,
        },
    )


def test_authenticated_replay_provenance_is_footer_ready() -> None:
    tracker = ReplayProvenanceTracker(
        {
            "plugins": [
                {"identity": "plugin://fastsim/replay", "instance": "replay"},
                {"identity": "plugin://vendor/other", "instance": "other"},
            ]
        }
    )

    tracker.observe(_event(instance="other", digest="b" * 64))
    assert tracker.value is None
    tracker.observe(_event())
    assert tracker.value == {
        "mode": "render",
        "schema": "fastsim-replay-provenance/1",
        "source_fsr_sha256": "a" * 64,
    }


def test_replay_provenance_rejects_invalid_or_changed_source() -> None:
    tracker = ReplayProvenanceTracker(
        {"plugins": [{"identity": "plugin://fastsim/replay", "instance": "replay"}]}
    )
    with pytest.raises(RuntimeError, match="invalid source provenance"):
        tracker.observe(_event(digest="not-a-digest"))

    tracker.observe(_event())
    with pytest.raises(RuntimeError, match="changed"):
        tracker.observe(_event(digest="b" * 64))
