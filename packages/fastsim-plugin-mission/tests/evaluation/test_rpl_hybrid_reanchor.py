"""Respect checkpoint reanchor policy at the real RPL decoder boundary."""

from types import SimpleNamespace

import numpy as np
import pytest

from fastsim_plugin_mission.evaluation.model_backends.rpl_hybrid import RPLHybridBackend


@pytest.fixture
def backend():
    pytest.importorskip("robot_policy_lab")
    from robot_policy_lab.ee.hybrid_v2 import HybridDecoderV2

    actual = np.zeros(23)
    actual[6:12] = actual[16:22] = [1, 0, 0, 0, 1, 0]
    value = RPLHybridBackend.__new__(RPLHybridBackend)
    value.settings = {}
    value.session = dict(
        decoder=HybridDecoderV2(actual, "desired"),
        planners={side: SimpleNamespace(names=(side,)) for side in ("left", "right")},
        previous={side: np.array([-1.0]) for side in ("left", "right")},
    )
    return value, actual, dict(left=0.2, right=0.4)


def test_disabled_keeps_persistent_desired_history_count_and_interpolation_start(backend, monkeypatch):
    value, actual, q = backend
    decoder = value.session["decoder"]
    decoder.desired[3] = 0.04
    assert decoder.reanchor(actual)["count"] == 1
    decoder.desired[3] = 0.08
    value.settings = {"desired_reanchor_enabled": False}  # No thresholds are required.

    def forbidden_reanchor(*args, **kwargs):
        pytest.fail("disabled checkpoint policy called decoder.reanchor")

    monkeypatch.setattr(decoder, "reanchor", forbidden_reanchor)
    assert value._reanchor_desired(actual, q) == dict(events=[], count=1)
    assert decoder.desired[3] == 0.08
    for previous in value.session["previous"].values():
        np.testing.assert_array_equal(previous, [-1.0])

    action = np.zeros(24)
    action[6:12] = action[16:22] = [1, 0, 0, 0, 1, 0]
    action[3] = 0.02
    assert decoder.step(action, actual)["target"][3] == pytest.approx(0.10)
    assert decoder.reanchor_count == 1


@pytest.mark.parametrize("switch", [{}, {"desired_reanchor_enabled": True}])
def test_enabled_without_thresholds_uses_rpl_defaults(backend, switch):
    value, actual, q = backend
    value.settings = switch
    decoder = value.session["decoder"]
    decoder.desired[3] = 0.029
    assert value._reanchor_desired(actual, q) == dict(events=[], count=0)
    decoder.desired[3] = 0.031
    result = value._reanchor_desired(actual, q)
    assert result["count"] == 1
    assert [event["side"] for event in result["events"]] == ["left"]
    assert result["events"][0]["translation_m"] == pytest.approx(0.031)
    np.testing.assert_array_equal(decoder.desired, actual)
    np.testing.assert_array_equal(value.session["previous"]["left"], [q["left"]])
    np.testing.assert_array_equal(value.session["previous"]["right"], [-1.0])


def test_enabled_default_rotation_threshold_and_explicit_checkpoint_thresholds(backend):
    from scipy.spatial.transform import Rotation
    from robot_policy_lab.ee.geometry import rotation_to_6d

    value, actual, q = backend
    decoder = value.session["decoder"]
    value.settings = {"desired_reanchor_enabled": True}
    decoder.desired[6:12] = rotation_to_6d(Rotation.from_euler("z", 14, degrees=True).as_matrix())
    assert value._reanchor_desired(actual, q)["events"] == []
    decoder.desired[6:12] = rotation_to_6d(Rotation.from_euler("z", 16, degrees=True).as_matrix())
    assert value._reanchor_desired(actual, q)["count"] == 1

    value.settings.update(desired_reanchor_translation_m=0.01, desired_reanchor_rotation_deg=1.0)
    decoder.desired[3] = 0.011
    decoder.desired[16:22] = rotation_to_6d(Rotation.from_euler("z", 1.1, degrees=True).as_matrix())
    result = value._reanchor_desired(actual, q)
    assert result["count"] == 3
    assert [event["side"] for event in result["events"]] == ["left", "right"]
    np.testing.assert_array_equal(decoder.desired, actual)


def test_non_boolean_switch_is_rejected(backend):
    value, actual, q = backend
    value.settings = {"desired_reanchor_enabled": "false"}
    with pytest.raises(ValueError, match="must be a boolean"):
        value._reanchor_desired(actual, q)
