"""rc_v3 uses the author's measured/mode reference without desired reanchoring."""

import copy
import hashlib
import json

import numpy as np
import pytest

from fastsim_plugin_mission.evaluation.model_backends.rpl_hybrid import RPLHybridBackend, _contract_settings


@pytest.fixture
def official():
    pytest.importorskip("robot_policy_lab")
    from robot_policy_lab.ee import hybrid_v2
    return hybrid_v2


def contract_config(tmp_path, official, reference="measured", **changes):
    settings = dict(action_profile=official.PROFILE_V3 if reference == "measured" else official.PROFILE_V31,
                    convention=official.CONVENTION_V3 if reference == "measured" else official.CONVENTION_V31,
                    arm_reference=reference, label_tick_offset=2, state_dim=23, action_dim=24,
                    physics_hz=60, source_hz=30, joint_interpolation=True)
    settings.update(changes)
    document = dict(schema="fastsim-rpl-inference-contract/1", model="pi05", seed=42,
                    effective_execution=settings,
                    timing=dict(predicted_rows=50, executed_rows=32, ticks_per_row=2, physics_hz=60, source_hz=30))
    path = tmp_path / "contract.json"
    path.write_text(json.dumps(document))
    return dict(rpl_contract=str(path), rpl_contract_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


@pytest.mark.parametrize("reference", ["measured", "desired"])
def test_each_published_label_contract_calls_official_validator(tmp_path, monkeypatch, official, reference):
    config = contract_config(tmp_path, official, reference)
    calls, validate = [], official.validate_manifest

    def audited(value):
        calls.append(copy.deepcopy(value))
        return validate(value)

    monkeypatch.setattr(official, "validate_manifest", audited)
    _, settings, timing, _ = _contract_settings(config, tmp_path)
    assert len(calls) == 1 and calls[0]["arm_reference"] == reference
    assert settings["arm_reference"] == reference and timing["executed_rows"] == 32


@pytest.mark.parametrize("changes", [dict(arm_reference="desired"), dict(label_tick_offset=1),
                                    dict(convention="unknown"), dict(action_dim=32),
                                    dict(action_profile="mobile_dual_hybrid_body_velocity_rc_v3_1")])
def test_profile_reference_offset_and_convention_cannot_be_renamed(tmp_path, official, changes):
    config = contract_config(tmp_path, official, **changes)
    with pytest.raises(ValueError, match="mismatch"):
        _contract_settings(config, tmp_path)


def test_measured_rejects_explicit_desired_reanchor(tmp_path, official):
    config = contract_config(tmp_path, official, desired_reanchor_enabled=True)
    with pytest.raises(ValueError, match="only.*desired-reference"):
        _contract_settings(config, tmp_path)


@pytest.mark.parametrize("explicit", [{}, dict(desired_reanchor_enabled=False)])
def test_measured_never_calls_reanchor_or_discards_desired_history(official, monkeypatch, explicit):
    actual = np.zeros(23)
    actual[6:12] = actual[16:22] = [1, 0, 0, 0, 1, 0]
    decoder = official.HybridDecoderV2(actual, "measured")
    decoder.desired[3] = 5
    decoder.reanchor_count = 3
    value = RPLHybridBackend.__new__(RPLHybridBackend)
    value.settings = dict(arm_reference="measured", **explicit)
    value.session = dict(decoder=decoder)
    monkeypatch.setattr(decoder, "reanchor", lambda *args, **kwargs: pytest.fail("measured reanchored"))
    assert value._reanchor_desired(actual, {}) == dict(events=[], count=3)
    assert decoder.desired[3] == 5


def test_measured_reanchor_override_fails_before_decoder_call(official):
    actual = np.zeros(23)
    actual[6:12] = actual[16:22] = [1, 0, 0, 0, 1, 0]
    value = RPLHybridBackend.__new__(RPLHybridBackend)
    value.settings = dict(arm_reference="measured", desired_reanchor_enabled=True)
    value.session = dict(decoder=official.HybridDecoderV2(actual, "measured"))
    with pytest.raises(ValueError, match="only.*desired-reference"):
        value._reanchor_desired(actual, {})


@pytest.mark.parametrize("reference", ["measured", "desired"])
def test_backend_real_decoder_uses_the_same_mode_reference_as_rpl_and_audits_it(official, reference):
    sdk = pytest.importorskip("fastsim_model")
    initial = np.zeros(23)
    initial[3], initial[13] = .1, .2
    initial[6:12] = initial[16:22] = [1, 0, 0, 0, 1, 0]
    actual = initial.copy()
    value = RPLHybridBackend.__new__(RPLHybridBackend)
    value.settings = dict(arm_reference=reference, desired_reanchor_enabled=False, joint_interpolation=True)
    value.rows, value.horizon, value.ticks, value.dt = 32, 50, 2, 1 / 60
    value.cameras, value.targets = ("cam0", "cam1", "cam2"), dict(left="left", right="right")
    value._state = lambda measured: actual.copy()
    value._log = lambda row: audit.append(row)
    audit = []
    chunk = np.zeros((50, 24))
    chunk[:, 6:12] = chunk[:, 16:22] = [1, 0, 0, 0, 1, 0]
    chunk[:, 3], chunk[:, 13] = .01, .02
    chunk[:, 23] = [-1, 1] * 25

    class Planner:
        def __init__(self, side):
            self.names = tuple(f"{side}_{i}" for i in range(7))

        def begin_chunk(self, measured, targets, count):
            assert count == 1

        def goal(self, row, measured):
            return np.zeros(7)

        def command(self, requested, measured, dt):
            return requested.copy()

        def end_target(self, goal):
            pass

    class Gripper:
        def step(self, close):
            return -.005

    planners = {side: Planner(side) for side in ("left", "right")}
    value.session = dict(run_id="measured-test", generation=1, row=0, chunk=chunk,
                         decoder=official.HybridDecoderV2(initial, reference), planners=planners,
                         previous={side: np.zeros(7) for side in planners},
                         grippers={side: Gripper() for side in planners})
    baseline = official.HybridDecoderV2(initial, reference)
    channels = {name: sdk.Channel(np.array([0.0]), unit="rad")
                for planner in planners.values() for name in planner.names}
    channels = {"robot.joint_position." + name: channel for name, channel in channels.items()}
    channels.update({"robot.joint_position." + name: sdk.Channel(np.array([-.005]), unit="m")
                     for name in ("op3_e_joint1", "op3_e_r_joint1")})
    channels.update({name: sdk.Channel(np.zeros((2, 2, 3), dtype=np.uint8)) for name in value.cameras})
    observation = sdk.Observation(channels, "measured-test", 1, "observation", sim_time_s=1)
    for index, (left, right) in enumerate(((.5, .6), (.8, .9), (1.1, 1.2))):
        actual[3], actual[13] = left, right
        expected = baseline.step(chunk[index], actual)
        result = value.infer(observation)
        row = audit[-1]
        assert len(result.tracks) == 2 and result.tracks[0].values.shape == (2, 8)
        assert row["arm_reference"] == row["tcp_targets"]["arm_reference"] == reference
        assert row["reanchor"] == dict(events=[], count=0)
        np.testing.assert_array_equal(row["tcp_targets"]["desired"]["left"], expected["target"][3:12])
        np.testing.assert_array_equal(row["tcp_targets"]["desired"]["right"], expected["target"][13:22])
    positions = [row["tcp_targets"]["desired"]["left"][0] for row in audit]
    assert positions == pytest.approx([.51, .52, 1.11] if reference == "measured" else [.11, .12, .13])
