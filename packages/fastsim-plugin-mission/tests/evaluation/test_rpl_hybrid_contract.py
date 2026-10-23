"""The SDK backend accepts one pinned execution contract, never local overrides."""
import hashlib
import json

import pytest

pytest.importorskip("robot_policy_lab.ee.hybrid_v2")

from fastsim_plugin_mission.evaluation.model_backends.rpl_hybrid import _contract_settings


def write_contract(tmp_path, *, reanchor=False, **changes):
    document = dict(
        schema='fastsim-rpl-inference-contract/1', model='pi05', seed=42,
        effective_execution=dict(action_profile='mobile_dual_hybrid_body_velocity_rc_v3_1',
                                 state_dim=23, action_dim=24, physics_hz=60, source_hz=30,
                                 convention='g2-hybrid-body-vxy-omega-step-ee-rot6d-rows-rc-mode-pm1-gripper-binary-desired-v3.1',
                                 label_tick_offset=2, arm_reference='desired',
                                 joint_interpolation=True, desired_reanchor_enabled=reanchor),
        timing=dict(predicted_rows=50, executed_rows=32, ticks_per_row=2, physics_hz=60, source_hz=30),
    )
    document.update(changes)
    path = tmp_path/'contract.json'
    path.write_text(json.dumps(document))
    return document, dict(rpl_contract=str(path),
                          rpl_contract_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


@pytest.mark.parametrize('reanchor', [False, True])
def test_same_backend_preserves_each_published_models_reanchor_policy(tmp_path, reanchor):
    document, config = write_contract(tmp_path, reanchor=reanchor)
    contract, settings, timing, path = _contract_settings(config, tmp_path)
    assert contract == document
    assert settings['desired_reanchor_enabled'] is reanchor
    assert timing['executed_rows'] == 32 and timing['ticks_per_row'] == 2
    assert path == tmp_path/'contract.json'


@pytest.mark.parametrize('key,value', [('executed_rows', 8), ('executed_rows', 32), ('seed', 42),
                                      ('physics_hz', 60), ('inference_yaml', 'other.yaml')])
def test_duplicated_model_parameters_are_rejected_even_if_values_currently_match(tmp_path, key, value):
    _, config = write_contract(tmp_path)
    with pytest.raises(ValueError, match='must come only'):
        _contract_settings({**config, key: value}, tmp_path)


def test_contract_cannot_change_after_internal_service_was_generated(tmp_path):
    _, config = write_contract(tmp_path)
    with (tmp_path/'contract.json').open('a') as stream:
        stream.write(' ')
    with pytest.raises(ValueError, match='SHA256 mismatch'):
        _contract_settings(config, tmp_path)


def test_unsupported_joint_action_model_is_not_silently_interpreted_as_ee_actions(tmp_path):
    document, _ = write_contract(tmp_path)
    document['effective_execution']['action_profile'] = 'absolute-joints'
    _, config = write_contract(tmp_path, **document)
    with pytest.raises(ValueError, match='action contract'):
        _contract_settings(config, tmp_path)


def test_timing_contract_cannot_advertise_another_tick_frequency(tmp_path):
    _, config = write_contract(tmp_path, timing=dict(predicted_rows=50, executed_rows=32,
                                                     ticks_per_row=4, physics_hz=120, source_hz=30))
    with pytest.raises(ValueError, match='30Hz actions and 60Hz physics'):
        _contract_settings(config, tmp_path)


def test_legacy_service_remains_a_separate_compatible_mode(tmp_path):
    assert _contract_settings(dict(executed_rows=8), tmp_path) is None
