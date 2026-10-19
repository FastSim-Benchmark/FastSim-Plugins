import copy

import pytest

from fastsim_plugin_replay.errors import ReplayCompatibilityError
from fastsim_plugin_replay.render_contract import verify_render_contract


def manifests():
    source = dict(
        replay_contract_digest="a" * 64,
        seed=42,
        backend={"alias": "isaaclab"},
        control_targets=[{"entity_id": "robots.robot"}],
        rates=dict(physics_hz=60, control_hz=60, rate_policy="accurate"),
        components=[
            dict(
                identity="robot://test",
                kind="robot",
                version="1.0.0",
                manifest_sha256="b" * 64,
                variant="isaaclab",
                resources=[dict(name="model", sha256="c" * 64, dependencies=[])],
            )
        ],
    )
    target = copy.deepcopy(source)
    target["replay_contract_digest"] = "d" * 64
    target["components"][0].update(version="1.0.1", manifest_sha256="e" * 64)
    target["components"].append(dict(identity="sensor://camera", kind="sensor"))
    target["components"].append(dict(identity="plugin://replay", kind="plugin"))
    return source, target


def test_override_is_explicit_and_preserves_asset_target_contract():
    source, target = manifests()
    with pytest.raises(ReplayCompatibilityError):
        verify_render_contract(source, target, ())
    verify_render_contract(source, target, (("b" * 64, "e" * 64),))
    with pytest.raises(ReplayCompatibilityError):
        verify_render_contract(source, target, (("b" * 64, "f" * 64),))


@pytest.mark.parametrize("change", ["seed", "backend", "control_targets", "resources", "rate", "identity"])
def test_override_rejects_unaudited_changes(change):
    source, target = manifests()
    if change == "resources":
        target["components"][0]["resources"][0]["sha256"] = "f" * 64
    elif change == "rate":
        target["rates"]["physics_hz"] = 120
    elif change == "identity":
        target["components"][0]["identity"] = "robot://another"
    else:
        target[change] = 0
    with pytest.raises(ReplayCompatibilityError):
        verify_render_contract(source, target, (("b" * 64, "e" * 64),))


def test_override_cannot_relax_physics_integration_contract():
    source, target = manifests()
    source["rates"]["physics_integration_contract_digest"] = "f" * 64
    target["rates"]["physics_integration_contract_digest"] = "0" * 64

    with pytest.raises(ReplayCompatibilityError, match="physics integration contracts differ"):
        verify_render_contract(source, target, (("b" * 64, "e" * 64),))
