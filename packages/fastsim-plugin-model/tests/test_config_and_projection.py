from __future__ import annotations

import time
from dataclasses import replace
from typing import Protocol

import pytest
from fastsim.control import ControlContext, WorldDependencyStamp
from fastsim.runtime import (
    EntityId,
    Freshness,
    ObservationKey,
    ObservationSample,
    ObservationSnapshot,
    WorldStateSnapshot,
)
from fastsim_control_source_spi import ControlIntent, ControlIntentBatch, IntentFrame
from fastsim_model_reference_remote.adapter import adapter_factory
from fastsim_model_reference_remote.transport import transport_factory

from fastsim_plugin_model.config import LockedComponentReference, ModelConfigurationError, ModelHostConfig
from fastsim_plugin_model.discovery import ModelComponentDiscoveryError, verify_adapter_lock
from fastsim_plugin_model.projection import lower_intent_batch, project_observation_view


class _Descriptor(Protocol):
    component_id: str
    component_version: str
    api_version: str
    capability_digest: str | None
    distribution: str
    distribution_version: str
    entry_point_name: str
    entry_point_value: str


def _lock(descriptor: _Descriptor, config: dict[str, object], *, group: str) -> dict[str, object]:
    capability_digest = descriptor.capability_digest
    assert isinstance(capability_digest, str)
    return {
        "schema": "fastsim-config-component-lock/1",
        "identity": descriptor.component_id,
        "version": descriptor.component_version,
        "variant": "*",
        "manifest_sha256": "0" * 64,
        "api_version": descriptor.api_version,
        "capability_digest": capability_digest,
        "distribution": descriptor.distribution,
        "distribution_version": descriptor.distribution_version,
        "entry_point_group": group,
        "entry_point_name": descriptor.entry_point_name,
        "entry_point_value": descriptor.entry_point_value,
        "config": config,
    }


def _context() -> ControlContext:
    captured = time.monotonic_ns()
    sample = ObservationSample(
        key=ObservationKey("robot.joint_position"),
        entity_id=EntityId("robots.droid"),
        value=(0.0,) * 13,
        schema="joint.position@1",
        schema_version="1",
        shape=(13,),
        dtype="float64",
        frame="none",
        unit="rad",
        provider="unirobosim.joint-state",
        provider_version="1",
        run_id="run-1",
        generation=1,
        sim_tick=0,
        sim_time_s=0.0,
        sequence=1,
        captured_monotonic_ns=captured,
        provenance={"backend": "isaaclab"},
        freshness=Freshness.FRESH,
    )
    observation = ObservationSnapshot(
        "run-1",
        1,
        0,
        0.0,
        1,
        captured,
        "fastsim.observation/1",
        {"robot.joint_position": sample},
    )
    world = WorldStateSnapshot("run-1", 1, 0, 0.0, 1, captured, "fastsim.world-state/1", {})
    return ControlContext(
        "run-1",
        1,
        world,
        observation,
        WorldDependencyStamp(1, "scene-1", "collision-1"),
        ("robot.joint_position",),
    )


def test_config_is_expanded_locked_and_exact() -> None:
    assert ModelHostConfig.from_mapping({}) is None
    adapter = adapter_factory().descriptor
    transport = transport_factory().descriptor
    assert adapter.capability_digest is not None and transport.capability_digest is not None
    config = ModelHostConfig.from_mapping(
        {
            "policy": _lock(adapter, {"joint_indices": list(range(7))}, group="fastsim.model_adapters"),
            "transport": _lock(
                transport,
                {"endpoint": "tcp://127.0.0.1:9000"},
                group="fastsim.model_transports",
            ),
            "observations": {
                "mode": "explicit",
                "channels": {"joints": "robot.joint_position"},
            },
            "scheduling": {
                "mode": "receding_horizon",
                "inference_timeout_s": 2.0,
                "execution_timeout_s": None,
                "poll_interval_s": 0.001,
                "trigger_after_applied_frames": 20,
                "horizon_frames": 40,
                "max_requests": 2,
            },
        }
    )
    assert config is not None and config.scheduling.trigger_after_applied_frames == 20
    assert config.scheduling.execution_timeout_s is None
    with pytest.raises(ModelConfigurationError, match="expanded and locked"):
        ModelHostConfig.from_mapping({"preset": "model-preset://example"})


def test_projection_is_channel_limited_and_lowering_preserves_no_authority() -> None:
    context = _context()
    view = project_observation_view(context, required_channels=("robot.joint_position",))
    assert tuple(view.channels) == ("robot.joint_position",)
    batch = ControlIntentBatch(
        batch_id="batch-1",
        run_id=view.run_id,
        generation=view.generation,
        observation_id=view.observation_id,
        produced_at_monotonic_ns=time.monotonic_ns(),
        intents=(
            ControlIntent(
                "arm",
                "robot",
                "arm",
                "joint.passthrough@1",
                "joint.position@1",
                (IntentFrame(0.0, (0.0,) * 7, ("rad",) * 7),),
            ),
        ),
    )
    candidate = lower_intent_batch(batch, basis=context, producer="fastsim.model", producer_version="0.1.0")
    assert candidate.basis is context
    assert candidate.tracks[0].binding_role == "robot"
    assert not hasattr(batch, "session_id")
    assert not hasattr(batch, "generation_token")
    assert candidate.details["intent_schema"] == batch.schema_version


def test_locked_adapter_rejects_runtime_capability_drift() -> None:
    descriptor = adapter_factory().descriptor
    assert descriptor.capability_digest is not None
    reference = LockedComponentReference(
        schema="fastsim-config-component-lock/1",
        identity=descriptor.component_id,
        version=descriptor.component_version,
        variant="*",
        manifest_sha256="0" * 64,
        api_version=descriptor.api_version,
        capability_digest=descriptor.capability_digest,
        distribution=descriptor.distribution or "",
        distribution_version=descriptor.distribution_version or "",
        entry_point_group="fastsim.model_adapters",
        entry_point_name=descriptor.entry_point_name or "",
        entry_point_value=descriptor.entry_point_value or "",
        config={},
    )
    drifted = replace(descriptor, output_capabilities=("joint.velocity@1",))
    with pytest.raises(ModelComponentDiscoveryError, match="provenance/capabilities"):
        verify_adapter_lock(reference, drifted)


@pytest.mark.parametrize(
    "value,mode,accepted",
    [
        (True, "sequential", True),
        (False, "receding_horizon", True),
        ("true", "sequential", False),
        (1, "sequential", False),
        (True, "receding_horizon", False),
    ],
)
def test_physics_freeze_config_is_explicit_boolean_and_sequential(value, mode, accepted):
    raw = {
        "policy": _lock(
            adapter_factory().descriptor, {"joint_indices": list(range(7))}, group="fastsim.model_adapters"
        ),
        "transport": _lock(
            transport_factory().descriptor, {"endpoint": "tcp://127.0.0.1:9000"}, group="fastsim.model_transports"
        ),
        "observations": {"mode": "explicit", "channels": {"joint": "robot.joint_position"}},
        "scheduling": {
            "mode": mode,
            "inference_timeout_s": 2.0,
            "execution_timeout_s": None,
            "poll_interval_s": 0.001,
            "trigger_after_applied_frames": 20,
            "horizon_frames": 40,
            "max_requests": 3,
        },
    }
    raw["scheduling"]["pause_simulation_during_inference"] = value
    if accepted:
        assert ModelHostConfig.from_mapping(raw).scheduling.pause_simulation_during_inference is value
    else:
        with pytest.raises(ModelConfigurationError):
            ModelHostConfig.from_mapping(raw)
