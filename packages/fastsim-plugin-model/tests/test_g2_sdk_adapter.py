"""The G2-specific catalog keeps 1e channels on the pinned SDK wire."""

from __future__ import annotations

import hashlib
import time
from dataclasses import replace

import numpy as np
import pytest
import yaml
from fastsim_control_source_spi import ObservationChannel, ObservationView
from fastsim_model import ActionBatch, Actions
from fastsim_model.wire import actions_to_wire, observation_from_wire, pack, unpack
from fastsim_model_transport_spi import InferenceResponse

from fastsim_plugin_model.catalog import component_index
from fastsim_plugin_model.config import LockedComponentReference
from fastsim_plugin_model.discovery import InstalledModelComponentLoader
from fastsim_plugin_model.g2_sdk_adapter import G2_CHANNELS, adapter_factory


def _view() -> ObservationView:
    pixels = np.arange(36, dtype=np.uint8).reshape(3, 4, 3)
    pixels.flags.writeable = False
    channels = {
        key: ObservationChannel(
            key=key,
            entity_id="robots.g2" if key.startswith("robot.") else "sensors.camera",
            schema="joint.position@1" if key.startswith("robot.") else "sensor.camera.rgb@1",
            schema_version="1",
            shape=() if key.startswith("robot.") else pixels.shape,
            dtype="float64" if key.startswith("robot.") else "uint8",
            unit="m" if key.endswith(("joint_mobile_forward", "joint_mobile_side")) else "rad"
            if key.startswith("robot.") else "none",
            frame="none" if key.startswith("robot.") else "camera",
            provider="fixture",
            provider_version="1",
            freshness="fresh",
            age_ticks=0,
            value=0.25 if key.startswith("robot.") else pixels,
        )
        for key in G2_CHANNELS
    }
    return ObservationView(
        run_id="run-g2", generation=1, sim_tick=5, sim_time_s=0.1,
        sequence=3, captured_monotonic_ns=time.monotonic_ns(),
        observation_id="obs-g2", channels=channels,
    )


def _config() -> dict[str, object]:
    return {
        "required_channels": list(G2_CHANNELS),
        "instruction": "Complete the 1e coffee task.",
        "targets": {
            "base": {
                "binding_role": "robot", "resource_group": "mobile_base",
                "controller_id": "joint.passthrough@1", "command_space_id": "joint.position@1",
                "space": "joint.position",
            },
            "right": {
                "binding_role": "robot", "resource_group": "right_curobo",
                "controller_id": "joint.passthrough@1", "command_space_id": "joint.position@1",
                "space": "joint.position",
            },
        },
    }


def test_g2_sdk_request_preserves_three_rgb_and_eleven_joint_channels() -> None:
    factory = adapter_factory()
    assert factory.descriptor.required_observation_channels == ()
    assert len(factory.descriptor.optional_observation_channels) == 14
    view = _view()
    adapter = factory.create(_config())
    adapter.reset(run_id=view.run_id, generation=view.generation)
    now = time.monotonic_ns()
    request = adapter.build_request(
        view, request_id="req-g2", trace_id="trace-g2",
        created_monotonic_ns=now, deadline_monotonic_ns=now + 1_000_000_000,
    )
    actual = observation_from_wire(unpack(request.payload))
    assert set(actual.channels) == set(G2_CHANNELS)
    assert actual.instruction == "Complete the 1e coffee task."
    for camera in G2_CHANNELS[:3]:
        np.testing.assert_array_equal(actual.channels[camera].value, view.channels[camera].value)
    for joint in G2_CHANNELS[3:]:
        assert actual.channels[joint].value == 0.25


def test_g2_sdk_actions_preserve_base_mixed_units_and_right_arm() -> None:
    view = _view()
    adapter = adapter_factory().create(_config())
    adapter.reset(run_id=view.run_id, generation=view.generation)
    tracks = ActionBatch((
        Actions([[0.1, 0.2, 0.3]], 1 / 60, target="base", units=("m", "m", "rad")),
        Actions([[0.4] * 8], 1 / 60, target="right", units="rad"),
    ))
    response = InferenceResponse(
        response_id="resp-g2", request_id="req-g2", trace_id="trace-g2",
        run_id=view.run_id, generation=view.generation, observation_id=view.observation_id,
        produced_monotonic_ns=time.monotonic_ns(), payload_codec="fastsim-model-msgpack/1",
        payload=pack(actions_to_wire(tracks)),
    )
    result = adapter.decode_response(response, observation=view)
    assert tuple(intent.resource_group for intent in result.intents) == ("mobile_base", "right_curobo")
    assert result.intents[0].frames[0].units == ("m", "m", "rad")
    assert result.intents[1].frames[0].values == (0.4,) * 8
    with pytest.raises(ValueError, match="basis"):
        adapter.decode_response(replace(response, generation=2), observation=view)


def test_g2_sdk_rejects_undeclared_or_missing_channels() -> None:
    config = _config()
    config["required_channels"] = ["camera.rgb"]
    with pytest.raises(ValueError, match="declared G2"):
        adapter_factory().create(config)
    adapter = adapter_factory().create(_config())
    view = _view()
    adapter.reset(run_id=view.run_id, generation=view.generation)
    with pytest.raises(ValueError, match="absent"):
        adapter.build_request(
            replace(view, channels={}), request_id="req-g2", trace_id="trace-g2",
            created_monotonic_ns=time.monotonic_ns(), deadline_monotonic_ns=time.monotonic_ns() + 1_000_000_000,
        )


def test_g2_sdk_catalog_lock_matches_installed_factory() -> None:
    descriptor = adapter_factory().descriptor
    index_path = component_index()
    index = yaml.safe_load(index_path.read_text())
    release = index["components"][descriptor.component_id]["releases"][descriptor.component_version]
    manifest = index_path.with_name(release["manifest"])
    assert hashlib.sha256(manifest.read_bytes()).hexdigest() == release["sha256"]
    data = yaml.safe_load(manifest.read_text())
    assert data["semantics"]["config_component"]["capability_digest"] == descriptor.capability_digest
    lock = LockedComponentReference(
        schema="fastsim-config-component-lock/1",
        identity=descriptor.component_id,
        version=descriptor.component_version,
        variant="*",
        manifest_sha256=release["sha256"],
        api_version=descriptor.api_version,
        capability_digest=descriptor.capability_digest,
        distribution=descriptor.distribution,
        distribution_version=descriptor.distribution_version,
        entry_point_group="fastsim.model_adapters",
        entry_point_name=descriptor.entry_point_name,
        entry_point_value=descriptor.entry_point_value,
        config=_config(),
    )
    assert InstalledModelComponentLoader().load_adapter(lock).descriptor == descriptor
