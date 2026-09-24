"""SDK wire adapter for the channels published by the 1e G2 scene.

This adapter changes channel authorization only.  The model service still
receives the pinned FastSim-Model ``Observation`` and returns ``ActionBatch``;
it has no access to simulator state outside the configured observation view.
"""

from __future__ import annotations

from collections.abc import Mapping
from dataclasses import replace
from uuid import uuid4

from fastsim_control_source_spi import ControlIntent, ControlIntentBatch, IntentFrame, ObservationView
from fastsim_model import Channel, Observation
from fastsim_model.wire import actions_from_wire, observation_to_wire, pack, unpack
from fastsim_model_adapter_spi import ModelAdapterDescriptor, model_adapter_capability_digest
from fastsim_model_transport_spi import InferenceRequest, InferenceResponse

ADAPTER_ID = "model-adapter://fastsim/g2-sdk"
ADAPTER_VERSION = "0.1.0"
CODEC = "fastsim-model-msgpack/1"
G2_CHANNELS = (
    "sensors.camera.camera.rgb",
    "sensors.camera_wide.camera.rgb",
    "sensors.camera_coffee.camera.rgb",
    "robot.joint_position.joint_mobile_forward",
    "robot.joint_position.joint_mobile_side",
    "robot.joint_position.joint_mobile_yaw",
    "robot.joint_position.idx61_arm_r_joint1",
    "robot.joint_position.idx62_arm_r_joint2",
    "robot.joint_position.idx63_arm_r_joint3",
    "robot.joint_position.idx64_arm_r_joint4",
    "robot.joint_position.idx65_arm_r_joint5",
    "robot.joint_position.idx66_arm_r_joint6",
    "robot.joint_position.idx67_arm_r_joint7",
    "robot.joint_position.idx71_gripper_r_inner_joint1",
)
_TARGET_FIELDS = frozenset(("binding_role", "resource_group", "controller_id", "command_space_id", "space"))
_TARGET_SCHEMA = {
    "type": "object",
    "additionalProperties": False,
    "required": sorted(_TARGET_FIELDS),
    "properties": {name: {"type": "string"} for name in sorted(_TARGET_FIELDS)},
}
ADAPTER_SCHEMA = {
    "type": "object",
    "additionalProperties": False,
    "required": ["required_channels", "targets"],
    "properties": {
        "required_channels": {
            "type": "array",
            "minItems": 1,
            "uniqueItems": True,
            "items": {"type": "string", "enum": list(G2_CHANNELS)},
        },
        "targets": {"type": "object", "additionalProperties": _TARGET_SCHEMA},
        "instruction": {"type": "string"},
    },
}
_DESCRIPTOR = ModelAdapterDescriptor(
    component_id=ADAPTER_ID,
    component_version=ADAPTER_VERSION,
    required_observation_channels=(),
    optional_observation_channels=G2_CHANNELS,
    request_codecs=(CODEC,),
    response_codecs=(CODEC,),
    output_capabilities=("configured.control-intent@1",),
    config_schema=ADAPTER_SCHEMA,
    distribution="fastsim-plugin-model",
    distribution_version="0.2.10",
    entry_point_name=ADAPTER_ID,
    entry_point_value="fastsim_plugin_model.g2_sdk_adapter:adapter_factory",
)
_DESCRIPTOR = replace(_DESCRIPTOR, capability_digest=model_adapter_capability_digest(_DESCRIPTOR))


def _text(value: object, label: str) -> str:
    if type(value) is not str or not value:
        raise ValueError(f"{label} must be a nonempty string")
    return value


class G2SDKAdapter:
    """Project selected G2 channels and convert SDK actions to control intents."""

    def __init__(self, config: Mapping[str, object]) -> None:
        if set(config) - {"required_channels", "targets", "instruction"}:
            raise ValueError("unknown G2 adapter config fields")
        channels = config.get("required_channels")
        if not isinstance(channels, (list, tuple)) or not channels:
            raise ValueError("required_channels must be a nonempty sequence")
        self._channels = tuple(_text(key, "channel") for key in channels)
        if len(set(self._channels)) != len(self._channels) or set(self._channels) - set(G2_CHANNELS):
            raise ValueError("required_channels must be unique declared G2 channels")
        targets = config.get("targets")
        if not isinstance(targets, Mapping) or not targets:
            raise ValueError("targets must be a nonempty mapping")
        self._targets: dict[str, dict[str, str]] = {}
        resources: set[tuple[str, str]] = set()
        for name, binding in targets.items():
            target_name = _text(name, "target name")
            if not isinstance(binding, Mapping) or set(binding) != _TARGET_FIELDS:
                raise ValueError(f"target {target_name!r} requires exactly {sorted(_TARGET_FIELDS)}")
            parsed = {key: _text(value, key) for key, value in binding.items()}
            resource = (parsed["binding_role"], parsed["resource_group"])
            if resource in resources:
                raise ValueError("target bindings must address distinct resources")
            resources.add(resource)
            self._targets[target_name] = parsed
        instruction = config.get("instruction", "")
        if not isinstance(instruction, str):
            raise ValueError("instruction must be a string")
        self._instruction = instruction
        self._basis: tuple[str, int] | None = None
        self._closed = False

    @property
    def descriptor(self) -> ModelAdapterDescriptor:
        return _DESCRIPTOR

    def _check(self, observation: ObservationView) -> None:
        if self._closed:
            raise RuntimeError("adapter is closed")
        if not isinstance(observation, ObservationView):
            raise TypeError("adapter requires ObservationView")
        if self._basis != (observation.run_id, observation.generation):
            raise RuntimeError("adapter must be reset for this run/generation")

    def build_request(
        self,
        observation: ObservationView,
        *,
        request_id: str,
        trace_id: str,
        created_monotonic_ns: int,
        deadline_monotonic_ns: int,
    ) -> InferenceRequest:
        self._check(observation)
        channels: dict[str, Channel] = {}
        for key in self._channels:
            sample = observation.require(key)
            if sample.value is None:
                raise ValueError(f"required G2 observation channel {key!r} is empty")
            channels[key] = Channel(
                value=sample.value,
                shape=sample.shape,
                dtype=sample.dtype,
                unit=sample.unit,
                frame=sample.frame,
            )
        model_observation = Observation(
            channels=channels,
            run_id=observation.run_id,
            generation=observation.generation,
            observation_id=observation.observation_id,
            sim_tick=observation.sim_tick,
            sim_time_s=observation.sim_time_s,
            sequence=observation.sequence,
            instruction=self._instruction,
        )
        return InferenceRequest(
            request_id=request_id,
            trace_id=trace_id,
            run_id=observation.run_id,
            generation=observation.generation,
            observation_id=observation.observation_id,
            created_monotonic_ns=created_monotonic_ns,
            deadline_monotonic_ns=deadline_monotonic_ns,
            payload_codec=CODEC,
            payload=pack(observation_to_wire(model_observation)),
        )

    def decode_response(self, response: InferenceResponse, *, observation: ObservationView) -> ControlIntentBatch:
        self._check(observation)
        if not isinstance(response, InferenceResponse):
            raise TypeError("adapter requires InferenceResponse")
        response.require_success()
        if (response.run_id, response.generation, response.observation_id) != (
            observation.run_id,
            observation.generation,
            observation.observation_id,
        ):
            raise ValueError("response differs from observation basis")
        if response.payload_codec != CODEC or not isinstance(response.payload, bytes):
            raise ValueError("response requires SDK binary codec")
        batch = actions_from_wire(unpack(response.payload))
        intents: list[ControlIntent] = []
        for track in batch.tracks:
            if track.target not in self._targets:
                raise ValueError(f"unknown model action target {track.target!r}")
            target = self._targets[track.target]
            if track.space != target["space"]:
                raise ValueError(f"action space does not match target {track.target!r}")
            values = track.values
            units = (track.units,) * values.shape[1] if isinstance(track.units, str) else tuple(track.units)
            intents.append(
                ControlIntent(
                    intent_id=f"intent-{uuid4().hex}",
                    binding_role=target["binding_role"],
                    resource_group=target["resource_group"],
                    controller_id=target["controller_id"],
                    command_space_id=target["command_space_id"],
                    frames=tuple(
                        IntentFrame(
                            index * track.step_duration_s,
                            tuple(float(value) for value in row),
                            units,
                            track.frame,
                        )
                        for index, row in enumerate(values)
                    ),
                )
            )
        return ControlIntentBatch(
            batch_id=response.response_id,
            run_id=response.run_id,
            generation=response.generation,
            observation_id=response.observation_id,
            produced_at_monotonic_ns=response.produced_monotonic_ns,
            intents=tuple(intents),
            details={"request_id": response.request_id},
        )

    def reset(self, *, run_id: str, generation: int) -> None:
        if self._closed:
            raise RuntimeError("adapter is closed")
        _text(run_id, "run_id")
        if type(generation) is not int or generation <= 0:
            raise ValueError("generation must be a positive integer")
        if self._basis is not None and (run_id != self._basis[0] or generation < self._basis[1]):
            raise ValueError("adapter cannot cross runs or roll back generation")
        self._basis = (run_id, generation)

    def close(self) -> None:
        self._closed = True
        self._basis = None


class G2SDKAdapterFactory:
    @property
    def descriptor(self) -> ModelAdapterDescriptor:
        return _DESCRIPTOR

    def create(self, config: Mapping[str, object]) -> G2SDKAdapter:
        return G2SDKAdapter(config)


def adapter_factory() -> G2SDKAdapterFactory:
    return G2SDKAdapterFactory()
