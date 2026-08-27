"""Deterministic DROID joint semantic adapter used by conformance verticals."""

from __future__ import annotations

import math
from collections.abc import Mapping, Sequence
from dataclasses import replace

from fastsim_control_source_spi import ControlIntent, ControlIntentBatch, IntentFrame, ObservationView
from fastsim_model_adapter_spi import (
    ModelAdapterDescriptor,
    ModelSemanticAdapter,
    model_adapter_capability_digest,
)
from fastsim_model_transport_spi import InferenceRequest, InferenceResponse

from ._contract import ADAPTER_ID, ADAPTER_VERSION, REFERENCE_CODEC

_DESCRIPTOR = ModelAdapterDescriptor(
    component_id=ADAPTER_ID,
    component_version=ADAPTER_VERSION,
    required_observation_channels=("robot.joint_position",),
    request_codecs=(REFERENCE_CODEC,),
    response_codecs=(REFERENCE_CODEC,),
    output_capabilities=("joint.position@1",),
    config_schema={
        "type": "object",
        "additionalProperties": False,
        "properties": {
            "binding_role": {"type": "string"},
            "resource_group": {"type": "string"},
            "controller_id": {"type": "string"},
            "command_space_id": {"type": "string"},
            "horizon_frames": {"type": "integer", "minimum": 1, "maximum": 4096},
            "frame_dt_s": {"type": "number", "exclusiveMinimum": 0.0},
            "joint_indices": {
                "type": "array",
                "minItems": 7,
                "maxItems": 7,
                "uniqueItems": True,
                "items": {"type": "integer", "minimum": 0},
            },
        },
    },
    distribution="fastsim-model-reference-remote",
    distribution_version=ADAPTER_VERSION,
    entry_point_name=ADAPTER_ID,
    entry_point_value="fastsim_model_reference_remote.adapter:adapter_factory",
)
_DESCRIPTOR = replace(_DESCRIPTOR, capability_digest=model_adapter_capability_digest(_DESCRIPTOR))


class ReferenceJointAdapter:
    __slots__ = (
        "_binding_role",
        "_closed",
        "_command_space_id",
        "_controller_id",
        "_frame_dt_s",
        "_generation",
        "_horizon_frames",
        "_joint_indices",
        "_observation_channel",
        "_request_index",
        "_resource_group",
        "_run_id",
    )

    def __init__(self, config: Mapping[str, object]) -> None:
        allowed = {
            "binding_role",
            "resource_group",
            "controller_id",
            "command_space_id",
            "horizon_frames",
            "frame_dt_s",
            "joint_indices",
        }
        if set(config) - allowed:
            raise ValueError("reference adapter config contains unknown fields")
        self._observation_channel = "robot.joint_position"
        self._binding_role = _text(config.get("binding_role", "robot"), "binding role")
        self._resource_group = _text(config.get("resource_group", "arm"), "resource group")
        self._controller_id = _text(config.get("controller_id", "joint.passthrough@1"), "controller")
        self._command_space_id = _text(config.get("command_space_id", "joint.position@1"), "command space")
        self._horizon_frames = _bounded_int(config.get("horizon_frames", 40), "horizon_frames", 1, 4096)
        self._frame_dt_s = _positive_float(config.get("frame_dt_s", 1.0 / 60.0), "frame_dt_s")
        indices = config.get("joint_indices", tuple(range(7)))
        if not isinstance(indices, Sequence) or isinstance(indices, (str, bytes)):
            raise ValueError("joint_indices must be a sequence")
        self._joint_indices = tuple(_bounded_int(item, "joint index", 0, 65_535) for item in indices)
        if len(self._joint_indices) != 7 or len(set(self._joint_indices)) != 7:
            raise ValueError("joint_indices must contain exactly seven unique indexes")
        self._request_index = 0
        self._run_id: str | None = None
        self._generation: int | None = None
        self._closed = False
        assert isinstance(self, ModelSemanticAdapter)

    @property
    def descriptor(self) -> ModelAdapterDescriptor:
        return _DESCRIPTOR

    def build_request(
        self,
        observation: ObservationView,
        *,
        request_id: str,
        trace_id: str,
        created_monotonic_ns: int,
        deadline_monotonic_ns: int,
    ) -> InferenceRequest:
        if not isinstance(observation, ObservationView):
            raise TypeError("reference adapter requires ObservationView")
        if self._closed:
            raise RuntimeError("reference adapter is closed")
        if (self._run_id, self._generation) != (observation.run_id, observation.generation):
            raise RuntimeError("reference adapter must be reset for the current generation")
        channel = observation.require(self._observation_channel)
        all_positions = _numeric_vector(channel.value, "joint observation")
        if tuple(channel.shape) != (len(all_positions),):
            raise ValueError("joint observation shape differs from its value")
        if max(self._joint_indices) >= len(all_positions):
            raise ValueError("joint_indices exceed the canonical observation shape")
        positions = tuple(all_positions[index] for index in self._joint_indices)
        self._request_index += 1
        return InferenceRequest(
            request_id=request_id,
            trace_id=trace_id,
            run_id=observation.run_id,
            generation=observation.generation,
            observation_id=observation.observation_id,
            created_monotonic_ns=created_monotonic_ns,
            deadline_monotonic_ns=deadline_monotonic_ns,
            payload_codec=REFERENCE_CODEC,
            payload={
                "request_index": self._request_index,
                "observation_sequence": observation.sequence,
                "sim_tick": observation.sim_tick,
                "joint_positions": positions,
                "horizon_frames": self._horizon_frames,
                "frame_dt_s": self._frame_dt_s,
            },
            metadata={"adapter": ADAPTER_ID},
        )

    def decode_response(
        self,
        response: InferenceResponse,
        *,
        observation: ObservationView,
    ) -> ControlIntentBatch:
        if not isinstance(response, InferenceResponse) or not isinstance(observation, ObservationView):
            raise TypeError("reference adapter requires canonical response and observation")
        response.require_success()
        if response.payload_codec != REFERENCE_CODEC or not isinstance(response.payload, Mapping):
            raise ValueError("reference adapter received an incompatible response payload")
        if (
            response.run_id,
            response.generation,
            response.observation_id,
        ) != (observation.run_id, observation.generation, observation.observation_id):
            raise ValueError("reference response differs from its observation basis")
        payload = response.payload
        if set(payload) != {"request_index", "frames"}:
            raise ValueError("reference response payload fields are invalid")
        request_index = _bounded_int(payload["request_index"], "request_index", 1, 1_000_000_000)
        frames_raw = payload["frames"]
        if not isinstance(frames_raw, Sequence) or isinstance(frames_raw, (str, bytes)):
            raise ValueError("reference response frames must be a sequence")
        if len(frames_raw) != self._horizon_frames:
            raise ValueError("reference response horizon differs from adapter configuration")
        frames: list[IntentFrame] = []
        for index, raw in enumerate(frames_raw):
            if not isinstance(raw, Mapping) or set(raw) != {"time_from_start_s", "values", "units"}:
                raise ValueError("reference response frame fields are invalid")
            values = _numeric_vector(raw["values"], "frame values")
            units_raw = raw["units"]
            if not isinstance(units_raw, Sequence) or isinstance(units_raw, (str, bytes)):
                raise ValueError("reference response units must be a sequence")
            units = tuple(_text(unit, "frame unit") for unit in units_raw)
            if len(values) != len(self._joint_indices) or len(units) != len(self._joint_indices):
                raise ValueError("reference response frame must contain exactly seven values and units")
            expected_time = index * self._frame_dt_s
            actual_time = _non_negative_float(raw["time_from_start_s"], "frame time")
            if not math.isclose(actual_time, expected_time, rel_tol=0.0, abs_tol=1e-12):
                raise ValueError("reference response frame timing is non-canonical")
            frames.append(IntentFrame(actual_time, values, units))
        intent = ControlIntent(
            intent_id=f"{response.request_id}-arm",
            binding_role=self._binding_role,
            resource_group=self._resource_group,
            controller_id=self._controller_id,
            command_space_id=self._command_space_id,
            frames=tuple(frames),
        )
        return ControlIntentBatch(
            batch_id=response.response_id,
            run_id=response.run_id,
            generation=response.generation,
            observation_id=response.observation_id,
            produced_at_monotonic_ns=response.produced_monotonic_ns,
            intents=(intent,),
            details={"request_id": response.request_id, "request_index": request_index},
        )

    def reset(self, *, run_id: str, generation: int) -> None:
        if self._closed:
            raise RuntimeError("reference adapter is closed")
        if type(run_id) is not str or not run_id or type(generation) is not int or generation <= 0:
            raise ValueError("reference adapter reset requires run_id and positive generation")
        if self._run_id is not None and run_id != self._run_id:
            raise RuntimeError("reference adapter cannot cross Run identity")
        if self._generation is not None and generation < self._generation:
            raise RuntimeError("reference adapter rejects generation rollback")
        self._run_id = run_id
        self._generation = generation
        self._request_index = 0

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._request_index = 0
        self._run_id = None
        self._generation = None


class ReferenceJointAdapterFactory:
    @property
    def descriptor(self) -> ModelAdapterDescriptor:
        return _DESCRIPTOR

    def create(self, config: Mapping[str, object]) -> ReferenceJointAdapter:
        return ReferenceJointAdapter(config)


def adapter_factory() -> ReferenceJointAdapterFactory:
    return ReferenceJointAdapterFactory()


def _numeric_vector(value: object, label: str) -> tuple[float, ...]:
    if hasattr(value, "tolist"):
        value = value.tolist()
    if not isinstance(value, Sequence) or isinstance(value, (str, bytes)):
        raise ValueError(f"{label} must be a numeric sequence")
    result = tuple(_finite_float(item, label) for item in value)
    if not result:
        raise ValueError(f"{label} cannot be empty")
    return result


def _text(value: object, label: str) -> str:
    if type(value) is not str or not value:
        raise ValueError(f"{label} must be a non-empty string")
    return value


def _bounded_int(value: object, label: str, minimum: int, maximum: int) -> int:
    if type(value) is not int or not minimum <= value <= maximum:
        raise ValueError(f"{label} must be an integer in [{minimum}, {maximum}]")
    return value


def _finite_float(value: object, label: str) -> float:
    if not isinstance(value, (int, float)) or isinstance(value, bool) or not math.isfinite(float(value)):
        raise ValueError(f"{label} must be finite numeric")
    return float(value)


def _positive_float(value: object, label: str) -> float:
    result = _finite_float(value, label)
    if result <= 0.0:
        raise ValueError(f"{label} must be positive")
    return result


def _non_negative_float(value: object, label: str) -> float:
    result = _finite_float(value, label)
    if result < 0.0:
        raise ValueError(f"{label} must be non-negative")
    return result


__all__ = ("ReferenceJointAdapter", "ReferenceJointAdapterFactory", "adapter_factory")
