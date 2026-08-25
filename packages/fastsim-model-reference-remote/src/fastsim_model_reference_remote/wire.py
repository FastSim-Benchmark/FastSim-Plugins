"""Bounded JSON-lines wire codec for the deterministic reference service."""

from __future__ import annotations

from collections.abc import Mapping
from typing import cast

from fastsim_control_source_spi import PortableValue
from fastsim_model_transport_spi import InferenceRequest, InferenceResponse


def request_to_mapping(request: InferenceRequest) -> dict[str, object]:
    if not isinstance(request, InferenceRequest):
        raise TypeError("wire encoder requires InferenceRequest")
    if not isinstance(request.payload, Mapping):
        raise ValueError("reference JSON transport requires a mapping request payload")
    return {
        "schema_version": request.schema_version,
        "request_id": request.request_id,
        "trace_id": request.trace_id,
        "run_id": request.run_id,
        "generation": request.generation,
        "observation_id": request.observation_id,
        "created_monotonic_ns": request.created_monotonic_ns,
        "deadline_monotonic_ns": request.deadline_monotonic_ns,
        "payload_codec": request.payload_codec,
        "payload": _plain_mapping(request.payload),
        "metadata": _plain_mapping(request.metadata),
    }


def request_from_mapping(value: Mapping[str, object]) -> InferenceRequest:
    _exact_keys(
        value,
        {
            "schema_version",
            "request_id",
            "trace_id",
            "run_id",
            "generation",
            "observation_id",
            "created_monotonic_ns",
            "deadline_monotonic_ns",
            "payload_codec",
            "payload",
            "metadata",
        },
        "request",
    )
    return InferenceRequest(
        request_id=_str(value["request_id"], "request_id"),
        trace_id=_str(value["trace_id"], "trace_id"),
        run_id=_str(value["run_id"], "run_id"),
        generation=_int(value["generation"], "generation"),
        observation_id=_str(value["observation_id"], "observation_id"),
        created_monotonic_ns=_int(value["created_monotonic_ns"], "created_monotonic_ns"),
        deadline_monotonic_ns=_int(value["deadline_monotonic_ns"], "deadline_monotonic_ns"),
        payload_codec=_str(value["payload_codec"], "payload_codec"),
        payload=_mapping(value["payload"], "payload"),
        metadata=_mapping(value["metadata"], "metadata"),
        schema_version=_str(value["schema_version"], "schema_version"),
    )


def response_to_mapping(response: InferenceResponse) -> dict[str, object]:
    if not isinstance(response, InferenceResponse):
        raise TypeError("wire encoder requires InferenceResponse")
    if response.payload is not None and not isinstance(response.payload, Mapping):
        raise ValueError("reference JSON transport requires a mapping response payload")
    return {
        "schema_version": response.schema_version,
        "response_id": response.response_id,
        "request_id": response.request_id,
        "trace_id": response.trace_id,
        "run_id": response.run_id,
        "generation": response.generation,
        "observation_id": response.observation_id,
        "produced_monotonic_ns": response.produced_monotonic_ns,
        "payload_codec": response.payload_codec,
        "payload": None if response.payload is None else _plain_mapping(response.payload),
        "status": response.status,
        "error_code": response.error_code,
        "error_message": response.error_message,
        "metadata": _plain_mapping(response.metadata),
    }


def response_from_mapping(value: Mapping[str, object]) -> InferenceResponse:
    _exact_keys(
        value,
        {
            "schema_version",
            "response_id",
            "request_id",
            "trace_id",
            "run_id",
            "generation",
            "observation_id",
            "produced_monotonic_ns",
            "payload_codec",
            "payload",
            "status",
            "error_code",
            "error_message",
            "metadata",
        },
        "response",
    )
    payload_raw = value["payload"]
    payload = None if payload_raw is None else _mapping(payload_raw, "payload")
    return InferenceResponse(
        response_id=_str(value["response_id"], "response_id"),
        request_id=_str(value["request_id"], "request_id"),
        trace_id=_str(value["trace_id"], "trace_id"),
        run_id=_str(value["run_id"], "run_id"),
        generation=_int(value["generation"], "generation"),
        observation_id=_str(value["observation_id"], "observation_id"),
        produced_monotonic_ns=_int(value["produced_monotonic_ns"], "produced_monotonic_ns"),
        payload_codec=_str(value["payload_codec"], "payload_codec"),
        payload=payload,
        status=_str(value["status"], "status"),
        error_code=_optional_str(value["error_code"], "error_code"),
        error_message=_optional_str(value["error_message"], "error_message"),
        metadata=_mapping(value["metadata"], "metadata"),
        schema_version=_str(value["schema_version"], "schema_version"),
    )


def _plain_mapping(value: Mapping[str, PortableValue]) -> dict[str, object]:
    return {key: _plain(item) for key, item in value.items()}


def _plain(value: PortableValue) -> object:
    if isinstance(value, Mapping):
        return _plain_mapping(value)
    if isinstance(value, tuple):
        return [_plain(item) for item in value]
    return value


def _mapping(value: object, label: str) -> Mapping[str, PortableValue]:
    if not isinstance(value, Mapping) or any(type(key) is not str for key in value):
        raise ValueError(f"wire {label} must be a string-keyed mapping")
    return cast(Mapping[str, PortableValue], value)


def _str(value: object, label: str) -> str:
    if type(value) is not str:
        raise ValueError(f"wire {label} must be a string")
    return value


def _optional_str(value: object, label: str) -> str | None:
    if value is None:
        return None
    return _str(value, label)


def _int(value: object, label: str) -> int:
    if type(value) is not int:
        raise ValueError(f"wire {label} must be an integer")
    return value


def _exact_keys(value: Mapping[str, object], expected: set[str], label: str) -> None:
    if set(value) != expected:
        raise ValueError(f"wire {label} fields are invalid")


__all__ = (
    "request_from_mapping",
    "request_to_mapping",
    "response_from_mapping",
    "response_to_mapping",
)
