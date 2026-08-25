from __future__ import annotations

from dataclasses import FrozenInstanceError

import pytest

from fastsim_model_transport_spi import (
    InferenceRequest,
    InferenceResponse,
    ModelTransportContractError,
    ModelTransportDescriptor,
    validate_response_basis,
)


def _request() -> InferenceRequest:
    source = {"joints": [0.0, 0.1]}
    request = InferenceRequest(
        request_id="request-1",
        trace_id="trace-1",
        run_id="run-1",
        generation=1,
        observation_id="obs-sha256:a",
        created_monotonic_ns=10,
        deadline_monotonic_ns=20,
        payload_codec="fastsim.reference-joint-json@1",
        payload=source,
    )
    source["joints"][0] = 9.0
    return request


def test_envelopes_are_deeply_immutable_and_basis_bound() -> None:
    request = _request()
    assert request.payload["joints"] == (0.0, 0.1)  # type: ignore[index]
    response = InferenceResponse(
        response_id="response-1",
        request_id=request.request_id,
        trace_id=request.trace_id,
        run_id=request.run_id,
        generation=request.generation,
        observation_id=request.observation_id,
        produced_monotonic_ns=15,
        payload_codec="fastsim.reference-joint-json@1",
        payload={"frames": [[0.1, 0.2]]},
    )
    validate_response_basis(request, response)
    with pytest.raises(FrozenInstanceError):
        request.generation = 2  # type: ignore[misc]
    with pytest.raises(ModelTransportContractError, match="basis differs"):
        validate_response_basis(
            request,
            InferenceResponse(
                "response-2",
                "request-other",
                request.trace_id,
                request.run_id,
                request.generation,
                request.observation_id,
                15,
                request.payload_codec,
                {"frames": [[0.1, 0.2]]},
            ),
        )


def test_response_error_shape_and_descriptor_are_strict() -> None:
    with pytest.raises(ModelTransportContractError, match="requires payload"):
        InferenceResponse("r", "q", "t", "run", 1, "obs", 1, "json@1", None)
    descriptor = ModelTransportDescriptor(
        component_id="model-transport://fastsim/tcp-json",
        component_version="0.1.0",
        request_codecs=("json@1",),
        response_codecs=("json@1",),
        capabilities=("remote",),
        config_schema={"type": "object"},
    )
    assert descriptor.max_inflight == 1
    with pytest.raises(TypeError):
        descriptor.config_schema["x"] = "y"  # type: ignore[index]
