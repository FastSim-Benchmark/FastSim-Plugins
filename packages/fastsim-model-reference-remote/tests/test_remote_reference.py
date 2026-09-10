from __future__ import annotations

import asyncio
import hashlib
import json
import time
from collections.abc import Mapping
from contextlib import suppress

import pytest
from fastsim_control_source_spi import ObservationChannel, ObservationView
from fastsim_model_transport_spi import InferenceResponse

from fastsim_model_reference_remote.adapter import ReferenceJointAdapter
from fastsim_model_reference_remote.catalog import component_index
from fastsim_model_reference_remote.service import DeterministicReferenceModelService
from fastsim_model_reference_remote.transport import ReferenceTcpTransport
from fastsim_model_reference_remote.wire import request_from_mapping, response_to_mapping


def test_catalog_preserves_released_components_and_publishes_model_host_029_preset() -> None:
    catalog = component_index().parent
    expected = {
        "adapter-0.1.0.yaml": "a8d8a6611a281529094ed72d7edc66d80cf506f50eacd277b173fcaf5316985d",
        "adapter-0.1.1.yaml": "f3eb758a8058d6f3daf0a22020f6c474c24d9f57b6c5b9612b050140341528ea",
        "adapter-0.1.2.yaml": "609e544ae4421191ba09bdff705276c93ef1a82bc1cda0dbab1f92d40fbd15cd",
        "adapter-0.1.3.yaml": "0f8cecef6ab9875d3284073a964d91739849f0180a05333334dc12f0e75381b7",
        "adapter-0.1.4.yaml": "53230fac2ebe567bc5f08eed3e83d3b7ac0063d5892ff11bfcaa5051a5d921f1",
        "adapter-0.1.5.yaml": "1e66225827b87bfcb0c5494792a6213bcc9f7af993dd7e015fafc557bdf5546c",
        "adapter-0.1.6.yaml": "d9469b8b533e0b8cefa4e7a178a0cb0bc734e0c459a57f12f5926698e1c23908",
        "adapter-0.1.7.yaml": "4ec230fe5c12ec221edb9d46769973b6df731b5d299e525a1cf3117b1ce6f1b7",
        "adapter-0.1.8.yaml": "d2611038d930899a254bd097ec2fa2de214c0e5c2b673be57963cae93b77d11b",
        "adapter.yaml": "3f67097736260d3a4fa5fba040c4885e32526cb4ac76336f003746bc15943368",
        "transport-0.1.0.yaml": "b773f4ec5aa26116090ff045b945d416b69396c64cf46a8cc46a2a3e87c4a0ce",
        "transport-0.1.1.yaml": "521f94cb9afc14099bf0def0ba6c028b5a4754e19a49af3283b7ea4b93d37d5f",
        "transport-0.1.2.yaml": "55f7a3490ac48505141b980c4d3295e1e88251a020e1cc80c0ccae5db9964cd4",
        "transport-0.1.3.yaml": "21042289cfa7df587435b4cc90954a1c16b20b8a9cc705181107ce788145a7c3",
        "transport-0.1.4.yaml": "4063f06b963423d84d27005fcdc94d8c93b74b4edb3a8392b75649bb4a968133",
        "transport-0.1.5.yaml": "0f44bbaa31ae82a6d8a3c81fd585d6c6eb7ce274f37a0461b176c52c98a3a03f",
        "transport-0.1.6.yaml": "74bae9abbac98fd30166c50fe20fee32564564cf65b1c64bf70a772fa7aa7202",
        "transport-0.1.7.yaml": "892fcd25a87e2beb997571b1647a96de34b7fe1d88fa4413979b34c279f9b473",
        "transport-0.1.8.yaml": "b8e4ac14fc2f5da6e63cee7d3baa5e52f327e6c4641d04b3f055aba1a2a24a9b",
        "transport.yaml": "4b450fb4f2b6871fdd299337479ede88b138940b5344812c0bc08750c6591141",
        "preset-0.1.0.yaml": "247c75e0c5f0767c09f328f4eccb9f1d95db1e1d58cfcf01d13e29833ad3ee1a",
        "preset-0.1.1.yaml": "66493a5058e2429a44aa6f6c644599220d5e7a0368325b422170e1348d29952d",
        "preset-0.1.2.yaml": "b34579acccb26447f232064d861d3687d81d2cdd89d157197a9d13d97d68a5a4",
        "preset-0.1.3.yaml": "e5c3a16e35ee6679c40051507f20e13d47ebd9cf68c148a294368961447ea7dc",
        "preset-0.1.4.yaml": "eb27cc8bcbf9301e11d9fb433265c60d3ca582c680323d9613ddbe7e89d06f83",
        "preset-0.1.5.yaml": "2fad036c51a669f22107cb146567224386d340f98368e19adcc2f8cb4ea60ce5",
        "preset-0.1.6.yaml": "723e26caba0a95e5b88e168f523a39ca2207303b0f3322d6117b46a7b062428b",
        "preset-0.1.7.yaml": "c0e9cf477c67fd6a457f723f457cf5d0713df49acfa3837584a289892e0ae138",
        "preset-0.1.8.yaml": "7054dcb1ab902f637eba97852141f15dfa34840699b02e09d9e694fcac7b52c5",
        "preset.yaml": "d40cdcfbe21ff04928ec44d36f5b549b2aa45c23c98bd7244e8df6c8117e889d",
    }
    index = component_index().read_text(encoding="utf-8")
    for name, digest in expected.items():
        assert hashlib.sha256((catalog / name).read_bytes()).hexdigest() == digest
        assert digest in index
    assert index.count("stable: 0.1.4") == 0
    assert index.count("stable: 0.1.9") == 3
    preset = (catalog / "preset.yaml").read_text(encoding="utf-8")
    assert "identity: plugin://fastsim/model" in preset
    assert "version: 0.2.9" in preset


def _observation(sequence: int = 1) -> ObservationView:
    channel = ObservationChannel(
        key="robot.joint_position",
        entity_id="robots.droid",
        schema="joint.position@1",
        schema_version="1",
        shape=(7,),
        dtype="float32",
        unit="rad",
        frame="none",
        provider="unirobosim.joint-state",
        provider_version="1",
        freshness="fresh",
        age_ticks=0,
        value=(0.0, -0.2, 0.0, -1.8, 0.0, 1.6, 0.7),
    )
    return ObservationView(
        run_id="run-1",
        generation=1,
        sim_tick=sequence - 1,
        sim_time_s=(sequence - 1) / 60.0,
        sequence=sequence,
        captured_monotonic_ns=time.monotonic_ns(),
        observation_id=f"obs-sha256:{sequence}",
        channels={channel.key: channel},
    )


def test_real_tcp_service_receives_adapter_request_and_returns_40_intent_frames() -> None:
    async def scenario() -> None:
        service = DeterministicReferenceModelService(host="127.0.0.1", port=0)
        await service.start()
        transport = ReferenceTcpTransport({"endpoint": service.endpoint})
        adapter = ReferenceJointAdapter({})
        try:
            await transport.open()
            observation = _observation()
            adapter.reset(run_id=observation.run_id, generation=observation.generation)
            created = time.monotonic_ns()
            request = adapter.build_request(
                observation,
                request_id="request-1",
                trace_id="trace-1",
                created_monotonic_ns=created,
                deadline_monotonic_ns=created + 2_000_000_000,
            )
            response = await transport.infer(request)
            batch = adapter.decode_response(response, observation=observation)
            assert service.request_count == 1
            assert response.produced_monotonic_ns == 1
            assert len(batch.intents) == 1
            assert len(batch.intents[0].frames) == 40
            assert batch.intents[0].frames[-1].values == (0.25, -0.5, 0.2, -2.1, 0.15, 2.1, 0.5)
        finally:
            await transport.close()
            await service.close()

    asyncio.run(scenario())


def test_service_close_terminates_connected_handlers_and_clients_observe_eof() -> None:
    async def scenario() -> None:
        service = DeterministicReferenceModelService(host="127.0.0.1", port=0)
        await service.start()
        endpoint = service.endpoint.removeprefix("tcp://")
        host, raw_port = endpoint.rsplit(":", 1)
        connections = [await asyncio.open_connection(host, int(raw_port)) for _ in range(3)]
        try:
            await asyncio.sleep(0)
            await service.close()
            assert await asyncio.gather(
                *(asyncio.wait_for(reader.read(), timeout=0.2) for reader, _ in connections)
            ) == [b"", b"", b""]
            await asyncio.sleep(0)
            leaked = [
                task
                for task in asyncio.all_tasks()
                if task is not asyncio.current_task() and task.get_name().startswith("fastsim-reference-model-client-")
            ]
            assert leaked == []
        finally:
            for _, writer in connections:
                writer.close()
                with suppress(Exception):
                    await writer.wait_closed()

    asyncio.run(scenario())


def test_adapter_schema_and_runtime_require_the_service_seven_axis_contract() -> None:
    joint_indices = ReferenceJointAdapter({}).descriptor.config_schema["properties"]["joint_indices"]  # type: ignore[index]
    assert joint_indices["minItems"] == 7  # type: ignore[index]
    assert joint_indices["maxItems"] == 7  # type: ignore[index]
    with pytest.raises(ValueError, match="exactly seven"):
        ReferenceJointAdapter({"joint_indices": (0, 1, 2, 3, 4, 5)})


def test_adapter_rejects_a_success_response_with_the_wrong_output_dimension() -> None:
    observation = _observation()
    adapter = ReferenceJointAdapter({"horizon_frames": 1})
    adapter.reset(run_id=observation.run_id, generation=observation.generation)
    response = InferenceResponse(
        response_id="response-bad-dimension",
        request_id="request-bad-dimension",
        trace_id="trace-bad-dimension",
        run_id=observation.run_id,
        generation=observation.generation,
        observation_id=observation.observation_id,
        produced_monotonic_ns=1,
        payload_codec="fastsim.reference-joint-json@1",
        payload={
            "request_index": 1,
            "frames": (
                {
                    "time_from_start_s": 0.0,
                    "values": (0.0,) * 6,
                    "units": ("rad",) * 6,
                },
            ),
        },
    )
    with pytest.raises(ValueError, match="exactly seven"):
        adapter.decode_response(response, observation=observation)


def test_droid_13_joint_observation_is_explicitly_projected_to_7_arm_values() -> None:
    channel = ObservationChannel(
        key="robot.joint_position",
        entity_id="robots.droid",
        schema="joint.position@1",
        schema_version="1",
        shape=(13,),
        dtype="float32",
        unit="rad",
        frame="none",
        provider="unirobosim.joint-state",
        provider_version="1",
        freshness="fresh",
        age_ticks=0,
        value=tuple(float(index) for index in range(13)),
    )
    observation = ObservationView("run-1", 1, 0, 0.0, 1, 1, "obs-sha256:13", {channel.key: channel})
    adapter = ReferenceJointAdapter({"joint_indices": (0, 2, 4, 6, 8, 10, 12)})
    adapter.reset(run_id="run-1", generation=1)
    request = adapter.build_request(
        observation,
        request_id="request-13",
        trace_id="trace-13",
        created_monotonic_ns=10,
        deadline_monotonic_ns=20,
    )
    assert isinstance(request.payload, Mapping)
    assert request.payload["joint_positions"] == (0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0)


def test_timeout_disconnects_before_a_late_response_can_poison_the_next_request() -> None:
    async def scenario() -> None:
        connection_count = 0

        async def handler(reader: asyncio.StreamReader, writer: asyncio.StreamWriter) -> None:
            nonlocal connection_count
            connection_count += 1
            connection = connection_count
            try:
                line = await reader.readline()
                decoded = json.loads(line)
                request = request_from_mapping(decoded)
                if connection == 1:
                    await asyncio.sleep(0.08)
                response = InferenceResponse(
                    response_id=f"response-{request.request_id}",
                    request_id=request.request_id,
                    trace_id=request.trace_id,
                    run_id=request.run_id,
                    generation=request.generation,
                    observation_id=request.observation_id,
                    produced_monotonic_ns=time.monotonic_ns(),
                    payload_codec=request.payload_codec,
                    payload={"request_index": connection, "frames": ()},
                )
                writer.write(json.dumps(response_to_mapping(response)).encode() + b"\n")
                await writer.drain()
            except (ConnectionError, OSError):
                pass
            finally:
                writer.close()
                with suppress(Exception):
                    await writer.wait_closed()

        server = await asyncio.start_server(handler, "127.0.0.1", 0)
        address = server.sockets[0].getsockname()
        transport = ReferenceTcpTransport({"endpoint": f"tcp://127.0.0.1:{address[1]}"})
        adapter = ReferenceJointAdapter({})
        observation = _observation()
        adapter.reset(run_id="run-1", generation=1)
        try:
            await transport.open()
            now = time.monotonic_ns()
            first = adapter.build_request(
                observation,
                request_id="request-timeout",
                trace_id="trace-timeout",
                created_monotonic_ns=now,
                deadline_monotonic_ns=now + 20_000_000,
            )
            try:
                await transport.infer(first)
            except TimeoutError:
                pass
            else:
                raise AssertionError("first request must time out")
            now = time.monotonic_ns()
            second = adapter.build_request(
                observation,
                request_id="request-second",
                trace_id="trace-second",
                created_monotonic_ns=now,
                deadline_monotonic_ns=now + 1_000_000_000,
            )
            response = await transport.infer(second)
            assert response.request_id == "request-second"
            assert response.payload is not None and response.payload["request_index"] == 2  # type: ignore[index]
            assert connection_count == 2
        finally:
            await transport.close()
            server.close()
            await server.wait_closed()

    asyncio.run(scenario())
