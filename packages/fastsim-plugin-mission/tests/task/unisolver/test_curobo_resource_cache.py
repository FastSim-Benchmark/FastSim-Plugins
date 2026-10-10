from __future__ import annotations

import asyncio
import hashlib
import struct
from dataclasses import replace
from threading import Event
from types import SimpleNamespace

import pytest
from fastsim.api.geometry import SceneGeometryError

from fastsim_plugin_mission.navigation_scale import NavigationEntityScales
from fastsim_plugin_mission.task.unisolver.backends.curobo import capture as capture_module

from .test_curobo_capture import (
    ROBOT,
    GeometryAxisConvention,
    GeometryDType,
    GeometryTransform,
    MeshResourceSchema,
    SignedGeometryAxis,
    _Batch,
    _descriptor,
    _planning,
    _pose,
    _Resolver,
    _source,
)


class _CountingBatch(_Batch):
    def __init__(self, descriptors, payloads):
        super().__init__(descriptors, payloads)
        self.read_calls = []

    def read_many(self, requests, *, max_total_bytes):
        self.read_calls.append(requests)
        return super().read_many(requests, max_total_bytes=max_total_bytes)


class _CountingResolver(_Resolver):
    def __init__(self, descriptors, payloads):
        super().__init__(descriptors, payloads)
        self.batches = []

    async def resolve_many(self, refs=None, *, timeout=None):
        self.calls.append(refs)
        self.batch = _CountingBatch(self.descriptors, self.payloads)
        self.batches.append(self.batch)
        return self.batch


def _fixture():
    planning, ref, payload, schema = _planning()
    planning.plugin_instance_id = "mission"
    planning.session_id = "session"
    planning.authorization_digest = "9" * 64
    planning.publication = SimpleNamespace(environment_index=0)
    resolver = _CountingResolver((_descriptor(ref, payload, schema),), {ref.geometry_id: payload})
    return planning, ref, resolver


def _entries(planning):
    poses = {item.geometry_id: item.world_pose for item in planning.geometry_transforms.transforms}
    return tuple(
        capture_module._EffectiveEntry(entry, entry.scale_xyz, poses[entry.geometry_id])
        for entry in planning.geometry_catalog.entries if entry.sha256 is not None
    )


def _read(planning, resolver, cache):
    return asyncio.run(capture_module._resource_meshes(planning, resolver, _entries(planning), None, cache))


@pytest.mark.parametrize("code", ["PLANNING_INPUT_STALE", "RESOURCE_LEASE_REVOKED"])
def test_public_resource_error_preserves_code_and_message(monkeypatch, code):
    planning, _ref, resolver = _fixture()

    async def fail(*args, **kwargs):
        raise SceneGeometryError(code, "exact resource failure")

    monkeypatch.setattr(resolver, "resolve_many", fail)
    with pytest.raises(capture_module.CuroboCaptureError, match=f"{code}: exact resource failure"):
        _read(planning, resolver, None)


def test_warm_projection_reuses_only_local_meshes_and_keeps_live_pose_and_attachment(tmp_path, monkeypatch):
    planning, ref, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    store = capture_module.DirectoryMeshArtifactStore(tmp_path)
    original_decode = capture_module._decode_mesh
    decodes = []

    def decode(payload, descriptor):
        decodes.append(descriptor.geometry_id)
        return original_decode(payload, descriptor)

    monkeypatch.setattr(capture_module, "_decode_mesh", decode)

    def project(selected, resource_cache):
        return asyncio.run(capture_module.capture_curobo_projection(
            planning, resolver, NavigationEntityScales({}), robot_entity_id=ROBOT,
            alignment_source=_source(), mesh_store=store,
            attachment_selections=selected, resource_cache=resource_cache,
        ))

    cold = project(None, cache)
    planning.geometry_transforms.transforms = tuple(
        GeometryTransform(item.geometry_id, _pose(26.0, 0.0, 0.0)) if item.geometry_id == ref.geometry_id else item
        for item in planning.geometry_transforms.transforms
    )
    planning.scene_state.link_states = tuple(
        replace(item, pose=_pose(0.6, 0.0, 0.0)) if item.link_id.endswith("base_link") else item
        for item in planning.scene_state.link_states
    )
    warm = project((), cache)
    assert len(resolver.calls) == 2  # Both captures independently resolve their current authority.
    assert [len(batch.read_calls) for batch in resolver.batches] == [1, 0]
    assert decodes == [ref.geometry_id]
    assert all(batch.closed for batch in resolver.batches)
    assert warm != cold
    assert warm.robot_root.pose != cold.robot_root.pose
    assert warm.attachments != cold.attachments
    assert warm == project((), None)  # Full fresh projection remains the correctness oracle.


@pytest.mark.parametrize("field,value", [
    ("run_id", "another-run"), ("plan_digest", "8" * 64), ("generation", 4),
    ("plugin_instance_id", "another-plugin"), ("session_id", "another-session"),
    ("authorization_digest", "7" * 64), ("environment_index", 1),
])
def test_mesh_cache_never_crosses_capture_authority_scope(field, value):
    planning, _, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    first = _read(planning, resolver, cache)
    setattr(planning.publication if field == "environment_index" else planning, field, value)
    if field in {"run_id", "plan_digest", "generation"}:
        resolver.descriptors = (replace(resolver.descriptors[0], **{field: value}),)
    assert _read(planning, resolver, cache) == first
    assert [len(batch.read_calls) for batch in resolver.batches] == [1, 1]
    assert cache.stats["hits"] == 0


@pytest.mark.parametrize("field,value", [
    ("run_id", "wrong-run"), ("plan_digest", "8" * 64), ("generation", 4),
    ("catalog_revision", 6), ("geometry_revision", 8), ("catalog_content_sha256", "7" * 64),
    ("sha256", "6" * 64), ("resource_id", "wrong-resource"),
])
def test_cache_hit_cannot_mask_a_descriptor_that_disagrees_with_current_capture(field, value):
    planning, _, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    _read(planning, resolver, cache)
    resolver.descriptors = (replace(resolver.descriptors[0], **{field: value}),)
    with pytest.raises(capture_module.CuroboCaptureError, match="differs from the capture"):
        _read(planning, resolver, cache)
    assert resolver.batches[-1].read_calls == []
    assert all(batch.closed for batch in resolver.batches)
    assert cache.stats["hits"] == 0


def test_new_content_digest_is_read_and_decoded_instead_of_reusing_old_mesh():
    planning, ref, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    first = _read(planning, resolver, cache)
    payload = struct.pack("<f", 0.125) + resolver.payloads[ref.geometry_id][4:]
    digest = hashlib.sha256(payload).hexdigest()
    planning.geometry_catalog.entries = tuple(
        replace(entry, sha256=digest) if entry.geometry_id == ref.geometry_id else entry
        for entry in planning.geometry_catalog.entries
    )
    planning.geometry_resources = (replace(ref, sha256=digest),)
    resolver.descriptors = (replace(resolver.descriptors[0], sha256=digest),)
    resolver.payloads[ref.geometry_id] = payload
    assert _read(planning, resolver, cache) != first
    assert [len(batch.read_calls) for batch in resolver.batches] == [1, 1]


def test_resource_axis_convention_is_part_of_decoded_mesh_identity():
    planning, ref, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    first = _read(planning, resolver, cache)
    resolver.descriptors = (replace(resolver.descriptors[0], axis_convention=GeometryAxisConvention(
        SignedGeometryAxis.POSITIVE_Y, SignedGeometryAxis.POSITIVE_X,
    )),)
    second = _read(planning, resolver, cache)
    assert first[ref.geometry_id].vertices != second[ref.geometry_id].vertices
    assert second == _read(planning, resolver, None)
    assert cache.stats["hits"] == 0


def test_resource_schema_change_cannot_reuse_previously_valid_topology():
    planning, _, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    _read(planning, resolver, cache)
    # The same byte count now describes degenerate UINT16 triangles.
    schema = MeshResourceSchema(GeometryDType.FLOAT32, (3, 3), GeometryDType.UINT16, (2, 3))
    resolver.descriptors = (replace(resolver.descriptors[0], schema=schema),)
    with pytest.raises(capture_module.CuroboCaptureError, match="invalid topology"):
        _read(planning, resolver, cache)
    assert cache.stats["hits"] == 0
    assert cache.stats["entries"] == 1
    assert all(batch.closed for batch in resolver.batches)


def test_corrupt_cold_bytes_never_enter_cache():
    planning, ref, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    original = resolver.payloads[ref.geometry_id]
    resolver.payloads[ref.geometry_id] = b"x" * len(original)
    with pytest.raises(capture_module.CuroboCaptureError, match="failed verification"):
        _read(planning, resolver, cache)
    assert cache.stats["entries"] == 0
    resolver.payloads[ref.geometry_id] = original
    _read(planning, resolver, cache)
    assert len(resolver.batches) == 2
    assert all(batch.read_calls and batch.closed for batch in resolver.batches)


def test_warm_cache_still_requires_a_captured_ref_and_current_resolver_authority():
    planning, ref, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    _read(planning, resolver, cache)
    planning.geometry_resources = ()
    with pytest.raises(capture_module.CuroboCaptureError, match="no captured ref"):
        _read(planning, resolver, cache)
    planning.geometry_resources = (ref,)

    class RevokedResolver:
        async def resolve_many(self, refs=None, *, timeout=None):
            raise PermissionError("capture resource authority revoked")

    with pytest.raises(capture_module.CuroboCaptureError, match="PermissionError"):
        _read(planning, RevokedResolver(), cache)
    assert cache.stats["hits"] == 0


def test_warm_cache_cannot_use_a_closed_resource_batch():
    planning, _, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    _read(planning, resolver, cache)

    class ClosedResolver(_CountingResolver):
        async def resolve_many(self, refs=None, *, timeout=None):
            batch = await super().resolve_many(refs, timeout=timeout)
            batch.close()
            return batch

    with pytest.raises(capture_module.CuroboCaptureError, match="batch is not open"):
        _read(planning, ClosedResolver(resolver.descriptors, resolver.payloads), cache)
    assert cache.stats["hits"] == 0


@pytest.mark.parametrize("max_bytes,max_entries", [(4096, 10), (1_000_000, 2)])
def test_cache_budget_eviction_and_clear(max_bytes, max_entries):
    planning, _, resolver = _fixture()
    mesh = next(iter(_read(planning, resolver, None).values()))
    first = capture_module._resource_mesh_key(planning, resolver.descriptors[0])
    second, third = replace(first, sha256="2" * 64), replace(first, sha256="3" * 64)
    cache = capture_module._ResourceMeshCache(max_bytes=max_bytes, max_entries=max_entries)
    cache.put(first, mesh)
    cache.put(second, mesh)
    assert cache.get(first) is mesh
    cache.put(third, mesh)
    assert cache.get(second) is None
    assert cache.get(first) is mesh and cache.get(third) is mesh
    assert cache.stats["retained_bytes"] <= max_bytes
    assert cache.stats["entries"] <= max_entries
    cache.clear()
    assert cache.stats["entries"] == cache.stats["retained_bytes"] == 0


def test_oversized_mesh_is_usable_but_not_retained():
    planning, _, resolver = _fixture()
    cache = capture_module._ResourceMeshCache(max_bytes=1)
    assert _read(planning, resolver, cache) == _read(planning, resolver, None)
    assert cache.stats["entries"] == cache.stats["retained_bytes"] == 0


def test_identical_content_in_one_batch_is_read_once_after_both_descriptors_are_validated():
    planning, ref, resolver = _fixture()
    entry = _entries(planning)[0].entry
    second_id = ref.geometry_id + "-2"
    second_ref = replace(ref, resource_ref_id=ref.resource_ref_id + "-2", geometry_id=second_id)
    planning.geometry_resources += (second_ref,)
    planning.geometry_catalog.entries = tuple(sorted((
        *planning.geometry_catalog.entries,
        replace(entry, geometry_id=second_id, resource_id="resource." + second_id),
    ), key=lambda item: item.geometry_id))
    planning.geometry_transforms.transforms += (GeometryTransform(second_id, _pose(26.0, 0.0, 0.0)),)
    resolver.descriptors += (
        replace(resolver.descriptors[0], geometry_id=second_id, resource_id="resource." + second_id),
    )
    resolver.payloads[second_id] = resolver.payloads[ref.geometry_id]
    cache = capture_module._ResourceMeshCache()
    meshes = _read(planning, resolver, cache)
    assert len(resolver.calls[0]) == 2
    assert len(resolver.batches[0].read_calls[0]) == 1
    assert meshes[ref.geometry_id] is meshes[second_id]
    assert resolver.batches[0].closed


def test_navigation_consumes_mesh_decoded_by_curobo_from_shared_mission_cache(monkeypatch):
    from fastsim_plugin_mission import navigation_world as navigation

    planning, ref, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    meshes = _read(planning, resolver, cache)
    batch = _CountingBatch(resolver.descriptors, resolver.payloads)

    def unexpected_decode(*args, **kwargs):
        pytest.fail("navigation decoded content already present in the shared cache")

    monkeypatch.setattr(navigation, "_decode_mesh", unexpected_decode)
    try:
        result = navigation._consume_mesh_batch(
            batch, ((_entries(planning)[0].entry, ref),), resolver.descriptors,
            navigation._ResourceBudget(), lambda entry, mesh, cancellation: mesh,
            navigation._WorkCancellation(Event()), planning, cache,
        )
        assert result[0].result is meshes[ref.geometry_id]
        assert cache.stats["hits"] == 1
        monkeypatch.setattr(navigation, "_MAX_MESH_VERTICES", 1)
        with pytest.raises(navigation.NavigationWorldError, match="vertex or triangle limit"):
            navigation._consume_mesh_batch(
                batch, ((_entries(planning)[0].entry, ref),), resolver.descriptors,
                navigation._ResourceBudget(), lambda entry, mesh, cancellation: mesh,
                navigation._WorkCancellation(Event()), planning, cache,
            )
    finally:
        batch.close()


def test_cancellation_drains_cached_resource_worker_and_closes_current_batch():
    planning, _, resolver = _fixture()
    cache = capture_module._ResourceMeshCache()
    entered, release = Event(), Event()

    class BlockingBatch(_CountingBatch):
        def read_many(self, requests, *, max_total_bytes):
            entered.set()
            assert release.wait(timeout=2.0), "test did not release resource read"
            return super().read_many(requests, max_total_bytes=max_total_bytes)

    class BlockingResolver(_CountingResolver):
        async def resolve_many(self, refs=None, *, timeout=None):
            self.batch = BlockingBatch(self.descriptors, self.payloads)
            return self.batch

    source = BlockingResolver(resolver.descriptors, resolver.payloads)

    async def scenario():
        task = asyncio.create_task(capture_module._resource_meshes(planning, source, _entries(planning), None, cache))
        try:
            async def wait_for_read():
                while not entered.is_set():
                    await asyncio.sleep(0)

            await asyncio.wait_for(wait_for_read(), timeout=2.0)
            task.cancel()
            await asyncio.sleep(0)
            assert not task.done()
        finally:
            release.set()
        with pytest.raises(asyncio.CancelledError):
            await asyncio.wait_for(task, timeout=2.0)

    asyncio.run(scenario())
    assert source.batch.closed
    cache.clear()
    assert cache.stats["retained_bytes"] == 0
