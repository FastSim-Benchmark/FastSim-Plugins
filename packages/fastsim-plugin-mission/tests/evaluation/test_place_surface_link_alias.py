"""Unavailable geometry keeps the same canonical link as successful evidence."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim.api.scene import LinkDescriptor
from test_place_surface import PublicGeometryFixture, atom
from test_place_surface_source import source
from fastsim_plugin_mission.evaluation.place_surface import PlaceSurfaceReader


@pytest.mark.asyncio
async def test_unknown_surface_normalizes_unique_link_without_changing_its_real_reason():
    f = PublicGeometryFixture()
    a = atom()
    a["support_surface"]["support_link_id"] = "Shelf1"
    catalog = SimpleNamespace(links=(LinkDescriptor("link.shelf1", "objects.table", "Shelf1", "frame.shelf1"),))
    r = PlaceSurfaceReader(f, [a])
    await r.prepare()
    # Public validation fails closed; canonical alias resolution must preserve
    # that diagnostic rather than turn it into surface_binding_mismatch.
    fact, = r.read(catalog, f.state, f.frames)
    assert fact.validity == "unavailable" and fact.passed is None
    assert fact.support_link_id == "link.shelf1"
    assert "exact scene catalog" in fact.reason
    other = SimpleNamespace(links=(LinkDescriptor("link.other", "objects.other", "Shelf1", "frame.other"),))
    assert r._unknown(a, "no_upward_support_surface_at_source_goal", scene_catalog=other).support_link_id == "Shelf1"
    resolved = r._unknown(a, "no_upward_support_surface_at_source_goal", scene_catalog=catalog)
    assert resolved.reason == "no_upward_support_surface_at_source_goal"
    assert resolved.support_link_id == "link.shelf1" and resolved.passed is None


def test_wrapper_unavailable_uses_canonical_link_prepared_from_public_catalog():
    f = PublicGeometryFixture()
    wrapper, _ = source(f)
    wrapper.atoms = ({**atom(), "support_surface": {**atom()["support_surface"], "support_link_id": "Shelf1"}},)
    wrapper.support_link_ids = {"place": "link.shelf1"}
    fact, = wrapper._unavailable("surface_and_score_snapshot_mismatch")
    assert fact.support_link_id == "link.shelf1"
    assert fact.reason == "surface_and_score_snapshot_mismatch" and fact.passed is None
