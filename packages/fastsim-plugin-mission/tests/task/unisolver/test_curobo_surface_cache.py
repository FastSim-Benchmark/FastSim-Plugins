from __future__ import annotations

import pytest

from fastsim_plugin_mission.task.unisolver.backends.curobo import alignment as module

VERTICES = ((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 1.0, 0.0))
TRIANGLES = ((0, 1, 2),)


def _matches(cache, *, key="mesh", expected=VERTICES, observed=VERTICES, faces=TRIANGLES, tolerance=1e-6):
    return cache.matches(key, expected, TRIANGLES, observed, faces, tolerance_m=tolerance)


def test_fresh_equal_readback_reuses_only_the_surface_comparison(monkeypatch):
    cache = module._OrientedSurfaceCache()
    assert _matches(cache)
    fresh = tuple(tuple(float(value) for value in vertex) for vertex in VERTICES)
    assert fresh is not VERTICES and fresh[0] is not VERTICES[0]

    def unexpected(*args, **kwargs):
        pytest.fail("identical frozen geometry was normalized again")

    monkeypatch.setattr(module, "oriented_triangle_surfaces_within_tolerance", unexpected)
    assert _matches(cache, observed=fresh)


@pytest.mark.parametrize("field", ["expected", "observed", "faces", "tolerance"])
def test_changed_comparison_input_cannot_reuse_a_previous_pass(field):
    cache = module._OrientedSurfaceCache()
    observed = ((0.5e-6, 0.0, 0.0), *VERTICES[1:])
    assert _matches(cache, observed=observed)
    changed = {"observed": observed}
    if field in {"expected", "observed"}:
        changed[field] = ((0.01, 0.0, 0.0), *VERTICES[1:])
    elif field == "faces":
        changed[field] = ((0, 2, 1),)
    else:
        changed[field] = 0.1e-6
    if field == "tolerance":
        with pytest.raises(ValueError, match="micrometre"):
            _matches(cache, **changed)
    else:
        assert not _matches(cache, **changed)


def test_same_winding_topology_change_is_rechecked_and_preserves_surface_semantics(monkeypatch):
    cache = module._OrientedSurfaceCache()
    assert _matches(cache)
    original = module.oriented_triangle_surfaces_within_tolerance
    calls = []

    def check(*args, **kwargs):
        calls.append(args)
        return original(*args, **kwargs)

    monkeypatch.setattr(module, "oriented_triangle_surfaces_within_tolerance", check)
    assert _matches(cache, faces=((1, 2, 0), (0, 1, 2)))
    assert len(calls) == 1
    assert _matches(cache, faces=((1, 2, 0), (0, 1, 2)))
    assert len(calls) == 1


@pytest.mark.parametrize("budget,entries", [(4000, 10), (100000, 1), (1, 10)])
def test_surface_cache_eviction_and_cleanup_keep_comparison_results(budget, entries):
    cache = module._OrientedSurfaceCache(max_bytes=budget, max_entries=entries)
    for key in ("first", "second", "first", "third"):
        assert _matches(cache, key=key)
        assert cache._retained_bytes <= budget
        assert len(cache._entries) <= entries
    cache.clear()
    assert cache._retained_bytes == 0 and not cache._entries
    assert _matches(cache)


@pytest.mark.parametrize("budget,entries", [(0, 1), (1, 0), (True, 1), (1, True)])
def test_invalid_surface_cache_limits_are_rejected(budget, entries):
    with pytest.raises(ValueError, match="positive exact integers"):
        module._OrientedSurfaceCache(max_bytes=budget, max_entries=entries)


def test_failed_comparisons_and_invalid_geometry_are_not_admitted():
    cache = module._OrientedSurfaceCache()
    assert not _matches(cache, faces=((0, 2, 1),))
    with pytest.raises(ValueError, match="no canonical collision surface"):
        _matches(cache, faces=((0, 0, 0),))
    assert not cache._entries and cache._retained_bytes == 0
