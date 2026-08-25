"""Repository-wide pytest isolation for independently released packages."""

from __future__ import annotations

from collections.abc import Iterator
from pathlib import Path
from typing import Any

import pytest

_ROOT = Path(__file__).resolve().parent
_SERVER_TESTS = (_ROOT / "packages" / "fastsim-plugin-server" / "tests").resolve()
_SOURCE_RUNTIME_DISTRIBUTIONS = frozenset(
    {
        "fastsim-plugin-mission",
        "fastsim-plugin-model",
        "fastsim-plugin-teleop",
    }
)


@pytest.fixture(autouse=True)
def _isolate_server_tests_from_source_shadowed_distributions(
    request: pytest.FixtureRequest,
    monkeypatch: pytest.MonkeyPatch,
) -> Iterator[None]:
    """Keep Server source tests independent of plugins installed in the host environment.

    The repository test configuration imports each runtime plugin from its source
    tree. An installed wheel for the same distribution still owns metadata rooted
    in site-packages, so mixing that metadata with the source-loaded entry point is
    intentionally rejected by FastSim. Server tests exercise installed-package
    discovery but do not require any particular control plugin, therefore they run
    with the repository's source-shadowed distributions removed from that ambient
    discovery result.
    """

    test_path = Path(str(request.node.path)).resolve()
    if test_path != _SERVER_TESTS and _SERVER_TESTS not in test_path.parents:
        yield
        return

    from fastsim.config import registry as registry_module

    original_entry_points = registry_module.metadata.entry_points

    def isolated_entry_points(*args: Any, **kwargs: Any) -> Any:
        discovered = original_entry_points(*args, **kwargs)
        if kwargs.get("group") != "fastsim.components":
            return discovered
        return tuple(
            entry_point
            for entry_point in discovered
            if entry_point.dist is None
            or (entry_point.dist.metadata.get("Name") or "").lower()
            not in _SOURCE_RUNTIME_DISTRIBUTIONS
        )

    monkeypatch.setattr(registry_module.metadata, "entry_points", isolated_entry_points)
    yield
