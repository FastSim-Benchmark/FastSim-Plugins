from __future__ import annotations

import importlib
import sys
from collections.abc import Iterator
from pathlib import Path

import pytest

FIXTURE_ROOT = Path(__file__).resolve().parent / "fixtures"
INSTALLED_FIXTURE = FIXTURE_ROOT / "installed"
CATALOG_FIXTURE = FIXTURE_ROOT / "catalog"
MANIFEST_SHA256 = "dffe9698271f6163834bf523944734673a361529e7e72952c95d5b26860aa17f"


@pytest.fixture
def installed_control_source(monkeypatch: pytest.MonkeyPatch) -> Iterator[Path]:
    """Expose one real ``dist-info`` entry point without modifying the environment."""

    monkeypatch.syspath_prepend(str(INSTALLED_FIXTURE))
    importlib.invalidate_caches()
    sys.modules.pop("fixture_control_source", None)
    yield INSTALLED_FIXTURE
    sys.modules.pop("fixture_control_source", None)
    importlib.invalidate_caches()
