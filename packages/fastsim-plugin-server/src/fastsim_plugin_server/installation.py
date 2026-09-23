"""Bounded installed-package metadata; never import or load discovered providers."""

from __future__ import annotations

import asyncio
import re
import time
from datetime import UTC, datetime
from importlib import metadata
from itertools import islice
from typing import Any

INSTALLATION_SCHEMA = "fastsim-service-installation/1"
_PLUGIN_GROUP = "fastsim.plugins"
_BACKEND_GROUP = "unirobosim.backends"
_MAX_DISTRIBUTIONS = 2048
_MAX_ENTRY_POINTS_PER_DISTRIBUTION = 256
_MAX_ROWS = 128
_SCAN_BUDGET_S = 1.5
_RESPONSE_TIMEOUT_S = 2.0
_CACHE_TTL_S = 300.0
_RETRY_TTL_S = 30.0
_NAME = re.compile(r"[A-Za-z0-9](?:[A-Za-z0-9._-]{0,126}[A-Za-z0-9])?\Z", re.ASCII)
_VERSION = re.compile(r"[A-Za-z0-9][A-Za-z0-9.!+_-]{0,127}\Z", re.ASCII)
_BASE_LIMITATION = (
    "Installed distributions and published entry points describe this Python environment; "
    "they do not prove that a plugin/backend is loaded, compatible, or runnable."
)


def _safe_name(value: object) -> str | None:
    return value if type(value) is str and _NAME.fullmatch(value) else None


def _safe_version(value: object) -> str | None:
    return value if type(value) is str and _VERSION.fullmatch(value) else None


def _canonical_name(value: str) -> str:
    return re.sub(r"[-_.]+", "-", value).lower()


def _document(
    components: list[dict[str, object]],
    plugins: list[dict[str, object]],
    backends: list[dict[str, object]],
    *,
    truncated: bool,
    limitations: list[str],
) -> dict[str, Any]:
    return {
        "schema": INSTALLATION_SCHEMA,
        "sampled_at": datetime.now(UTC).isoformat().replace("+00:00", "Z"),
        "scope": "python_environment",
        "components": components,
        "plugins": plugins,
        "backends": backends,
        "truncated": truncated,
        "limitations": [_BASE_LIMITATION, *limitations],
    }


def _unavailable(reason: str) -> dict[str, Any]:
    return _document(
        [
            {"name": name, "distribution": distribution, "version": None}
            for name, distribution in (("FastSim", "fastsim"), ("UniRoboSim", "unirobosim"))
        ],
        [],
        [],
        truncated=True,
        limitations=[reason],
    )


def _read_installation() -> dict[str, Any]:
    deadline = time.monotonic() + _SCAN_BUDGET_S
    core: dict[str, set[str | None]] = {"fastsim": set(), "unirobosim": set()}
    plugins: set[tuple[str, str, str | None, str]] = set()
    backends: set[tuple[str, str, str | None, str]] = set()
    truncated = False
    invalid = False
    prefix_fallback = False

    def retain(bucket: set[tuple[str, str, str | None, str]], row: tuple[str, str, str | None, str]) -> None:
        nonlocal truncated
        if row in bucket:
            return
        if len(bucket) >= _MAX_ROWS:
            truncated = True
            return
        bucket.add(row)

    try:
        distributions = iter(metadata.distributions())
        for index, distribution in enumerate(islice(distributions, _MAX_DISTRIBUTIONS + 1)):
            if index == _MAX_DISTRIBUTIONS or time.monotonic() >= deadline:
                truncated = True
                break
            try:
                package = distribution.metadata
                name = _safe_name(package["Name"])
                if name is None:
                    invalid = True
                    continue
                normalized = _canonical_name(name)
                try:
                    version = _safe_version(package["Version"])
                except KeyError:
                    version = None
                if normalized in core and len(core[normalized]) < 2:
                    core[normalized].add(version)
                plugin_entry = False
                for count, entry in enumerate(
                    islice(distribution.entry_points, _MAX_ENTRY_POINTS_PER_DISTRIBUTION + 1)
                ):
                    if count == _MAX_ENTRY_POINTS_PER_DISTRIBUTION or time.monotonic() >= deadline:
                        truncated = True
                        break
                    try:
                        group = entry.group
                        if group not in {_PLUGIN_GROUP, _BACKEND_GROUP}:
                            continue
                        entry_name = _safe_name(entry.name)
                        if entry_name is None:
                            invalid = True
                            continue
                        row = (entry_name, normalized, version, "entry_point")
                        if group == _PLUGIN_GROUP:
                            plugin_entry = True
                            retain(plugins, row)
                        else:
                            retain(backends, row)
                        invalid = invalid or version is None
                    except Exception:
                        invalid = True
                if normalized.startswith("fastsim-plugin-") and not plugin_entry:
                    display_name = _safe_name(normalized.removeprefix("fastsim-plugin-"))
                    if display_name is not None:
                        retain(plugins, (display_name, normalized, version, "distribution_name"))
                        prefix_fallback = True
                        invalid = invalid or version is None
            except Exception:
                # A malformed third-party metadata record cannot break other rows.
                # Never return its exception text, paths, entry-point values or URLs.
                invalid = True
    except Exception:
        invalid = True
    components: list[dict[str, object]] = []
    limitations: list[str] = []
    for display, core_distribution in (("FastSim", "fastsim"), ("UniRoboSim", "unirobosim")):
        versions = core[core_distribution]
        version = next(iter(versions)) if len(versions) == 1 else None
        components.append({"name": display, "distribution": core_distribution, "version": version})
        if version is None:
            limitations.append(f"{display} version is unavailable or its installed metadata has conflicting versions.")

    def rows(values: set[tuple[str, str, str | None, str]]) -> list[dict[str, object]]:
        return [
            {"name": name, "distribution": distribution, "version": version, "discovery": discovery}
            for name, distribution, version, discovery in sorted(
                values,
                key=lambda row: (row[0].casefold(), row[1], row[2] or "", row[3]),
            )[:_MAX_ROWS]
        ]

    truncated = truncated or len(plugins) > _MAX_ROWS or len(backends) > _MAX_ROWS
    if truncated:
        limitations.append(
            "Inventory is incomplete: at most 2048 distributions, 256 entry points per distribution, "
            "a 1.5-second scan budget, and 128 rows per category are retained."
        )
    if invalid:
        limitations.append(
            "Some metadata was invalid or unreadable; affected entries are omitted or have null versions."
        )
    if prefix_fallback:
        limitations.append(
            "Rows marked distribution_name are installed fastsim-plugin-* packages without a usable fastsim.plugins "
            "entry point; this includes auxiliary interfaces such as Server, MCP and TUI."
        )
    return _document(components, rows(plugins), rows(backends), truncated=truncated, limitations=limitations)


class InstallationSampler:
    """Long-lived package inventory with visible stale-while-refresh semantics.

    Environment changes require an explicit refresh or process restart. Refresh
    invalidates prior capabilities, including any scan already in flight; only
    one metadata worker runs at a time.
    """

    def __init__(self) -> None:
        self._lock = asyncio.Lock()
        self._cached: dict[str, Any] | None = None
        self._last_complete: dict[str, Any] | None = None
        self._sampled_at = 0.0
        self._cache_ttl = _CACHE_TTL_S
        self._generation = 0
        self._pending_generation = -1
        self._pending: asyncio.Task[dict[str, Any]] | None = None

    def _stale(self, state: str, document: dict[str, Any] | None = None) -> dict[str, Any]:
        assert self._last_complete is not None
        return {
            **self._last_complete,
            "freshness": {
                "state": "stale",
                "refresh_state": state,
                "attempted_at": None if document is None else document.get("sampled_at"),
                "limitations": [] if document is None else document.get("limitations", []),
            },
        }

    async def _read(self, generation: int) -> dict[str, Any]:
        try:
            document = await asyncio.to_thread(_read_installation)
        except Exception:
            document = _unavailable("Installation metadata could not be read in this Python environment.")
        if generation != self._generation:
            return document  # An explicit environment refresh invalidated this scan.
        if not document.get("truncated"):
            self._last_complete = document
            self._cache_ttl = _CACHE_TTL_S
        else:
            self._cache_ttl = _RETRY_TTL_S
            if self._last_complete is not None:
                document = self._stale("incomplete", document)
        self._cached = document
        self._sampled_at = time.monotonic()
        return document

    async def sample(self, *, refresh: bool = False) -> dict[str, Any]:
        if refresh:
            async with self._lock:
                self._generation += 1
                self._cached = self._last_complete = None
                self._sampled_at = 0.0
        deadline = time.monotonic() + _RESPONSE_TIMEOUT_S
        while True:
            async with self._lock:
                if self._cached is not None and time.monotonic() - self._sampled_at < self._cache_ttl:
                    return self._cached
                if self._pending is None or self._pending.done():
                    self._pending_generation = self._generation
                    self._pending = asyncio.create_task(self._read(self._generation))
                pending, generation = self._pending, self._pending_generation
                if self._last_complete is not None:
                    return self._stale("pending")
            try:
                document = await asyncio.wait_for(asyncio.shield(pending), timeout=max(0.0, deadline - time.monotonic()))
                if generation == self._generation:
                    return document
                # Waited for an obsolete worker. Start the explicitly requested
                # fresh scan on the next iteration, never publish stale abilities.
            except TimeoutError:
                return _unavailable("Installation metadata exceeded the two-second response deadline; one scan is pending.")
