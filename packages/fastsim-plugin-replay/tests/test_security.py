from __future__ import annotations

import asyncio
import os
import threading
import time
from pathlib import Path

import pytest
from _replay_fixtures import FakeControl, FakeSession, replay_binding, runtime_context, write_recording
from fastsim_recording_format import FSRLimitError

from fastsim_plugin_replay import ReplayCodecError, ReplayInputError, ReplayReader
from fastsim_plugin_replay.codecs import decode_payload
from fastsim_plugin_replay.offline import _CancellableBinaryPort
from fastsim_plugin_replay.plugin import ReplayPlugin


def test_symlink_input_is_rejected(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr")
    alias = tmp_path / "alias.fsr"
    alias.symlink_to(source)
    with pytest.raises(ReplayInputError):
        ReplayReader.open(alias)


@pytest.mark.skipif(not hasattr(os, "mkfifo"), reason="POSIX FIFO test")
def test_fifo_input_is_rejected_without_blocking(tmp_path: Path) -> None:
    fifo = tmp_path / "input.fsr"
    os.mkfifo(fifo)
    with pytest.raises(ReplayInputError, match="regular file"):
        ReplayReader.open(fifo)


def test_device_input_is_rejected() -> None:
    with pytest.raises(ReplayInputError, match="regular file"):
        ReplayReader.open("/dev/null")


def test_path_input_byte_cap_is_checked_before_fsr_parse(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr")
    with pytest.raises(ReplayInputError, match="configured maximum"):
        ReplayReader.open(source, max_bytes=source.stat().st_size - 1)


def test_json_integer_token_has_hard_bound(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(source) as reader:
        stream = next(item for item in reader.streams if item.stream_id == "observations.joints")
        with pytest.raises(ReplayCodecError, match="integer token"):
            decode_payload(stream, b"1" * 1025)


def test_json_float_overflow_and_deep_nesting_fail_closed(tmp_path: Path) -> None:
    source = write_recording(tmp_path / "source.fsr")
    with ReplayReader.open(source) as reader:
        stream = next(item for item in reader.streams if item.stream_id == "observations.joints")
        with pytest.raises(ReplayCodecError, match="not finite"):
            decode_payload(stream, b"1e999")
        with pytest.raises(FSRLimitError, match="depth"):
            decode_payload(stream, b"[" * 65 + b"0" + b"]" * 65)


@pytest.mark.asyncio
async def test_prepare_cancellation_joins_owned_loader_and_closes_pinned_fd(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
) -> None:
    source = write_recording(tmp_path / "slow-source.fsr")
    binding = replay_binding(source)
    context, _, _ = runtime_context(source, binding, FakeControl(FakeSession([])))
    entered = threading.Event()
    original_read = _CancellableBinaryPort.read

    def slow_cancellable_read(self: _CancellableBinaryPort, size: int = -1, /) -> bytes:
        entered.set()
        while not self._cancel_event.wait(0.001):
            pass
        return original_read(self, size)

    monkeypatch.setattr(_CancellableBinaryPort, "read", slow_cancellable_read)
    plugin = ReplayPlugin(binding)
    prepare = asyncio.create_task(plugin.prepare(context))
    deadline = time.monotonic() + 2.0
    while not entered.is_set() and time.monotonic() < deadline:
        await asyncio.sleep(0.001)
    assert entered.is_set()
    loader = plugin._loader
    assert loader is not None
    assert loader.worker_alive
    assert _open_descriptors_for(source)

    prepare.cancel()
    with pytest.raises(asyncio.CancelledError):
        await prepare

    assert not loader.worker_alive
    assert not any(thread.name == loader.worker_name and thread.is_alive() for thread in threading.enumerate())
    assert _open_descriptors_for(source) == ()


def _open_descriptors_for(path: Path) -> tuple[int, ...]:
    target = path.resolve()
    matches: list[int] = []
    for candidate in Path("/proc/self/fd").iterdir():
        try:
            if candidate.resolve() == target:
                matches.append(int(candidate.name))
        except (FileNotFoundError, OSError, ValueError):
            continue
    return tuple(sorted(matches))
