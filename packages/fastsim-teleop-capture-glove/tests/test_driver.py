from __future__ import annotations

import asyncio
import os
import pty
from collections.abc import Callable
from contextvars import Context
from dataclasses import dataclass
from pathlib import Path

import pytest

from fastsim_teleop_capture_glove.driver import CHANNELS, CaptureGloveSerialDriver, driver_factory
from fastsim_teleop_capture_glove.protocol import MagRecord


def _line(timestamp: float, angle: float = 0.0) -> bytes:
    return (f"MAG,{timestamp}," + ",".join([str(angle)] * 28) + "\r\n").encode("ascii")


def _config(tmp_path: Path, port: str) -> dict[str, object]:
    enable = tmp_path / "enable"
    enable.write_text("released\n", encoding="ascii")
    return {
        "device_id": "capture.glove",
        "port": port,
        "baud_rate": 921600,
        "sensor_zero_degrees": [359.0] * 28,
        "enable_file": str(enable),
        "max_line_bytes": 4096,
    }


class _MagObserver:
    def __init__(self, driver: CaptureGloveSerialDriver, monkeypatch: pytest.MonkeyPatch) -> None:
        self.count = 0
        self.changed = asyncio.Event()
        original = driver._mag

        def observe(record: MagRecord) -> None:
            original(record)
            self.count += 1
            self.changed.set()

        monkeypatch.setattr(driver, "_mag", observe)

    async def wait_for_count(self, count: int) -> None:
        async with asyncio.timeout(1.0):
            while self.count < count:
                self.changed.clear()
                await self.changed.wait()


@dataclass
class _CadenceTimer:
    delay_s: float
    handle: asyncio.TimerHandle
    callback: Callable[..., object]
    args: tuple[object, ...]

    def fire(self) -> None:
        assert not self.handle.cancelled()
        self.callback(*self.args)


class _CadenceTimers:
    """Control only cadence timers; asyncio.timeout retains its real call_at deadline."""

    def __init__(self, monkeypatch: pytest.MonkeyPatch) -> None:
        self.timers: list[_CadenceTimer] = []
        self.changed = asyncio.Event()
        loop = asyncio.get_running_loop()

        def call_later(
            delay: float,
            callback: Callable[..., object],
            *args: object,
            context: Context | None = None,
        ) -> asyncio.TimerHandle:
            # Construct without scheduling; the test explicitly advances the
            # Driver's monotonic clock before firing the recorded callback.
            handle = asyncio.TimerHandle(loop.time() + delay, callback, args, loop, context=context)
            self.timers.append(_CadenceTimer(delay, handle, callback, args))
            self.changed.set()
            return handle

        monkeypatch.setattr(loop, "call_later", call_later)

    async def wait_for_timer(self, index: int = 0) -> _CadenceTimer:
        async with asyncio.timeout(1.0):
            while len(self.timers) <= index:
                self.changed.clear()
                await self.changed.wait()
        return self.timers[index]


@pytest.mark.asyncio
async def test_real_serial_latest_wrap_enable_epoch_and_disconnect(tmp_path: Path) -> None:
    master, slave = pty.openpty()
    config = _config(tmp_path, os.ttyname(slave))
    os.close(slave)
    driver = driver_factory().create(config)
    try:
        await driver.open()
        os.write(master, _line(1.0, 0.0) + _line(1.01, 1.0))
        frame = await driver.read_frame(1.0)
        assert set(frame.axes) == set(CHANNELS)
        assert set(frame.axes.values()) == {2.0}
        assert frame.sequence == 2
        assert driver.health.dropped_frames == 1
        assert frame.buttons == {"button.deadman": False}
        Path(str(config["enable_file"])).write_text("pressed\n", encoding="ascii")
        os.write(master, _line(1.01) + _line(0.0, 359.0))
        frame = await driver.read_frame(1.0)
        assert frame.connection_epoch == 2 and frame.sequence == 1
        assert frame.buttons["button.deadman"] is True
        assert driver.diagnostics["duplicate_timestamps"] == 1
        assert set(frame.axes.values()) == {0.0}
        os.close(master)
        master = -1
        assert not (await driver.read_frame(1.0)).connected
        with pytest.raises(OSError):
            await driver.read_frame(1.0)
        assert driver.health.error_code == "serial_disconnected"
    finally:
        await driver.close()
        await driver.close()
        if master >= 0:
            os.close(master)


@pytest.mark.asyncio
async def test_bad_lines_and_imu_never_create_or_refresh_mag(tmp_path: Path) -> None:
    master, slave = pty.openpty()
    config = _config(tmp_path, os.ttyname(slave))
    os.close(slave)
    driver = driver_factory().create(config)
    try:
        await driver.open()
        os.write(master, b".728613\nIMU,1,0,0,9.8,0,0,0\n")
        with pytest.raises(TimeoutError):
            await driver.read_frame(0.02)
        assert driver.diagnostics["invalid_lines"] == 1
        assert driver.telemetry["IMU"][1].values == (0.0, 0.0, 9.8, 0.0, 0.0, 0.0)
        # A timeout or caller cancellation leaves the stream usable.
        task = asyncio.create_task(driver.read_frame(1.0))
        task.cancel()
        with pytest.raises(asyncio.CancelledError):
            await task
        os.write(master, _line(1.0, 359.0))
        assert (await driver.read_frame(1.0)).sequence == 1
        enable = Path(str(config["enable_file"]))
        enable.write_text("unknown\n", encoding="ascii")
        os.write(master, _line(1.01, 359.0))
        assert not (await driver.read_frame(1.0)).buttons["button.deadman"]
        assert driver.health.error_code == "enable_file_invalid"
        enable.unlink()
        os.mkfifo(enable)
        os.write(master, _line(1.02, 359.0))
        assert not (await driver.read_frame(1.0)).buttons["button.deadman"]
        assert driver.health.error_code == "enable_file_invalid"
    finally:
        await driver.close()
        os.close(master)


@pytest.mark.parametrize(
    "key,value",
    [
        ("sensor_zero_degrees", [0] * 27),
        ("sensor_zero_degrees", [360] * 28),
        ("sensor_zero_degrees", [float("nan")] * 28),
        ("sensor_zero_degrees", [False] * 28),
        ("baud_rate", True),
        ("max_line_bytes", 255),
        ("port", ""),
        ("enable_file", ""),
        ("enable_file", "\x00"),
        ("max_output_hz", False),
        ("max_output_hz", True),
        ("max_output_hz", 0),
        ("max_output_hz", 0.5),
        ("max_output_hz", -1.0),
        ("max_output_hz", float("nan")),
        ("max_output_hz", float("inf")),
        ("max_output_hz", float("-inf")),
        ("max_output_hz", 1000.01),
        ("max_output_hz", "20"),
        ("max_output_hz", None),
    ],
)
def test_factory_rejects_invalid_configuration(tmp_path: Path, key: str, value: object) -> None:
    config = _config(tmp_path, "/dev/not-opened")
    config[key] = value
    with pytest.raises(ValueError):
        driver_factory().create(config)


def test_output_frequency_is_optional_in_original_configuration(tmp_path: Path) -> None:
    config = _config(tmp_path, "/dev/not-opened")
    factory = driver_factory()
    assert set(factory.descriptor.config_schema["required"]) == set(config)
    assert "max_output_hz" in factory.descriptor.config_schema["properties"]
    assert factory.create(config).descriptor is factory.descriptor
    for frequency in (1, 20.0, 1000):
        assert factory.create({**config, "max_output_hz": frequency}).descriptor is factory.descriptor


@pytest.mark.asyncio
@pytest.mark.parametrize("frequency,period_s", [(None, 0.05), (5.0, 0.2), (1000, 0.001)])
async def test_output_cadence_default_and_explicit_frequency(
    tmp_path: Path,
    monkeypatch: pytest.MonkeyPatch,
    frequency: float | None,
    period_s: float,
) -> None:
    master, slave = pty.openpty()
    config = _config(tmp_path, os.ttyname(slave))
    if frequency is not None:
        config["max_output_hz"] = frequency
    os.close(slave)
    driver = driver_factory().create(config)
    clock = [1_000_000_000]
    monkeypatch.setattr("fastsim_teleop_capture_glove.driver.time.monotonic_ns", lambda: clock[0])
    observed = _MagObserver(driver, monkeypatch)
    timers = _CadenceTimers(monkeypatch)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        async with asyncio.timeout(1.0):
            first = await driver.read_frame(1.0)
        assert first.sequence == 1
        assert not timers.timers
        os.write(master, _line(1.01, 359.0))
        await observed.wait_for_count(2)
        read = asyncio.create_task(driver.read_frame(1.0))
        timer = await timers.wait_for_timer()
        assert timer.delay_s == pytest.approx(period_s)
        assert not read.done()
        clock[0] += round(period_s * 1_000_000_000)
        timer.fire()
        async with asyncio.timeout(1.0):
            frame = await read
        assert frame.sequence == 2
        assert frame.captured_monotonic_ns == first.captured_monotonic_ns
        assert timer.handle.cancelled()
        assert driver.diagnostics["parsed_frames"] == 2
        assert driver.diagnostics["delivered_frames"] == 2
        assert driver.diagnostics["coalesced_frames"] == 0
        assert driver.health.dropped_frames == 0
    finally:
        await driver.close()
        os.close(master)


@pytest.mark.asyncio
async def test_cadence_parses_burst_and_delivers_latest_without_changing_capture_time(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    master, slave = pty.openpty()
    config = {**_config(tmp_path, os.ttyname(slave)), "max_output_hz": 5.0}
    os.close(slave)
    driver = driver_factory().create(config)
    clock = [1_000_000_000]
    monkeypatch.setattr("fastsim_teleop_capture_glove.driver.time.monotonic_ns", lambda: clock[0])
    observed = _MagObserver(driver, monkeypatch)
    timers = _CadenceTimers(monkeypatch)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        assert (await driver.read_frame(1.0)).sequence == 1
        clock[0] += 1_000_000
        os.write(
            master,
            b"IMU,1,0,0,9.8,0,0,0\n" + b"".join(_line(1.0 + index / 100, index) for index in range(1, 5)),
        )
        await observed.wait_for_count(5)
        assert driver.telemetry["IMU"][1].values == (0.0, 0.0, 9.8, 0.0, 0.0, 0.0)
        assert driver.telemetry["MAG"][1].timestamp_s == 1.04
        assert driver.diagnostics["parsed_frames"] == 5
        assert driver.diagnostics["coalesced_frames"] == 3
        assert driver.health.queue_depth == 1
        assert driver.health.dropped_frames == 3
        read = asyncio.create_task(driver.read_frame(1.0))
        timer = await timers.wait_for_timer()
        assert timer.delay_s == pytest.approx(0.199)
        clock[0] = 1_200_000_000
        timer.fire()
        async with asyncio.timeout(1.0):
            latest = await read
        assert latest.sequence == 5
        assert set(latest.axes.values()) == {5.0}
        assert latest.captured_monotonic_ns == 1_001_000_000
        assert driver.diagnostics["delivered_frames"] == 2
        assert driver.health.queue_depth == 0
        assert timer.handle.cancelled()
    finally:
        await driver.close()
        os.close(master)


@pytest.mark.asyncio
@pytest.mark.parametrize("interrupt", ["cancel", "timeout"])
async def test_cadence_cancellation_and_total_timeout_preserve_pending_frame(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, interrupt: str
) -> None:
    master, slave = pty.openpty()
    config = {**_config(tmp_path, os.ttyname(slave)), "max_output_hz": 1.0}
    os.close(slave)
    driver = driver_factory().create(config)
    clock = [1_000_000_000]
    monkeypatch.setattr("fastsim_teleop_capture_glove.driver.time.monotonic_ns", lambda: clock[0])
    observed = _MagObserver(driver, monkeypatch)
    timers = _CadenceTimers(monkeypatch)
    active_waiters = [0]
    original_wait = driver._available.wait

    async def track_waiters() -> None:
        active_waiters[0] += 1
        try:
            await original_wait()
        finally:
            active_waiters[0] -= 1

    monkeypatch.setattr(driver._available, "wait", track_waiters)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        assert (await driver.read_frame(1.0)).sequence == 1
        os.write(master, _line(1.01, 359.0))
        await observed.wait_for_count(2)
        read = asyncio.create_task(driver.read_frame(1.0 if interrupt == "cancel" else 0.01))
        timer = await timers.wait_for_timer()
        assert timer.delay_s == pytest.approx(1.0)
        assert active_waiters[0] == 1
        if interrupt == "cancel":
            read.cancel()
            with pytest.raises(asyncio.CancelledError):
                await read
        else:
            async with asyncio.timeout(1.0):
                with pytest.raises(TimeoutError):
                    await read
        assert timer.handle.cancelled()
        assert active_waiters[0] == 0
        assert driver.health.queue_depth == 1
        assert driver.diagnostics["delivered_frames"] == 1
        # A subsequent call keeps the original output deadline and capture time.
        read = asyncio.create_task(driver.read_frame(2.0))
        next_timer = await timers.wait_for_timer(1)
        assert next_timer.delay_s == pytest.approx(1.0)
        clock[0] = 2_000_000_000
        next_timer.fire()
        async with asyncio.timeout(1.0):
            frame = await read
        assert frame.sequence == 2
        assert frame.captured_monotonic_ns == 1_000_000_000
        assert all(timer.handle.cancelled() for timer in timers.timers)
        assert active_waiters[0] == 0
        assert driver.diagnostics["delivered_frames"] == 2
        assert driver.health.dropped_frames == 0
    finally:
        await driver.close()
        os.close(master)


@pytest.mark.asyncio
@pytest.mark.parametrize("release_count", [1, 2])
async def test_short_release_edge_precedes_latest_repress(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, release_count: int
) -> None:
    master, slave = pty.openpty()
    config = _config(tmp_path, os.ttyname(slave))
    enable = Path(str(config["enable_file"]))
    enable.write_text("pressed\n", encoding="ascii")
    os.close(slave)
    driver = driver_factory().create(config)
    clock = [1_000_000_000]
    monkeypatch.setattr("fastsim_teleop_capture_glove.driver.time.monotonic_ns", lambda: clock[0])
    observed = _MagObserver(driver, monkeypatch)
    timers = _CadenceTimers(monkeypatch)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        assert (await driver.read_frame(1.0)).buttons["button.deadman"]
        for index in range(1, 2 * release_count + 1):
            enable.write_text("released\n" if index % 2 else "pressed\n", encoding="ascii")
            os.write(master, _line(1.0 + index / 100, 359.0))
            await observed.wait_for_count(index + 1)
            if index == 1:
                # The release latch and latest slot refer to the same frame.
                assert driver.health.queue_depth == 1
                assert driver.health.dropped_frames == 0
        assert driver.health.queue_depth == 2
        assert driver.health.dropped_frames == 2 * release_count - 2
        async with asyncio.timeout(1.0):
            released = await driver.read_frame(1.0)
        assert released.sequence == 2
        assert not released.buttons["button.deadman"]
        assert not timers.timers
        assert driver.health.queue_depth == 1
        read = asyncio.create_task(driver.read_frame(1.0))
        timer = await timers.wait_for_timer()
        assert timer.delay_s == pytest.approx(0.05)
        clock[0] += 50_000_000
        timer.fire()
        async with asyncio.timeout(1.0):
            pressed = await read
        assert pressed.sequence == 2 * release_count + 1
        assert pressed.buttons["button.deadman"]
        assert pressed.sequence > released.sequence
        assert driver.diagnostics["parsed_frames"] == 2 * release_count + 1
        assert driver.diagnostics["delivered_frames"] == 3
        assert driver.diagnostics["coalesced_frames"] == 2 * release_count - 2
        assert driver.health.queue_depth == 0
        assert timer.handle.cancelled()
    finally:
        await driver.close()
        os.close(master)


@pytest.mark.asyncio
async def test_expired_release_fault_precedes_fresh_pressed_frame(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    master, slave = pty.openpty()
    config = _config(tmp_path, os.ttyname(slave))
    enable = Path(str(config["enable_file"]))
    enable.write_text("pressed\n", encoding="ascii")
    os.close(slave)
    driver = driver_factory().create(config)
    clock = [1_000_000_000]
    monkeypatch.setattr("fastsim_teleop_capture_glove.driver.time.monotonic_ns", lambda: clock[0])
    observed = _MagObserver(driver, monkeypatch)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        assert (await driver.read_frame(1.0)).sequence == 1
        enable.write_text("released\n", encoding="ascii")
        os.write(master, _line(1.01, 359.0))
        await observed.wait_for_count(2)
        clock[0] += 200_000_000
        enable.write_text("pressed\n", encoding="ascii")
        os.write(master, _line(1.02, 359.0))
        await observed.wait_for_count(3)
        with pytest.raises(TimeoutError, match="deadman release expired before delivery"):
            await driver.read_frame(0.1)
        assert driver.diagnostics["stale_frames"] == 1
        assert driver.diagnostics["coalesced_frames"] == 0
        assert driver.health.dropped_frames == 1
        assert driver.health.queue_depth == 1
        assert (await driver.read_frame(1.0)).sequence == 3
        assert driver.diagnostics["delivered_frames"] == 2
    finally:
        await driver.close()
        os.close(master)


@pytest.mark.asyncio
async def test_new_epoch_clears_prior_release_latch_and_bypasses_cadence(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    master, slave = pty.openpty()
    config = _config(tmp_path, os.ttyname(slave))
    enable = Path(str(config["enable_file"]))
    enable.write_text("pressed\n", encoding="ascii")
    os.close(slave)
    driver = driver_factory().create(config)
    clock = [1_000_000_000]
    monkeypatch.setattr("fastsim_teleop_capture_glove.driver.time.monotonic_ns", lambda: clock[0])
    observed = _MagObserver(driver, monkeypatch)
    timers = _CadenceTimers(monkeypatch)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        first = await driver.read_frame(1.0)
        assert (first.connection_epoch, first.sequence) == (1, 1)
        for count, (timestamp, state) in enumerate([(1.01, "released"), (1.02, "pressed"), (0.0, "pressed")], start=2):
            enable.write_text(state + "\n", encoding="ascii")
            os.write(master, _line(timestamp, 359.0))
            await observed.wait_for_count(count)
        assert driver.health.queue_depth == 1
        assert driver.health.dropped_frames == 2
        frame = await driver.read_frame(1.0)
        assert (frame.connection_epoch, frame.sequence) == (2, 1)
        assert frame.buttons["button.deadman"]
        assert not timers.timers
        assert driver.health.queue_depth == 0
        os.write(master, _line(0.01, 359.0))
        await observed.wait_for_count(5)
        read = asyncio.create_task(driver.read_frame(1.0))
        timer = await timers.wait_for_timer()
        clock[0] += 50_000_000
        timer.fire()
        async with asyncio.timeout(1.0):
            next_frame = await read
        assert (next_frame.connection_epoch, next_frame.sequence) == (2, 2)
        assert driver.diagnostics["coalesced_frames"] == 2
        assert driver.diagnostics["delivered_frames"] == 3
        assert timer.handle.cancelled()
    finally:
        await driver.close()
        os.close(master)


@pytest.mark.asyncio
@pytest.mark.parametrize("wake", ["disconnect", "failure", "close"])
async def test_terminal_boundary_wakes_cadence_wait_and_cancels_timer(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch, wake: str
) -> None:
    master, slave = pty.openpty()
    config = {**_config(tmp_path, os.ttyname(slave)), "max_output_hz": 1.0}
    os.close(slave)
    driver = driver_factory().create(config)
    clock = [1_000_000_000]
    monkeypatch.setattr("fastsim_teleop_capture_glove.driver.time.monotonic_ns", lambda: clock[0])
    observed = _MagObserver(driver, monkeypatch)
    timers = _CadenceTimers(monkeypatch)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        assert (await driver.read_frame(1.0)).sequence == 1
        os.write(master, _line(1.01, 359.0))
        await observed.wait_for_count(2)
        read = asyncio.create_task(driver.read_frame(2.0))
        timer = await timers.wait_for_timer()
        assert timer.delay_s == pytest.approx(1.0)
        if wake == "disconnect":
            os.close(master)
            master = -1
        elif wake == "failure":

            def fail() -> bool:
                raise ValueError("reader failed during cadence wait")

            monkeypatch.setattr(driver, "_enable", fail)
            os.write(master, _line(1.02, 359.0))
        else:
            await driver.close()
        async with asyncio.timeout(1.0):
            if wake == "close":
                with pytest.raises(RuntimeError, match="closed"):
                    await read
            else:
                assert not (await read).connected
                with pytest.raises(OSError if wake == "disconnect" else ValueError):
                    await driver.read_frame(2.0)
        assert not driver.health.connected
        assert timer.handle.cancelled()
        assert driver.diagnostics["delivered_frames"] == 1
        assert len(timers.timers) == 1
    finally:
        await driver.close()
        if master >= 0:
            os.close(master)


@pytest.mark.asyncio
async def test_new_mag_cancels_prior_cadence_timer_and_keeps_latest_frame(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    master, slave = pty.openpty()
    config = _config(tmp_path, os.ttyname(slave))
    os.close(slave)
    driver = driver_factory().create(config)
    clock = [1_000_000_000]
    monkeypatch.setattr("fastsim_teleop_capture_glove.driver.time.monotonic_ns", lambda: clock[0])
    observed = _MagObserver(driver, monkeypatch)
    timers = _CadenceTimers(monkeypatch)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        assert (await driver.read_frame(1.0)).sequence == 1
        os.write(master, _line(1.01, 0.0))
        await observed.wait_for_count(2)
        read = asyncio.create_task(driver.read_frame(1.0))
        first_timer = await timers.wait_for_timer()
        os.write(master, _line(1.02, 1.0))
        await observed.wait_for_count(3)
        next_timer = await timers.wait_for_timer(1)
        assert first_timer.handle.cancelled()
        assert next_timer.delay_s == pytest.approx(0.05)
        clock[0] += 50_000_000
        next_timer.fire()
        async with asyncio.timeout(1.0):
            latest = await read
        assert latest.sequence == 3
        assert set(latest.axes.values()) == {2.0}
        assert latest.captured_monotonic_ns == 1_000_000_000
        assert driver.diagnostics["parsed_frames"] == 3
        assert driver.diagnostics["coalesced_frames"] == 1
        assert driver.diagnostics["delivered_frames"] == 2
        assert driver.health.dropped_frames == 1
        assert all(timer.handle.cancelled() for timer in timers.timers)
    finally:
        await driver.close()
        os.close(master)


@pytest.mark.asyncio
async def test_stale_mailbox_is_dropped_with_one_bounded_deadline(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    master, slave = pty.openpty()
    config = _config(tmp_path, os.ttyname(slave))
    os.close(slave)
    driver = driver_factory().create(config)
    clock = [1_000_000_000]
    monkeypatch.setattr("fastsim_teleop_capture_glove.driver.time.monotonic_ns", lambda: clock[0])
    received = asyncio.Event()
    original = driver._mag

    def observe(record: object) -> None:
        original(record)
        received.set()

    monkeypatch.setattr(driver, "_mag", observe)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        await asyncio.wait_for(received.wait(), 1.0)
        clock[0] += 200_000_000
        with pytest.raises(TimeoutError):
            await driver.read_frame(0.01)
        assert driver.diagnostics["stale_frames"] == 1
        os.write(master, _line(1.01, 359.0))
        assert (await driver.read_frame(1.0)).sequence == 2
    finally:
        await driver.close()
        os.close(master)


@pytest.mark.asyncio
async def test_failed_reader_wakes_host_and_close_releases_serial(
    tmp_path: Path, monkeypatch: pytest.MonkeyPatch
) -> None:
    master, slave = pty.openpty()
    port = os.ttyname(slave)
    config = _config(tmp_path, port)
    os.close(slave)
    driver = driver_factory().create(config)

    def fail() -> bool:
        raise ValueError("synthetic reader failure")

    monkeypatch.setattr(driver, "_enable", fail)
    try:
        await driver.open()
        os.write(master, _line(1.0, 359.0))
        assert not (await driver.read_frame(1.0)).connected
        with pytest.raises(ValueError, match="synthetic reader failure"):
            await driver.read_frame(1.0)
        assert not driver.health.connected
        assert driver.health.error_code == "serial_reader_failed"
        assert driver.diagnostics["terminal_error"] == "synthetic reader failure"
        await driver.close()
        # A real subsequent open proves the failed task did not retain TIOCEXCL.
        fd = os.open(port, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
        os.close(fd)
    finally:
        await driver.close()
        os.close(master)
