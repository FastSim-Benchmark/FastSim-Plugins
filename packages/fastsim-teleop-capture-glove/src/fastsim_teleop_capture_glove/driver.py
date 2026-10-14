"""Read-only serial Driver; robot calibration and control remain outside this module."""

from __future__ import annotations

import asyncio
import math
import os
import stat
import time
from collections.abc import Mapping
from pathlib import Path
from types import MappingProxyType
from typing import cast

from fastsim_teleop_driver_spi import (
    DeviceFrame,
    DriverCapabilities,
    DriverHealth,
    TeleopDeviceDriverDescriptor,
)

from .protocol import ByteFramer, ImuRecord, MagRecord, Record, shortest_signed_delta_degrees
from .transport import PosixSerialTransport

CHANNELS = tuple(
    f"axis.{finger}{index}"
    for finger, count in (("thumb", 5), ("index", 5), ("middle", 5), ("ring", 5), ("pinky", 4), ("wrist", 4))
    for index in range(1, count + 1)
)
_CONFIG_FIELDS = frozenset({"device_id", "port", "baud_rate", "sensor_zero_degrees", "enable_file", "max_line_bytes"})
_OPTIONAL_CONFIG_FIELDS = frozenset({"max_output_hz"})
DRIVER_CONFIG_SCHEMA = {
    "type": "object",
    "properties": {
        "device_id": {"type": "string"},
        "port": {"type": "string"},
        "baud_rate": {"type": "integer", "minimum": 1},
        "sensor_zero_degrees": {
            "type": "array",
            "minItems": 28,
            "maxItems": 28,
            "items": {"type": "number", "minimum": 0, "maximum": 360},
        },
        "enable_file": {"type": "string"},
        "max_line_bytes": {"type": "integer", "minimum": 256, "maximum": 65536},
        "max_output_hz": {"type": "number", "minimum": 1, "maximum": 1000},
    },
    "required": ["device_id", "port", "baud_rate", "sensor_zero_degrees", "enable_file", "max_line_bytes"],
    "additionalProperties": False,
}
DRIVER_DESCRIPTOR = TeleopDeviceDriverDescriptor(
    component_id="teleop-driver://fastsim/capture-glove-serial",
    component_version="0.1.0",
    distribution="fastsim-teleop-capture-glove",
    distribution_version="0.1.0",
    entry_point_name="fastsim.capture_glove_serial",
    entry_point_value="fastsim_teleop_capture_glove:driver_factory",
    capabilities=DriverCapabilities(axes=tuple(sorted(CHANNELS)), buttons=("button.deadman",)),
    config_schema=DRIVER_CONFIG_SCHEMA,
)


class CaptureGloveSerialDriver:
    """Full-rate parsing with bounded latest-frame delivery and a software enable.

    Restart the Run after unplugging. A device timestamp rollback creates a new
    epoch and requires the Host's normal neutral/release/press sequence again.
    No physical deadman signal is inferred from the force sensors.
    """

    def __init__(
        self,
        *,
        device_id: str,
        port: str,
        baud_rate: int,
        sensor_zero_degrees: tuple[float, ...],
        enable_file: str,
        max_line_bytes: int,
        max_output_hz: float = 20.0,
    ) -> None:
        # Reuse the SPI's ID validation without synthesizing any live input.
        DriverHealth(device_id, False, 1, None, 0, 0)
        self._device_id = device_id
        self._transport = PosixSerialTransport(port, baud_rate)
        self._zeros = sensor_zero_degrees
        self._enable_file = Path(enable_file)
        self._framer = ByteFramer(max_line_bytes=max_line_bytes)
        self._latest: DeviceFrame | None = None
        self._release_latch: DeviceFrame | None = None
        self._available = asyncio.Event()
        self._output_interval_ns = math.ceil(1_000_000_000 / max_output_hz)
        self._max_output_hz = max_output_hz
        self._next_output_ns = 0
        self._delivered_epoch: int | None = None
        self._last_input_deadman: bool | None = None
        self._task: asyncio.Task[None] | None = None
        self._opened = False
        self._closed = False
        self._connected = False
        self._epoch = 1
        self._sequence = 0
        self._last_time: float | None = None
        self._drops = 0
        self._duplicates = 0
        self._stale_frames = 0
        self._parsed_frames = 0
        self._coalesced_frames = 0
        self._delivered_frames = 0
        self._error_code: str | None = None
        self._failure: BaseException | None = None
        self._telemetry: dict[str, tuple[int, Record]] = {}

    @property
    def descriptor(self) -> TeleopDeviceDriverDescriptor:
        return DRIVER_DESCRIPTOR

    @property
    def health(self) -> DriverHealth:
        return DriverHealth(
            self._device_id,
            self._connected,
            self._epoch,
            self._sequence or None,
            int(self._latest is not None)
            + int(self._release_latch is not None and self._release_latch is not self._latest),
            self._drops,
            self._error_code,
        )

    @property
    def telemetry(self) -> Mapping[str, tuple[int, Record]]:
        """Latest raw records with independent local receive timestamps; not synchronized poses."""
        return MappingProxyType(dict(self._telemetry))

    @property
    def diagnostics(self) -> Mapping[str, object]:
        return {
            "invalid_lines": self._framer.invalid_lines,
            "oversized_lines": self._framer.oversized_lines,
            "last_protocol_error": self._framer.last_error,
            "duplicate_timestamps": self._duplicates,
            "stale_frames": self._stale_frames,
            "dropped_frames": self._drops,
            "parsed_frames": self._parsed_frames,
            "coalesced_frames": self._coalesced_frames,
            "delivered_frames": self._delivered_frames,
            "max_output_hz": self._max_output_hz,
            "serial_cleanup_errors": tuple(str(error) for error in self._transport.cleanup_errors),
            "terminal_error": None if self._failure is None else str(self._failure),
        }

    async def open(self) -> None:
        if self._opened or self._closed:
            raise RuntimeError("capture glove Driver may be opened exactly once")
        await self._transport.open()
        self._opened = True
        self._connected = True
        self._task = asyncio.create_task(self._pump(), name="capture-glove-serial")
        self._task.add_done_callback(self._pump_done)

    async def read_frame(self, timeout_s: float) -> DeviceFrame:
        if not self._opened or self._closed:
            raise RuntimeError("capture glove Driver is not open")
        if isinstance(timeout_s, bool) or not isinstance(timeout_s, (int, float)):
            raise ValueError("read timeout must be finite and positive")
        if not math.isfinite(timeout_s) or timeout_s <= 0:
            raise ValueError("read timeout must be finite and positive")
        async with asyncio.timeout(timeout_s):
            while True:
                if self._closed:
                    raise RuntimeError("capture glove Driver is closed")
                if self._failure is not None and self._latest is None:
                    raise self._failure
                frame = self._release_latch if self._release_latch is not None else self._latest
                self._available.clear()
                if frame is None:
                    await self._read_wait_event(None)
                    continue
                now_ns = time.monotonic_ns()
                age_ns = now_ns - frame.captured_monotonic_ns
                if frame.connected and not 0 <= age_ns <= timeout_s * 1_000_000_000:
                    expired_release = frame is self._release_latch
                    self._consume(frame)
                    self._stale_frames += 1
                    self._drops += 1
                    if expired_release:
                        # Surface lost release freshness before any newer
                        # pressed frame; the Host must fail closed first.
                        raise TimeoutError("deadman release expired before delivery")
                    continue
                # Safety boundaries bypass the normal delivery cadence. A
                # latched release cannot be overwritten by a rapid re-press.
                urgent = (
                    not frame.connected
                    or frame is self._release_latch
                    or frame.connection_epoch != self._delivered_epoch
                )
                if urgent or now_ns >= self._next_output_ns:
                    self._consume(frame)
                    self._next_output_ns = now_ns + self._output_interval_ns
                    self._delivered_epoch = frame.connection_epoch
                    if frame.connected:
                        self._delivered_frames += 1
                    return frame
                await self._read_wait_event((self._next_output_ns - now_ns) / 1_000_000_000)

    async def _read_wait_event(self, timeout_s: float | None) -> None:
        handle = None if timeout_s is None else asyncio.get_running_loop().call_later(timeout_s, self._available.set)
        try:
            await self._available.wait()
        finally:
            if handle is not None:
                handle.cancel()

    def _consume(self, frame: DeviceFrame) -> None:
        if self._release_latch is frame:
            self._release_latch = None
        if self._latest is frame:
            self._latest = None

    def _enable(self) -> bool:
        # A missing/invalid local switch is a visible fail-closed release.
        try:
            fd = os.open(self._enable_file, os.O_RDONLY | os.O_NONBLOCK | os.O_CLOEXEC)
            try:
                if not stat.S_ISREG(os.fstat(fd).st_mode):
                    self._error_code = "enable_file_invalid"
                    return False
                value = os.read(fd, 16)
            finally:
                os.close(fd)
        except OSError:
            self._error_code = "enable_file_unavailable"
            return False
        if value not in (b"released", b"released\n", b"pressed", b"pressed\n"):
            self._error_code = "enable_file_invalid"
            return False
        self._error_code = None
        return value.startswith(b"pressed")

    def _publish(self, frame: DeviceFrame) -> None:
        if not frame.connected:
            if self._release_latch is not None and self._release_latch is not self._latest:
                self._coalesced_frames += 1
                self._drops += 1
            self._release_latch = None
        elif self._last_input_deadman is True and not frame.buttons["button.deadman"]:
            if self._release_latch is None:
                self._release_latch = frame
        if self._latest is not None and self._latest is not self._release_latch:
            self._coalesced_frames += 1
            self._drops += 1
        self._latest = frame
        if frame.connected:
            self._last_input_deadman = frame.buttons["button.deadman"]
        self._available.set()

    def _mag(self, record: MagRecord) -> None:
        self._parsed_frames += 1
        if self._last_time is not None:
            if record.timestamp_s == self._last_time:
                self._duplicates += 1
                return
            if record.timestamp_s < self._last_time:
                self._epoch += 1
                self._sequence = 0
                if self._release_latch is not None and self._release_latch is not self._latest:
                    self._coalesced_frames += 1
                    self._drops += 1
                self._release_latch = None
                self._last_input_deadman = None
        self._last_time = record.timestamp_s
        self._sequence += 1
        axes = {
            channel: shortest_signed_delta_degrees(angle, zero)
            for channel, angle, zero in zip(CHANNELS, record.angles_deg, self._zeros, strict=True)
        }
        self._publish(
            DeviceFrame(
                device_id=self._device_id,
                connection_epoch=self._epoch,
                sequence=self._sequence,
                captured_monotonic_ns=time.monotonic_ns(),
                connected=True,
                connection_quality=1.0,
                axes=axes,
                buttons={"button.deadman": self._enable()},
            )
        )

    async def _pump(self) -> None:
        while True:
            try:
                chunk = await self._transport.read(timeout_s=0.1, max_bytes=65536)
            except TimeoutError:
                continue
            for record in self._framer.feed(chunk):
                tag = "MAG" if isinstance(record, MagRecord) else "IMU" if isinstance(record, ImuRecord) else "FOR"
                self._telemetry[tag] = (time.monotonic_ns(), record)
                # IMU/FOR are parsed and counted, never treated as joint angles,
                # absolute world poses, deadman input, or MAG freshness.
                if isinstance(record, MagRecord):
                    self._mag(record)

    def _pump_done(self, task: asyncio.Task[None]) -> None:
        # Report failed background work to the Host; never leave a dead reader
        # looking connected or turn programming/configuration errors into timeouts.
        if task.cancelled():
            return
        error = task.exception()
        self._failure = error if error is not None else RuntimeError("serial reader stopped unexpectedly")
        self._connected = False
        self._error_code = "serial_disconnected" if isinstance(error, OSError) else "serial_reader_failed"
        if self._closed:
            return
        self._sequence += 1
        self._publish(
            DeviceFrame(
                device_id=self._device_id,
                connection_epoch=self._epoch,
                sequence=self._sequence,
                captured_monotonic_ns=time.monotonic_ns(),
                connected=False,
                connection_quality=0.0,
            )
        )

    async def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        self._connected = False
        self._available.set()
        try:
            if self._task is not None:
                self._task.cancel()
                # The done callback records failures and wakes the Host. Closing
                # does not re-raise an already reported serial read failure.
                await asyncio.wait((self._task,))
        finally:
            await self._transport.close()


class CaptureGloveDriverFactory:
    @property
    def descriptor(self) -> TeleopDeviceDriverDescriptor:
        return DRIVER_DESCRIPTOR

    def create(self, config: Mapping[str, object]) -> CaptureGloveSerialDriver:
        if (
            not isinstance(config, Mapping)
            or not frozenset(config) >= _CONFIG_FIELDS
            or frozenset(config) - (_CONFIG_FIELDS | _OPTIONAL_CONFIG_FIELDS)
        ):
            raise ValueError("capture glove Driver config fields differ from its declared schema")
        for key in ("device_id", "port", "enable_file"):
            if type(config[key]) is not str or not config[key]:
                raise ValueError(f"{key} must be a non-empty string")
            if "\x00" in cast(str, config[key]):
                raise ValueError(f"{key} must not contain NUL bytes")
        baud = config["baud_rate"]
        bound = config["max_line_bytes"]
        if type(baud) is not int or baud <= 0:
            raise ValueError("baud_rate must be a positive integer")
        if type(bound) is not int or not 256 <= bound <= 65536:
            raise ValueError("max_line_bytes must be in [256,65536]")
        output_hz = config.get("max_output_hz", 20.0)
        if (
            isinstance(output_hz, bool)
            or not isinstance(output_hz, (int, float))
            or not math.isfinite(output_hz)
            or not 1 <= output_hz <= 1000
        ):
            raise ValueError("max_output_hz must be finite and in [1,1000]")
        zeros = config["sensor_zero_degrees"]
        if not isinstance(zeros, (list, tuple)) or len(zeros) != 28:
            raise ValueError("sensor_zero_degrees must contain 28 explicit calibration values")
        if any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v) or not 0 <= v < 360
            for v in zeros
        ):
            raise ValueError("sensor zero angles must be finite degrees in [0,360)")
        return CaptureGloveSerialDriver(
            device_id=cast(str, config["device_id"]),
            port=cast(str, config["port"]),
            baud_rate=baud,
            sensor_zero_degrees=tuple(float(v) for v in zeros),
            enable_file=cast(str, config["enable_file"]),
            max_line_bytes=bound,
            max_output_hz=float(output_hz),
        )


def driver_factory() -> CaptureGloveDriverFactory:
    return CaptureGloveDriverFactory()
