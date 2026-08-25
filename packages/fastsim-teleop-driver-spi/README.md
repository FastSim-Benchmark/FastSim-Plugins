# FastSim Teleop Driver SPI

`fastsim-teleop-driver-spi` defines the small, simulator-independent boundary between
the FastSim Teleop Host and an installable device or remote-input driver. It contains
immutable `DeviceFrame@1`, capability and health records, plus runtime-checkable Driver
and factory protocols.

Drivers translate hardware or protocols into device signals. They do not import
FastSim Core, know robot semantics, read a simulator, or construct control commands.
Hardware SDKs belong in individual driver distributions and must be imported lazily.

Python 3.11 and 3.12 are supported.
