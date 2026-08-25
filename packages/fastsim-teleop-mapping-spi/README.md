# FastSim Teleop Mapping SPI

`fastsim-teleop-mapping-spi` defines the installable mapping boundary from a canonical
`DeviceFrame@1` to the shared `ControlIntentBatch@1`. A Mapping can calibrate signals,
apply dead zones and coordinate transforms, and select a robot-facing command-space
intent. It cannot open hardware, obtain FastSim control authority, or construct a
`ControlChunk`.

Python 3.11 and 3.12 are supported.
