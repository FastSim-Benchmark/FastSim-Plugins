# FastSim Model Transport SPI

This distribution defines the versioned inference request/response envelope and the
transport factory contract used by the FastSim Model Host. A transport owns local or
remote I/O, deadlines, cancellation, and connection lifecycle. It does not read
FastSim observations, interpret robot actions, or construct control chunks.
