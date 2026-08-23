# FastSim Control Producer Kit

Optional helpers for implementing asynchronous FastSim `0.1.0a1` control
producers. The
package uses only public FastSim APIs and does not define a new plugin SPI. It
publishes no FastSim entry point.

The package provides strict lifecycle state, generation fencing, heartbeat
supervision, bounded execution ownership, deterministic `ControlChunk`
construction, and explicit cleanup. Model, device, planner, and task behavior
remain the responsibility of the consuming plugin.
