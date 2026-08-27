# FastSim deterministic virtual Teleop reference

Release `0.1.7` is the test/reference distribution for Teleop Host `0.2.7`. It
publishes an installable virtual Driver and a simple joint mapping through the
production Teleop SPI entry-point groups. It is deterministic and dependency-light,
so Host conformance can exercise axes, poses, deadman, watchdog, disconnect and
reconnect without pretending that physical hardware was tested.

It is not a production hardware driver and is not installed as a dependency of the
Teleop Host.

The virtual Driver timestamps each frame when it is emitted, preserves a scheduled
delay across bounded watchdog reads, and never creates robot commands. Its script is
bounded by the explicit `queue_capacity`.

The reference Mapping consumes `axis.joint1`, `pose.hand`, and the complete canonical
`robot.joint_position` observation. The manifest schema and runtime both require
`joint_indices` to contain exactly seven unique indexes;
the DROID reference uses `[0, 1, 2, 3, 4, 5, 6]` to project a 13-axis articulation
observation into the seven-axis `arm` target. It emits only `ControlIntentBatch@1`.
