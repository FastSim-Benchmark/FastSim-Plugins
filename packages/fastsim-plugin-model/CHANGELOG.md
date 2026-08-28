# Changelog

## 0.2.8 - 2026-08-28

- Accept FastSim Core `>=0.1.0a15,<0.2` and compatible `0.2.x` Control
  Producer Kit releases.
- Accept compatible `0.1.x` control-source, model-adapter, and model-transport
  SPI releases without widening across their next minor boundary.
- Use FastSim Core's applied-frame event when available so receding-horizon
  scheduling does not poll at one-millisecond intervals; preserve bounded ticket
  polling as the compatibility path for earlier compatible Core revisions.
