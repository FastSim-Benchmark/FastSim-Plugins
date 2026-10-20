# Changelog

## Unreleased — optional native-paused Host

- Add `plugin://fastsim/model-paused@0.1.0` with a separate factory and execution
  module; preserve the default Host implementation and released manifests.
- Freeze physics through the scoped public `physics.pause@1` service while
  encoding observations, waiting for inference, decoding and admitting actions.
- Prepare lower-rate observations explicitly through native alignment steps and
  stop each admitted action chunk using `pause_at_boundary`.
- Publish pause/alignment evidence as public events, handle cancellation and
  failure cleanup, and support explicitly configured named camera channels.


## 0.2.9 - 2026-09-10

- Wait for complete, fresh required observations before every inference, including
  startup and subsequent cycles with sparse sensor cadences.
- Bound readiness with `scheduling.observation_timeout_s` (default 30 seconds),
  preserve canonical snapshot/token identity, and honor stop/reset while waiting.
- Keep provider errors visible and preserve all historical catalog manifests.

## 0.2.8 - 2026-08-28

- Accept FastSim Core `>=0.1.0a15,<0.2` and compatible `0.2.x` Control
  Producer Kit releases.
- Accept compatible `0.1.x` control-source, model-adapter, and model-transport
  SPI releases without widening across their next minor boundary.
- Use FastSim Core's applied-frame event when available so receding-horizon
  scheduling does not poll at one-millisecond intervals; preserve bounded ticket
  polling as the compatibility path for earlier compatible Core revisions.
