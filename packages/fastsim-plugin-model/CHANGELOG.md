# Changelog

## 0.2.11

- Add opt-in sequential `pause_simulation_during_inference` using Core's scoped `physics.hold@1` service (Core >=0.1.0a45).
- Hold observation, request encoding, remote inference, response decode/IK and admission at one physical boundary; refreeze on chunk completion without idle ticks.
- Publish timing/ownership audit events; preserve manual pause and generation isolation; abort failed inference into a paused Run.
- Reject receding-horizon freeze and missing fresh boundary observations explicitly.
- Publish G2 SDK adapter 0.1.1 with the updated distribution descriptor; retain historical catalog manifests.


## 0.2.10 - 2026-09-24

- Add the G2 SDK wire adapter for the isolated 1e model evaluation.
- Fail a sequential model chunk when its terminal status is not successful.
- Wait for policy-selected required observation channels before inference.
- Preserve the original 0.2.9 manifest and publish a new catalog release.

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
