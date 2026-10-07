# Core physics hold integration

Model Host `0.2.11` requires Core `>=0.1.0a45,<0.2`. The inference freeze path needs
`fastsim.physics.hold@1`: plugin scheduling alone cannot prevent backend physics
steps. This directory delivers the matching Core change alongside the Plugins code.
Mission's physical Action scoring contract is unchanged.

This extends the source snapshot used by the FastSim Run / FastSim-Model evaluation
tutorial: Core `0.1.0a44` and Model Host `0.2.9`. The `0.1.0a45` / `0.2.11` versions
are the freeze integration versions. The independent `fastsim-model serve` service
and `fastsim run` simulator workflow remain the same. Applying the companion Core
patch is required; upgrading only the Model Host does not supply the physics hold.

## Apply to the supported Core base

The patch targets Core `0.1.0a44`, commit `21b6da29cc7b078f654d0446eeb92334468aef6d`.
`manifest.json` records the patch digest and all resulting source digests. For another
Core revision, port these authority and grant changes deliberately and rerun the
boundary tests; do not apply the patch blindly or change only the version string.

From the Core checkout, with this Plugins checkout at `../FastSim-Plugins`:

```bash
git apply --check ../FastSim-Plugins/integrations/core-physics-hold/fastsim-0.1.0a45-physics-hold.patch
git apply ../FastSim-Plugins/integrations/core-physics-hold/fastsim-0.1.0a45-physics-hold.patch
python -m pip install -e .
python -m pip install -e ../FastSim-Plugins/packages/fastsim-plugin-model
```

Use the simulator environment's Python. The external model service needs no hold
service, simulator authority or scoring package. Do not reinstall it with the
simulator's environment. Asset, backend and other plugin dependencies remain those
of the application's project.

Verify the patched Core:

```bash
python -m pytest -q tests/unit/runtime/test_physics_hold.py tests/unit/application/test_service_broker.py
```

From the Plugins checkout, verify the Model Host:

```bash
python -m pytest -q packages/fastsim-plugin-model/tests
```

## Service and ownership contract

- Only a `control_producer` with scoped control may request `physics.hold`.
- `acquire(channels)` waits for an authorized complete observation boundary. Its
  token is scoped to the Run, generation and plugin; ownership is retained across
  cancellation of acquisition. Sensor warmup may step before the hold is acquired.
- `snapshot(hold)` reports the stable physical tick and simulation clock.
- `execute(hold, session_id, chunk_id)` accepts only an already admitted submission
  owned by this plugin and generation. It permits stepping until that chunk is
  terminal, then freezes before another backend step. Another owner's hold or
  manual pause still blocks physics.
- `abort(hold)` removes that hold and pauses its current generation. Old generation
  aborts have no effect. Reset/stop clear holds; the mailbox remains responsive.
- This is a boundary hold, not a lifecycle resume operation or a zero-velocity
  command. During a normal hold, the Run may remain `running` while backend physics
  does not advance. Held control admission runs without requiring a physical tick.

Enable the YAML field and configure all selected model sensors at the physics
frequency as described in the [Model Host tutorial](../../packages/fastsim-plugin-model/README.md#freeze-physics-during-sequential-inference).
