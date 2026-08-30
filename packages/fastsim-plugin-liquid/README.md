# FastSim Liquid Plugin

`fastsim-plugin-liquid` turns a small declarative configuration into FastSim's
runtime-owned reservoir and emitter services. It contains no simulator-specific
code. Availability is determined by the selected backend's liquid capabilities.

```yaml
plugins:
  liquid:
    use: plugin://fastsim/liquid
    config:
      reservoirs:
        kettle_water:
          fluid: water
          capacity_ml: 700
          initial_volume_ml: 500
      emitters:
        kettle_spout:
          fluid: water
          bind: objects.kettle
          position_m: [0.18, 0.0, 0.12]
          direction: [1.0, 0.0, 0.0]
          reservoir: kettle_water
          flow:
            rate_ml_s: 45
            speed_m_s: 0.35
            spread_radius_m: 0.008
            spray_half_angle_deg: 24
          trigger: {mode: gravity_pour, start_angle_deg: 30, stop_angle_deg: 40}
```

`bind` accepts a public entity ID, articulation link ID, or declared Frame ID.
Omit it for a world-fixed outlet. The outlet pose and direction are parent-local;
parent point velocity is inherited by default.

## On-demand visual flow

Use a manual trigger with `enabled: false` to register an outlet during plugin
startup without turning it on:

```yaml
emitters:
  cup_faucet:
    fluid: water
    position_m: [0.0, 0.0, 0.8]
    direction: [0.0, 0.0, -1.0]
    enabled: false
    trigger: manual
    flow: {rate_ml_s: 60, volume_ml: 20, speed_m_s: 0.35}
```

Core returns that emitter in `paused` state. `LiquidPlugin.start_emitter`,
`pause_emitter`, `stop_emitter`, and `emitter_status` provide synchronous,
single-service-call operations within an intact generation for direct plugin
hosts and tests. Every result is checked against the declared emitter ID, fluid,
reservoir, generation, and state.
`stop_emitter` is permanent for the current schedule and generation; use
`pause_emitter` when that same non-terminal schedule must resume. Plugin shutdown
stops every registered emitter in reverse order and is idempotent after every
emitter has a terminal or confirmed-absent receipt. A partial registration
failure also cleans up the current and all previously registered emitters. Failed
or non-terminal cleanup receipts remain pending, are reported together with the
original registration failure, and are retried by the next `stop` or `close`; the
controller does not mark itself closed while any pending emitter remains. Even
when that rollback completes, the one-shot `start()` attempt is consumed: the
same plugin instance cannot call `start()` again and may only be closed. Retrying
requires a newly prepared plugin instance.

Within one generation, receipts are history checked: `started_tick` and the
reservation are stable, emitted counters never move backwards, reservoir volume
never increases, and terminal states are absorbing. A manual enable operation
must return `active` and flowing. Reservoir creation also proves that the complete
initial volume exists and that all configured reservoirs and emitters belong to
one positive Runtime generation.

Core reset removes emitter schedules. If a configured-emitter operation receives
an unknown-ID `KeyError`, the controller first proves that **every** old configured
ID is absent. It then verifies a strictly newer, coherent reservoir generation,
re-registers the complete authored request batch, and retries the original
operation once. Mixed present/missing state, a same-generation response, a second
operation failure, or incomplete rollback fails closed. This is generation
re-registration, not checkpoint restoration: it creates a new-generation
schedule from each request's authored initial state rather than reviving a
terminal old schedule. It does not restore emitted particles, counters, scheduler
residuals, receiver contents, or any other physical state. Those require an
explicit Runtime/backend physical snapshot contract.

The managed plugin SPI only publishes lifecycle methods; it does not make one
plugin instance discoverable by another plugin. A Mission integration must
request the shared public `fluid.emitters` service. It may submit its own
digest-pinned bounded request through `start/status/stop`, or operate a
preconfigured paused emitter through `status/set_enabled/stop`; it must not
import or discover the liquid plugin instance. These operations control particle
visuals only: they do not prove that a cup contains a measured liquid volume.
