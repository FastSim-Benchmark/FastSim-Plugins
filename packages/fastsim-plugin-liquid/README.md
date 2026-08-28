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
