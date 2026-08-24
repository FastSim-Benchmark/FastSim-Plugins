# System boundary

FastSim owns component resolution, Scenario locking, binding and service grants,
planning captures, control authority, backend execution, plugin task ownership,
fault propagation, and lifecycle supervision.

FastSim Mission owns strict `behavior.task` admission, Action/Motion recipe
ordering, direct-joint target construction, direct embedded-base navigation
target construction, and Mission-specific diagnostics.

```text
FastSim ExecutionPlan
        |
        v
PluginBinding + public PluginServices
        |
        v
MissionPlugin -> locked Scenario state -> ScopedControlSession.observe/submit
```

The boundary is enforced by the V2 manifest and public SPI. Mission does not
receive Core composition objects, backend handles, unrestricted scene state, or
uncompiled resources. Missing public capabilities are rejected during
admission. The authoritative details are in
[FastSim Mission public interface](fastsim-plugin.md).
