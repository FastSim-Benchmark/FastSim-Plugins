# System boundary

FastSim owns component resolution, Scenario locking, binding and service grants,
planning captures, control authority, backend execution, plugin task ownership,
fault propagation, and lifecycle supervision.

FastSim Mission owns strict `behavior.task` admission, Action/Motion recipe
ordering, direct-joint target construction, direct embedded-base navigation
target construction, profiled pose/joint planning, attachment-tail intent, and
Mission-specific diagnostics. FastSim retains physical scene-command and
control authority; Mission can use them only through its scoped grants.

```text
FastSim ExecutionPlan
        |
        v
PluginBinding + public PluginServices
        |
        v
MissionPlugin -> locked Scenario + central captured facts -> scoped command/control services
```

The boundary is enforced by the V2 manifest and public SPI. Mission does not
receive Core composition objects, backend handles, unrestricted scene state, or
uncompiled resources. `CollisionWorld` and `RobotAttachmentState` remain the
central planning facts; cuRobo receives a derived, attested representation and
never becomes attachment authority. Missing public capabilities are rejected during
admission. The authoritative details are in
[FastSim Mission public interface](fastsim-plugin.md).
