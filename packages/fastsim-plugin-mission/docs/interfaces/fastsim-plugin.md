# FastSim Mission public interface

This document is the authoritative integration contract for version `0.1.0`.
Older ADRs and internal runtime documents describe imported implementation
history; they do not add public FastSim fields or compatibility paths.

## Identity and discovery

| Contract | Value |
| --- | --- |
| Distribution | `fastsim-plugin-mission==0.1.0` |
| Component | `plugin://fastsim/mission@0.1.0` |
| Component schema | `fastsim-component/2` |
| Runtime API | `fastsim-plugin-runtime/1` |
| Component entry point | `fastsim.mission -> fastsim_plugin_mission.catalog:component_index` |
| Factory entry point | `fastsim.mission -> fastsim_plugin_mission.factory:plugin_factory` |
| Lifecycle | `prepare/start/stop/close` |

The catalog requires `scene` and `behavior`, rejects `evaluation`, accepts
dynamic robot/articulation bindings, and requests only these public services:
`control`, `control.targets`, `planning.capture`, and `scenario.read`.

## Scenario input

The only accepted `behavior` value is:

```yaml
behavior:
  task:
    - name: action_name
      type: grasp
      robot: binding_role
      motions:
        close:
          kind: joints
          arm: resource_group
          joints: {joint1: 0.0}
```

`task` is a non-empty Action list. There is no `actions` property at this
FastSim boundary. The adapter assigns the local plugin instance as the internal
execution name and supplies fixed safe policy defaults; user-authored legacy
Task envelope fields are not accepted.

## Runtime path

During `prepare`, Mission validates the exact `PluginBinding`, Scenario
identity, locked `scene` and `behavior`, target grant, command-space identity,
and authored joint names. It opens no control session and captures no live
state.

During `start`, one Host-owned task executes Action and Motion recipe order.
Each direct joint Motion performs a fresh `PluginClient.capture`, fills omitted
joints from that coherent capture, and calls `PluginClient.control.joints` with
the capture as provenance. Non-success terminal control results fail the
plugin. `stop` and `close` cancel outstanding work and close the public client.

## Fail-closed capability table

| Mission feature | FastSim public contract | Status |
| --- | --- | --- |
| Direct joint target | capture + `joint.position@1` | Implemented |
| Pose/EE target | low-level command space exists, but Mission pose/resource/frame closure is incomplete | Rejected |
| Navigation target/path | low-level command spaces exist, but Mission planning/resource closure is incomplete | Rejected |
| Planned trajectory | no public planner discovery/locked planner grant | Rejected |
| Attachment mutation | no public plugin service | Rejected |
| Snapshot retry/rollback | no public plugin checkpoint/restore service | Rejected |
| External Task/pose resource | no general resource grant for this plugin | Not accepted |
| Object binding | dynamic plugin bindings allow only robot/articulation | Not accepted |

No internal Core object, backend SDK, repository path, manual factory
registration, or source patch is used to bypass a missing contract.
