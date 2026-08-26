# FastSim Mission public interface

This document is the authoritative integration contract for version `0.1.5`.
Older ADRs and internal runtime documents describe imported implementation
history; they do not add public FastSim fields or compatibility paths.

## Identity and discovery

| Contract | Value |
| --- | --- |
| Distribution | `fastsim-plugin-mission==0.1.5` |
| Component | `plugin://fastsim/mission@0.1.5` |
| Component schema | `fastsim-component/2` |
| Runtime API | `fastsim-plugin-runtime/1` |
| Component entry point | `fastsim.mission -> fastsim_plugin_mission.catalog:component_index` |
| Factory entry point | `fastsim.mission -> fastsim_plugin_mission.factory:plugin_factory` |
| Lifecycle | `prepare/start/stop/close` |

The catalog requires `scene` and `behavior`, rejects `evaluation`, accepts
dynamic robot/articulation bindings, and requires these public services:
`control`, `control.targets`, `event.publish`, and `scenario.read`. It declares
`planning.capture` as optional. The runtime never requests that service unless
`config.world_capture.enabled` is true.

Mission publishes bounded `mission.motion.*`, `mission.capture.completed`, and
`mission.completed` events. Application clients can verify ordered terminal
completion without accessing the plugin object or a private Host handle.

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
authored joint names, direct-navigation embedded-base declaration, and—on the
default direct path—complete initial positions for each used target group. It
opens no control session and captures no live state. When world capture is
enabled, locked initial joint positions are not required because every Motion
starts from the captured live physical state; the locked entity pose remains
the direct-navigation origin.

During `start`, one Host-owned task executes Action and Motion recipe order.
Mission seeds each used target from the locked Scenario pose and
`initial_state.joints`; successful segments advance that commanded state.
Joint Motion fills omitted joints from that state. Navigation Motion maps its
absolute world `x/y/yaw` goal from the locked entity SE(2) origin to the
`(m, m, rad)` embedded-base joints; this is a direct segment, not
obstacle-aware planning. Mission then obtains an authoritative committed `ControlContext` from
`ScopedControlSession.observe` and submits a bounded two-frame
`joint.position@1` chunk through that same scoped session. The session context,
dependency, and observation reference provide control admission authority;
non-success terminal results fail the plugin. `stop` and `close` cancel
outstanding work and close the scoped control session.

With `world_capture.enabled: true`, each Motion instead acquires one coherent
public planning capture through `fastsim.plugins.easy.PluginClient`. Mission
reads live target joints, entity/link/articulation state, and frame transforms.
`world_capture.geometry: true` selects a collision-aware capture, reads geometry
transforms, resolves every advertised resource through the capture lease, and
verifies its bounded bytes against SHA-256. `PluginClient` revalidates the same
capture and supplies the planning submission handle to control. A reset or
world change returns a typed failure and no stale result is retried. Motions
remain direct joint Motions; this path is acceptance wiring, not a mock solver.

## Fail-closed capability table

| Mission feature | FastSim public contract | Status |
| --- | --- | --- |
| Direct joint target | locked initial state + scoped control context + `joint.position@1` | Implemented |
| Direct navigation target | locked entity pose + manifest-declared holonomic embedded base + `joint.position@1` | Implemented |
| Live coherent state for direct Motion | optional `planning.capture` + public `PluginClient` revalidation | Implemented, opt-in |
| Collision publication/resource integrity | collision-aware capture + bounded resource lease reads + SHA-256 | Implemented, opt-in |
| Pose/EE target | low-level command space exists, but Mission pose/resource/frame closure is incomplete | Rejected |
| Planned navigation path | low-level command spaces exist, but Mission planning/resource closure is incomplete | Rejected |
| Planned trajectory | no public planner discovery/locked planner grant | Rejected |
| Attachment mutation | no public plugin service | Rejected |
| Snapshot retry/rollback | no public plugin checkpoint/restore service | Rejected |
| External Task/pose resource | no general resource grant for this plugin | Not accepted |
| Object binding | dynamic plugin bindings allow only robot/articulation | Not accepted |

No internal Core object, backend SDK, repository path, manual factory
registration, or source patch is used to bypass a missing contract.
