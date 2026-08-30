# FastSim Mission

[English](README.md) | [简体中文](README.zh-CN.md)

FastSim Mission is an independently installable FastSim control-producer plugin.
It discovers an immutable Scenario through FastSim's public `scenario.read`
service, admits `scenario.behavior.task`, and submits bounded control through
public scoped services. Coherent live world capture is opt-in, so the default
direct-joint path does not pay for planning or collision-geometry capture.

The distribution identity is `fastsim-plugin-mission`; the component identity is
`plugin://fastsim/mission`. The wheel publishes exactly the two FastSim entry
point groups required by Core: `fastsim.components` and `fastsim.plugins`.

Task-owned solver declarations live under the Mission plugin's private
`config.solvers` mapping. For example, the native navigation backend needs no
routine tuning because reverse motion and in-place rotation are enabled by
default:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      solvers:
        navigation:
          backend: fastsim_navigation
          role: navigation
          config: {}
```

For planning integration or public-contract acceptance, enable the optional
world-capture path explicitly:

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      world_capture:
        enabled: true
        geometry: true
```

Each Motion then uses FastSim's public `PluginClient` to capture live joint,
entity, link, articulation, and frame state. With `geometry: true`, it also
captures geometry transforms and resolves every digest-pinned resource as
bounded bytes. The same one-shot capture is revalidated immediately before the
existing direct joint Motion is submitted. Reset or world change therefore
fails closed; Mission does not submit a stale command or pretend this wiring is
a motion solver.

## Canonical Scenario shape

`task` is the ordered Action list. There is no `schema`, `actions`, external
Task document, or compatibility alias inside `behavior`.

```yaml
scenario:
  behavior:
    task:
      - name: close
        type: grasp
        robot: arm
        motions:
          close:
            kind: joints
            arm: arm
            joints:
              joint1: 0.0
              joint2: 0.0
```

FastSim keeps `behavior` as a mapping and locks it into the ExecutionPlan. The
Mission plugin rejects unknown `behavior` fields and empty Task lists.

## Implemented FastSim path

- static `fastsim-component/2` catalog and digest-checked component index;
- installed `PluginFactory` with `fastsim-plugin-runtime/1` descriptor;
- managed `prepare/start/stop/close` lifecycle;
- exact locked Scenario identity and `scene`/`behavior` reads;
- compile-derived dynamic robot/articulation bindings and scoped control grants;
- required `control`, `control.targets`, `event.publish`, and `scenario.read` services, plus an
  optional `planning.capture` dependency;
- deterministic direct-motion state seeded from the locked Scenario pose and
  initial joints, plus an authoritative control-session context for each
  `joint.position@1` submission;
- opt-in public planning capture with live joints, scene/link/articulation
  state, frames, geometry transforms, bounded resource reads, SHA-256
  verification, revalidation, and planning-authorized control submission;
- bounded progress, capture, and terminal events for public completion evidence;
- Host-owned background execution, bounded timeout, cancellation, and cleanup.

Direct joint Motions and direct navigation Motions can currently reach control.
Direct navigation resolves a world `x/y/yaw` goal onto the one manifest-declared
holonomic embedded-base group; it does not run obstacle-aware planning.
Successful segments advance Mission's commanded state, so this direct path does
not require collision geometry or `planning.capture`.
Unsupported Task content fails during `prepare`; it is never silently downgraded.

## Core interface gaps

The current FastSim public plugin surface does not provide:

- attachment/detachment mutation;
- plugin checkpoint/restore;
- planner discovery and a locked planner grant;
- a general Task/pose resource grant;
- object bindings for dynamic plugins.

Mission reports these as explicit admission failures. Pose, planned navigation,
planned trajectory, retry/rollback, and attachment execution remain unavailable
until the required public contracts exist or a public adapter can close the same
provenance and authority guarantees. No FastSim source patch is used.

## Install and verify

Use Python 3.11 or 3.12 and the current compatible FastSim contract:

```bash
python -m pip install /path/to/fastsim-0.1.0a19-py3-none-any.whl
python -m pip install .

# Include the native navigation backend when it is configured.
python -m pip install '.[navigation]'

fastsim plugins list examples/scenario.yaml \
  --registry examples/robot-index.yaml --offline --json
fastsim plugins diagnose examples/scenario.yaml \
  --registry examples/robot-index.yaml --offline --json
```

For source validation:

```bash
python -m pip install -e '.[dev]'
python -m pytest -q
python -m ruff check src tests
python -m mypy --config-file pyproject.toml src/fastsim_plugin_mission
python -m build
```

The metadata-only robot in `examples/` makes discovery and compilation
reproducible; it is not a backend-loadable physical asset.
