# FastSim Mission

[English](README.md) | [简体中文](README.zh-CN.md)

FastSim Mission is an independently installable FastSim control-producer plugin.
It discovers an immutable Scenario through FastSim's public `scenario.read`
service, admits `scenario.behavior.task`, captures current planning state, and
submits bounded control through `PluginClient`.

The distribution identity is `fastsim-plugin-mission`; the component identity is
`plugin://fastsim/mission`. The wheel publishes exactly the two FastSim entry
point groups required by Core: `fastsim.components` and `fastsim.plugins`.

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
- `control`, `control.targets`, `planning.capture`, and `scenario.read` services;
- coherent planning capture followed by direct `joint.position@1` submission;
- Host-owned background execution, bounded timeout, cancellation, and cleanup.

Only direct joint Motions can currently reach control. Unsupported Task content
fails during `prepare`; it is never silently downgraded.

## Core interface gaps

The current FastSim public plugin surface does not provide:

- attachment/detachment mutation;
- plugin checkpoint/restore;
- planner discovery and a locked planner grant;
- a general Task/pose resource grant;
- object bindings for dynamic plugins.

Mission reports these as explicit admission failures. Pose, navigation, planned
trajectory, retry/rollback, and attachment execution remain unavailable until
the required public contracts exist or a public adapter can close the same
provenance and authority guarantees. No FastSim source patch is used.

## Install and verify

Use Python 3.11 or 3.12 and the exact current FastSim contract:

```bash
python -m pip install /path/to/fastsim-0.1.0a1-py3-none-any.whl
python -m pip install .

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
