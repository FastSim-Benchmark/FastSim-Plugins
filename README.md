# FastSim Plugins

[English](README.md) | [简体中文](README.zh-CN.md)

`FastSim-plugins` is the development workspace for official FastSim plugins and
the small SDK packages shared by control-source plugins. Each package is built,
installed, versioned, and discovered independently; the repository root is not
an aggregate Python distribution.

## Repository contents

| Package | Purpose | Status |
| --- | --- | --- |
| `fastsim-control-producer-kit` | Source-neutral helpers for lifecycle, generation fencing, heartbeats, bounded ownership, and `ControlChunk` construction | Usable helper library |
| `fastsim-control-source-conformance` | Installed-distribution conformance helpers | Usable test library |
| `fastsim-plugin-model` | Factory and asynchronous lifecycle boundary for a model control source | Lifecycle shell only |
| `fastsim-plugin-teleop` | Factory and asynchronous lifecycle boundary for a teleoperation source | Lifecycle shell only |

The Model package does not yet load or run a model. The Teleop package does not
yet implement a hardware driver or control loop. Their manifests and lifecycle
contracts are valid against FastSim `0.1.0a1`, but the application behavior is a
future implementation.

## Install for development

Use Python 3.11 or 3.12 and install a matching FastSim `0.1.0a1` distribution.
Install only the packages needed by the plugin under development:

```bash
python -m pip install -e packages/fastsim-control-producer-kit
python -m pip install -e packages/fastsim-plugin-model
```

FastSim discovers installed plugins through two entry-point groups:

- `fastsim.components` exposes the static component index;
- `fastsim.plugins` exposes the runtime factory.

Installing a package is therefore enough to make its component available to
FastSim. There is no central source-code registration step.

## Use a plugin

A minimal control-source instance requires only `use`:

```yaml
plugins:
  policy:
    use: plugin://fastsim/model
```

For current V2 control-source manifests, omitted `bindings` selects eligible
robot and articulation aliases from the Scenario, and omitted `access` grants
the manifest-declared default (`all`) within those bindings. Explicit
`bindings`, `access`, `session`, and `config` remain available when a run needs
narrower control or custom policy.

## Add an official plugin

Start with the [plugin contribution guide](docs/adding-a-plugin.md). It covers
the package layout, both entry points, a complete `fastsim-component/2`
manifest, index SHA-256 maintenance, factory and lifecycle implementation,
configuration, discovery, tests, and pull-request checks.

- [Add a plugin — English](docs/adding-a-plugin.md)
- [添加插件 — 简体中文](docs/adding-a-plugin.zh-CN.md)
- [Copyable minimal control-source template](templates/minimal-control-plugin)

Official FastSim plugins belong under `packages/` in this repository. Community
and application-specific plugins may live in independent repositories; FastSim
discovers them through the same installed entry points.

## Validate

Run the source checks from the repository root:

```bash
python -m pytest
python -m ruff check .
python -m ruff format --check .
```

Build every released package independently:

```bash
python -m build packages/fastsim-control-producer-kit
python -m build packages/fastsim-plugin-model
python -m build packages/fastsim-plugin-teleop
python -m build packages/fastsim-control-source-conformance
```

The release gate additionally installs the wheels into isolated environments,
checks entry-point discovery and provenance, runs public lifecycle conformance,
and verifies uninstall cleanliness.

### Known FastSim Core limitation

FastSim `0.1.0a1` currently rejects lock verification for a valid V2 plugin
whose bindings were inferred by `scenario_aliases`, reporting an inferred-binding
provenance mismatch. Fresh compilation, installed discovery, factory loading,
and lifecycle conformance pass. Lock-file verification for this dynamic-binding
case remains a FastSim Core issue and is not patched in this repository.

## Scope boundary

FastSim validates configuration, owns simulation lifecycle, grants services,
and executes backend-neutral control chunks. It does not interpret domain
concepts such as `task`, `action`, `grasp`, or `place`. A plugin or another
application layer owns those meanings and converts them into observations,
queries, and control commands through public FastSim services.

## License

The repository currently uses `LicenseRef-Pending`. See [LICENSE](LICENSE)
before copying or redistributing the source.
