# Adding an official FastSim plugin

[English](adding-a-plugin.md) | [简体中文](adding-a-plugin.zh-CN.md)

This guide describes the repository contract for an official FastSim plugin.
It uses a control source as the example because that is the strictest common
case. Other plugin roles use the same package and factory structure, but should
request only the services they actually consume.

## 1. Choose repository ownership

Add an official, generally useful FastSim plugin under `packages/` in this
repository. Keep a project-specific or community plugin in its own repository
when it needs a separate release policy, dependencies, or maintainers. Both are
installed and discovered in exactly the same way.

Use one distribution and one import package per runtime plugin:

```text
packages/fastsim-plugin-example/
├── README.md
├── pyproject.toml
├── src/fastsim_plugin_example/
│   ├── __init__.py
│   ├── _contract.py
│   ├── factory.py
│   ├── plugin.py
│   └── catalog/
│       ├── __init__.py
│       ├── index.yaml
│       └── example.yaml
└── tests/
    └── test_example.py
```

The [minimal template](../templates/minimal-control-plugin) is a buildable
lifecycle shell. Copy it, rename every `example` identity consistently, then
add real behavior and tests.

## 2. Declare both installed entry points

Every runtime plugin must publish one component-index entry point and one
factory entry point. Helper libraries must publish neither.

```toml
[project]
name = "fastsim-plugin-example"
version = "0.1.0"
requires-python = ">=3.11,<3.13"
dependencies = [
  "fastsim==0.1.0a20",
  "fastsim-control-producer-kit==0.2.8",
]

[project.entry-points."fastsim.components"]
"fastsim.example" = "fastsim_plugin_example.catalog:component_index"

[project.entry-points."fastsim.plugins"]
"fastsim.example" = "fastsim_plugin_example.factory:plugin_factory"
```

The entry-point name (`fastsim.example`), Python value, distribution name, and
version are provenance. They must exactly match the component manifest and the
factory descriptor.

The official template exact-pins the currently validated Core and Producer Kit
pair so a copied skeleton is reproducible. Keep the two pins aligned with the
root compatibility matrix. A separately released plugin may declare tested,
bounded compatibility ranges instead, but must keep an upper bound below the
next breaking release line.

The catalog function returns a packaged path and performs no runtime import:

```python
from pathlib import Path


def component_index() -> Path:
    return Path(__file__).with_name("index.yaml")
```

## 3. Write a complete V2 manifest

This is the minimum complete contract for a control producer. It deliberately
does not choose a robot, articulation, group, joint order, or backend.

```yaml
schema: fastsim-component/2
id: plugin://fastsim/example
version: 0.1.0
kind: plugin
capabilities: [plugin.control_producer]
defaults: {}
semantics:
  plugin:
    role: control_producer
    runtime:
      api_version: fastsim-plugin-runtime/1
      distribution: fastsim-plugin-example
      distribution_version: 0.1.0
      entry_point: fastsim.example
      value: fastsim_plugin_example.factory:plugin_factory
    bindings:
      allowed_entity_kinds: [articulation, robot]
      implicit: scenario_aliases
      mode: dynamic
    control:
      target_discovery: bound_entities
    services:
      required: [control, control.targets]
      optional: []
    session:
      defaults:
        freshness: {max_observation_age_sim_s: 0.25}
        heartbeat: {timeout_s: 2.0}
        lease: {timeout_s: 5.0}
config_schema:
  type: object
  properties: {}
  additionalProperties: false
variants:
  "*": {}
```

Important rules:

1. Runtime plugins use `fastsim-component/2`; V1 plugin manifests are rejected.
2. `scenario_aliases` creates dynamic binding roles from eligible Scenario
   entity aliases. The same plugin therefore works with one robot, several
   robots, or non-robot articulations without a hard-coded `robot` role.
3. `bound_entities` makes controllable groups discoverable from the entities
   selected by the run configuration.
4. A `control_producer` must require both `control` and `control.targets`.
5. Declare `scenario_inputs` only when the implementation reads Scenario
   sections. Use `required`, `optional`, or `none` independently for `scene`,
   `behavior`, and `evaluation`, and request `scenario.read` as required when a
   required section is consumed.
6. Add private plugin options under `defaults` and validate them with
   `config_schema`. Do not duplicate core `use`, `bindings`, `access`, or
   `session` fields inside `config`.

Request only public services the implementation really uses. The current
catalog includes `control`, `control.targets`, `observations`, `scenario.read`,
`scene.query`, `scene.geometry`, `frame.query`, `planning.capture`,
`artifact.read`, `run.info`, and `event.publish`.

## 4. Lock the manifest in the component index

The index maps the stable component identity to exact releases and protects the
manifest bytes with SHA-256:

```yaml
schema: fastsim-registry-index/1
components:
  plugin://fastsim/example:
    stable: 0.1.0
    releases:
      0.1.0:
        manifest: example.yaml
        sha256: <lowercase-sha256>
```

After every manifest edit, recompute and replace the digest:

```bash
sha256sum packages/fastsim-plugin-example/src/fastsim_plugin_example/catalog/example.yaml
```

Never update the index digest without reviewing the manifest diff.

## 5. Implement the factory and lifecycle

Keep stable identity constants in one module:

```python
PLUGIN_ID = "plugin://fastsim/example"
PLUGIN_VERSION = "0.1.0"
PLUGIN_API_VERSION = "fastsim-plugin-runtime/1"
```

The factory is synchronous and side-effect free. FastSim creates one plugin
instance from the compiled, immutable `PluginBinding`:

```python
from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import ExamplePlugin


class ExamplePluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> ExamplePlugin:
        return ExamplePlugin(binding)


def plugin_factory() -> ExamplePluginFactory:
    return ExamplePluginFactory()
```

The runtime implementation follows four asynchronous lifecycle methods:

- `prepare(context)`: validate the context, acquire granted services, allocate
  resources, but do not begin uncontrolled work;
- `start()`: start workers, device input, inference, or production loops;
- `stop(reason)`: stop accepting new work and cancel/drain owned operations;
- `close()`: release resources and remain safe when cleanup is repeated.

Only use services in `context.services` that the compiled access grant contains.
Do not import a simulator backend or reach through a native handle. Keep
long-running model, planner, or device work outside the simulation thread and
submit public control commands at the runtime boundary.

## 6. Configure the plugin in a run

FastSim exposes five human-authored blocks. `use` is the only always-required
field.

```yaml
plugins:
  controller:
    use: plugin://fastsim/example
    bindings:
      primary: mobile_manipulator
    access:
      services: [control, control.targets]
      control:
        primary: [arm, gripper]
      observe: []
    session:
      heartbeat: {timeout_s: 2.0}
      lease: {timeout_s: 5.0}
    config: {}
```

The blocks have distinct owners:

- `use` selects the installed component release;
- `bindings` maps plugin-local roles to Scenario entity aliases;
- `access` narrows services, observations, and control groups;
- `session` overrides FastSim-owned heartbeat, freshness, and lease policy;
- `config` contains plugin-owned options validated by its manifest.

Prefer the simple form when no restriction is needed:

```yaml
plugins:
  controller:
    use: plugin://fastsim/example
```

Omitted `bindings` uses eligible Scenario aliases. Omitted `access` is
equivalent to `access: all` within the manifest contract and selected bindings.
Write explicit access only for deployment isolation or deliberate narrowing.
Never put a default robot or group in the manifest.

When several control-source plugins are enabled, the run must provide a complete
`control.precedence` ordering for arbitration.

## 7. Keep semantic responsibility in the plugin

FastSim does not understand `task`, `action`, `grasp`, `place`, or application
workflow semantics. A Rule-based plugin may interpret those concepts, a Model
plugin may decode network outputs, and a Teleop plugin may map hardware input.
Each implementation ultimately obtains observations or query data and emits
backend-neutral control commands through public FastSim services.

Do not add these domain concepts to FastSim core or to a generic manifest merely
to support one plugin.

## 8. Install and verify discovery

During development:

```bash
python -m pip install -e packages/fastsim-plugin-example
```

For a release candidate, build and install the wheel in a clean environment:

```bash
python -m build packages/fastsim-plugin-example
python -m pip install packages/fastsim-plugin-example/dist/fastsim_plugin_example-0.1.0-py3-none-any.whl
```

Verify both entry points from installed metadata, compile a run using the plugin
ID, create the factory from the selected execution plan, and run FastSim's
public plugin conformance. Tests must import the installed distribution, not a
source-tree `PYTHONPATH`, for the final package gate.

## 9. Test and submit

An official plugin pull request should include:

1. focused unit tests for configuration and behavior;
2. manifest/index digest verification;
3. exact two-entry-point metadata verification;
4. factory descriptor and lifecycle conformance;
5. repeated stop/close and failure cleanup tests;
6. wheel and sdist builds;
7. clean installed-distribution discovery and conformance;
8. backend or hardware evidence only for capabilities actually implemented;
9. README status that distinguishes implemented behavior from a lifecycle shell.

Run the common repository checks before opening the pull request:

```bash
python -m pytest
python -m ruff check .
python -m ruff format --check .
python -m build packages/fastsim-plugin-example
```

Update root package inventory and acceptance matrices when the new package is an
official release artifact. Do not claim Model, device, planner, backend, or
hardware support until its corresponding real integration gate has passed.
