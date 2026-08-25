# FastSim Plugins

[English](README.md) | [简体中文](README.zh-CN.md)

FastSim Plugins is the source workspace for official FastSim runtime plugins
and the small libraries shared by control-source implementations. Each package
under `packages/` is an independent Python distribution with its own version,
dependencies, build artifacts, and installed entry points. The repository root
is a development workspace, not an aggregate runtime package.

## Package inventory

| Distribution | Installed purpose | Current implementation status |
| --- | --- | --- |
| `fastsim-control-producer-kit` | Source-neutral lifecycle, generation fencing, heartbeat supervision, bounded execution ownership, and `ControlChunk` construction | Implemented helper library |
| `fastsim-control-source-conformance` | Public installed-distribution conformance helpers | Implemented test library |
| `fastsim-recording-format` | Backend-neutral, integrity-verifiable `.fsr` container and offline reader/writer | Implemented format library |
| `fastsim-plugin-mission` | Scenario `behavior.task` admission and ordered Mission execution | Direct joint execution implemented; unsupported Core capabilities fail closed |
| `fastsim-plugin-model` | Component catalog, runtime factory, and asynchronous lifecycle for a model control source | Lifecycle shell; no model loading or inference yet |
| `fastsim-plugin-teleop` | Component catalog, runtime factory, and asynchronous lifecycle for a teleoperation source | Lifecycle shell; no hardware driver or control loop yet |
| `fastsim-plugin-record` | Demand-activated ordered capture and asynchronous `.fsr` persistence | Package checkpoint implemented; Core terminal-cut integration and real-backend release gates remain |
| `fastsim-plugin-replay` | SDK-free offline reading and fresh-session command replay | Package checkpoint implemented; final lifecycle integration and three-backend DROID gates remain |
| `fastsim-plugin-server` | Asynchronous `fastsim-http/1` transport for direct application development and service deployment | Implemented lifecycle, control, operation, state, scene, frame, and RGB interface |

Mission, Model, Teleop, Record, and Replay each publish exactly two entry points:

- `fastsim.components` exposes a static component index without loading runtime
  code;
- `fastsim.plugins` exposes the runtime factory selected by a compiled Run.

FastSim discovers installed plugins from these entry points. No FastSim source
patch or central registration table is required.

## Compatibility

This repository revision is validated against the following contract:

| Item | Supported version |
| --- | --- |
| Python | `>=3.11,<3.13` |
| FastSim | `0.1.0a3` |
| Plugin runtime API | `fastsim-plugin-runtime/1` |
| Plugin component schema | `fastsim-component/2` |
| Official plugin/helper packages | `0.1.0`; Mission `0.1.2`; Server `0.4.0` |

The five control plugin/helper distributions pin `fastsim==0.1.0a3`. Mission, Model, and Teleop also pin
`fastsim-control-producer-kit==0.1.0`. Use a separate environment for another
FastSim contract rather than overriding these pins. The HTTP Server accepts compatible
`fastsim>=0.1.0a3,<0.2` application-facade revisions.

Record currently pins the same FastSim checkpoint and depends on
`fastsim-recording-format==0.1.0`. Replay's offline reader depends only on the
format package; managed replay additionally requires a compatible FastSim runtime at
execution time. Record and Replay are committed implementation checkpoints, not a
public release, until their terminal lifecycle and real-backend gates close.

## Install an official plugin

The packages are currently installed from source; this README does not assume a
package-index release. Create a Python 3.11 or 3.12 environment, install the
matching FastSim distribution, and then install only the plugin packages needed
by the application.

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install /path/to/fastsim-0.1.0a3-py3-none-any.whl

git clone https://github.com/FastSim-Benchmark/FastSim-Plugins.git
python -m pip install \
  ./FastSim-Plugins/packages/fastsim-control-producer-kit \
  ./FastSim-Plugins/packages/fastsim-plugin-mission
```

Install Teleop instead of, or alongside, Model when required:

```bash
python -m pip install \
  ./FastSim-Plugins/packages/fastsim-control-producer-kit \
  ./FastSim-Plugins/packages/fastsim-plugin-teleop
```

For staged Record/Replay development, install the format and only the runtime package
you need:

```bash
python -m pip install \
  ./FastSim-Plugins/packages/fastsim-recording-format \
  ./FastSim-Plugins/packages/fastsim-plugin-record \
  ./FastSim-Plugins/packages/fastsim-plugin-replay
```

Confirm that the expected FastSim is active:

```bash
fastsim --version
fastsim doctor --json
```

`fastsim --version` must report `fastsim 0.1.0a3`. `doctor` reports the active
package and Python installation; its `backend_integration` field is an
installation diagnostic, not proof that a simulator backend has passed a real
run.

## Compileable quick start

The repository includes a metadata-only robot component and a Run that selects
the installed Model lifecycle shell:

- [`examples/quickstart/run.yaml`](examples/quickstart/run.yaml)
- [`examples/quickstart/robot-index.yaml`](examples/quickstart/robot-index.yaml)
- [`examples/quickstart/source-project.yaml`](examples/quickstart/source-project.yaml), which disables installed-package discovery for a deterministic source-checkout smoke test

The complete Run is intentionally small:

```yaml
schema: fastsim/2
name: plugin-readme-quickstart
backend: pybullet

scenario:
  scene:
    robots:
      arm:
        use: robot://example/readme-arm

control:
  precedence: [policy]

plugins:
  policy:
    use: plugin://fastsim/model
    bindings:
      arm: arm
```

`policy` is the local plugin instance name. `plugin://fastsim/model` is the
stable component URI resolved from the installed component index. The explicit
binding maps the plugin-local role `arm` to the Scenario entity alias `arm`.
FastSim compiles that alias to the canonical entity ID `robots.arm` and derives
the granted control group from the robot manifest.

The quick-start robot contains only component metadata, so this example is a
configuration, discovery, and lifecycle-contract smoke test. It is not a
physical robot asset and must not be presented as a simulator run. A real Run
must reference backend-loadable robot and scene assets and have the matching
UniRoboSim provider installed.

## FastSim CLI workflow

FastSim `0.1.0a3` exposes four top-level commands:

```text
fastsim doctor
fastsim config ...
fastsim plugins ...
fastsim run ...
```

There is no `fastsim config compile` command. `config validate` invokes the
compiler and reports whether a Run resolves; `config expand` invokes the same
compiler and prints the canonical effective configuration.

### 1. Validate the Run

With Model installed, only the example robot registry needs to be supplied:

```bash
fastsim config validate examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --offline \
  --json
```

Successful JSON contains `ok: true`, the selected backend, the source path, and
the deterministic `plan_digest`. `--registry` is repeatable. `--offline`
forbids remote downloads, which is useful for reproducible checks.

When validating directly from a source checkout without installing Model, add
its component index explicitly:

```bash
fastsim config validate examples/quickstart/run.yaml \
  --project examples/quickstart/source-project.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --registry packages/fastsim-plugin-model/src/fastsim_plugin_model/catalog/index.yaml \
  --offline \
  --json
```

### 2. Inspect the compiled configuration

```bash
fastsim config expand examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --offline \
  --json
```

`expand` prints `fastsim-effective/2`: normalized runtime rates, canonical
Scenario entities, plugin component provenance, derived bindings, access,
session policy, and private configuration. Use it to review what FastSim will
execute rather than inferring behavior from the authoring YAML.

Other real configuration inspection commands include:

```bash
fastsim config explain examples/quickstart/run.yaml plugins.policy.bindings.arm \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim config diff before.yaml after.yaml --registry registry-index.yaml --offline --json
fastsim config materialize run.yaml --output materialized.yaml \
  --registry registry-index.yaml --offline --json
fastsim config convert run.yaml --to json --output run.json
```

`explain` reports the origin of one effective field, `diff` compares canonical
effective configurations, `materialize` writes authoring with an inline
Scenario, and `convert` converts portable YAML, JSON, or TOML authoring.

### 3. Inspect and diagnose selected plugins

```bash
fastsim plugins list examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json

fastsim plugins inspect examples/quickstart/run.yaml policy \
  --registry examples/quickstart/robot-index.yaml --offline --json

fastsim plugins diagnose examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
```

- `plugins list` prints locked metadata for every selected plugin without
  importing plugin runtime code.
- `plugins inspect` prints one compiled instance, including its component,
  bindings, access, session, role, and runtime provenance, without importing
  runtime code.
- `plugins diagnose` explicitly loads only the factories selected by the Run
  and verifies that installed distribution name, version, entry point, API, and
  factory descriptor match the compiled plan.

Use `diagnose` after installation to catch a missing wheel, a stale entry point,
or a provenance mismatch before opening a simulator.

### 4. Write and verify a content-addressed lock

```bash
fastsim config lock examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --output run.lock.yaml \
  --offline \
  --json

fastsim config verify-lock run.lock.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --offline \
  --json
```

`config lock` writes the exact execution plan, component provenance, resource
locations, `plan_digest`, and `lock_digest`. `verify-lock` checks the lock and
referenced resource integrity and returns `valid`, `problems`, and the number of
checked resources. Do not run a release job when `valid` is false.

### 5. Run a physical application

Use a real Run containing backend-loadable assets, an installed UniRoboSim
provider, and any required plugin distributions:

```bash
fastsim run path/to/physical-run.yaml \
  --lock path/to/physical-run.lock.yaml \
  --duration 10 \
  --timeout 30 \
  --offline \
  --json
```

The command compiles the authoring or verifies the supplied lock, loads only
selected plugin factories, constructs the application, starts the simulation,
and performs bounded shutdown. `--duration` is an optional wall-clock run
limit; without it the application runs until interrupted. `--timeout` is the
lifecycle-operation timeout in seconds. `--project` selects an explicit
`.fastsim/project.yaml`, and repeatable `--registry` adds component indexes.
`--backend` may override the backend only when compiling an unlocked Run; it
cannot override a locked backend.

The current Model plugin completes lifecycle operations but produces no model
commands. The current Teleop plugin completes lifecycle operations but reads no
device input. Selecting either shell therefore validates integration but will
not move a robot.

## Plugin configuration contract

A minimal plugin instance needs only `use` when its manifest defaults are
sufficient:

```yaml
plugins:
  policy:
    use: plugin://fastsim/model
```

FastSim exposes five authoring blocks for a plugin:

| Block | Owner and meaning |
| --- | --- |
| `use` | Selects an installed component URI and version |
| `bindings` | Maps plugin-local roles to Scenario entity aliases |
| `access` | Narrows granted services, observation channels, and control groups |
| `session` | Overrides FastSim-owned freshness, heartbeat, and lease policy |
| `config` | Contains plugin-owned options validated by its component manifest |

Current V2 control-source manifests use dynamic `scenario_aliases` bindings and
`bound_entities` control-target discovery. If `bindings` is omitted, eligible
robot and articulation aliases are selected dynamically. If `access` is
omitted, it is equivalent to `access: all` within the manifest contract and
selected bindings. Explicit access is intended for deployment isolation or
deliberate narrowing, not routine boilerplate.

When more than one effective control source is enabled, the Run must provide a
complete `control.precedence` ordering.

## Repository layout

```text
FastSim-Plugins/
├── packages/                     independently released official packages
├── templates/minimal-control-plugin/
│   └── ...                       buildable lifecycle-only template
├── examples/quickstart/          README configuration smoke test
├── docs/                         English and Chinese contribution guides
├── tests/                        repository contract and CLI documentation tests
└── acceptance/                   isolated build/install/conformance gates
```

Official, generally useful FastSim plugins are maintained under `packages/` in
this repository. Project-specific and community plugins may use independent
repositories. FastSim discovers both forms through the same installed entry
points.

## Developer setup

Install the package under development in editable mode against FastSim
`0.1.0a3`:

```bash
python -m pip install -e packages/fastsim-control-producer-kit
python -m pip install -e packages/fastsim-plugin-model
```

Run the repository checks:

```bash
python -m pytest
python -m ruff check .
python -m ruff format --check .
```

Build every official distribution independently:

```bash
python -m build packages/fastsim-control-producer-kit
python -m build packages/fastsim-control-source-conformance
python -m build packages/fastsim-recording-format
python -m build packages/fastsim-plugin-mission
python -m build packages/fastsim-plugin-model
python -m build packages/fastsim-plugin-record
python -m build packages/fastsim-plugin-replay
python -m build packages/fastsim-plugin-server
python -m build packages/fastsim-plugin-teleop
```

The release gate also installs each wheel in an isolated environment, checks
metadata and exact entry points, verifies selected-only discovery and factory
provenance, runs public lifecycle conformance, and verifies clean uninstall.

## Add an official plugin

Use the complete contribution guide and the buildable template:

- [Add a plugin — English](docs/adding-a-plugin.md)
- [添加插件 — 简体中文](docs/adding-a-plugin.zh-CN.md)
- [Minimal control-source template](templates/minimal-control-plugin)

The guide covers the package layout, both installed entry points, a complete
`fastsim-component/2` manifest, dynamic bindings, service requirements,
configuration schema, component-index SHA-256, factory and lifecycle code,
installation discovery, tests, and pull-request checks.

For an official plugin, the required path is:

1. copy and rename the template under `packages/fastsim-plugin-<name>`;
2. implement only against public FastSim services;
3. add the package to repository inventory and acceptance matrices;
4. test source behavior and failure cleanup;
5. build wheel and sdist;
6. test clean installed discovery, factory provenance, conformance, and
   uninstall;
7. add real backend or hardware evidence for every capability claimed;
8. submit a pull request with status and limitations stated precisely.

## Release checklist

- Package versions and FastSim pins are exact.
- Runtime distributions publish one `fastsim.components` and one
  `fastsim.plugins` entry point; helper packages publish neither.
- Manifest runtime provenance matches installed metadata and the factory
  descriptor.
- Manifest SHA-256 in `catalog/index.yaml` matches the manifest bytes.
- Configuration defaults do not select a robot, group, joint order, or backend.
- Source tests, lint, formatting, wheel, and sdist builds pass.
- Clean installed-distribution discovery and public conformance pass.
- Stop, close, exception, and uninstall cleanup are verified.
- README status distinguishes an implemented feature from a lifecycle shell.
- Claims requiring a simulator, device, model, or planner have corresponding
  real integration evidence.

## Responsibility boundary

FastSim validates configuration, locks execution plans, owns simulation and
plugin lifecycle, grants scoped services, arbitrates control producers, and
executes backend-neutral control chunks. It does not interpret domain concepts
such as `task`, `action`, `grasp`, or `place`.

A Rule-based plugin may interpret an action program, a Model plugin may decode
model output, and a Teleop plugin may map hardware input. Each implementation
must convert its private semantics into queries, observations, and control
commands through public FastSim services. Plugin code must not import a
simulator backend or reach through a native handle.

## Current limitations

- Model and Teleop are lifecycle shells, not complete control products.
- No package-index publication is claimed; installation instructions use the
  source repository.
- The quick-start robot is compile-time metadata, not a physical asset.
- FastSim `0.1.0a3` can report an inferred-binding provenance mismatch while
  verifying a lock for some V2 plugins whose bindings are entirely inferred by
  `scenario_aliases`. The checked quick start uses an explicit binding and its
  lock passes. The remaining inferred-binding case is a FastSim Core issue and
  is not patched in this repository.
- A simulator backend, hardware device, model runtime, planner, or physical
  asset is supported only when its separate real integration gate has passed.

## License

The repository currently uses `LicenseRef-Pending`. See [LICENSE](LICENSE)
before copying or redistributing the source.
