# FastSim Plugins

[English](README.md) | [简体中文](README.zh-CN.md)

FastSim Plugins is the source workspace for official FastSim runtime plugins and
the small, versioned interfaces used to extend them. Every directory under
`packages/` is an independent Python distribution. The repository root is a
development workspace; applications install only the distributions they need.

## Mission Action evaluation in generated task YAMLs

The Mission package provides a read-only Action evaluator alongside model control.
The model submits control through `plugins.model`; `plugins.mission_evaluation`
reads public simulation state and evaluates the authored `scenario.behavior.task`
Action graph. Scoring runs on the simulation side, so the model service does not
need scoring code and may run on another machine.

For the Core `0.1.0a45`, Mission `0.1.24` and Model Host `0.2.11` configuration
contract, copy the task Run YAML and retain its scene and full
`mission-blueprint/3` graph. Remove any production task-executing `plugins.mission`,
configure the actual model Adapter, Transport, observations and control targets,
and set `control.precedence: [model]`.

Add `scenario.evaluation: {schema: mission-evaluation/2, metrics: {}}` and
`plugins.mission_evaluation` with `use: plugin://fastsim/mission-evaluation@0.1.24`,
`config.blueprint.control_enabled: false`, and
`config.action_evaluation: {poll_s: 0.02}`. Use a persistent absolute
`config.blueprint.artifact_directory` admitted by the project's trusted roots.
Preserve existing metrics. Empty metrics still allow Action scoring.
Merge these fields into the existing mappings without duplicate top-level keys.

For physics aligned sequential inference, enable `plugins.model.config.scheduling.pause_simulation_during_inference: true` with Core `0.1.0a45` and Model Host `0.2.11`. See the [freeze configuration and timing contract](packages/fastsim-plugin-model/README.md#freeze-physics-during-sequential-inference).

Follow the [complete integration tutorial](README.zh-CN.md#模型动作评测接入教程)
for prerequisites, model connection fields, a YAML merge example, configuration
validation, simulation startup, report interpretation, offline recalculation and
troubleshooting. See the [Action evaluation contract](packages/fastsim-plugin-mission/docs/action-evaluation.zh-CN.md)
for scoring rules and observable-state limits.

A scene without an authored Action graph cannot provide per-action scoring.
Replaying an existing `episode.fsr` does not measure a new model. Keep the defined
test initial states and disable `physical_grasp_assist` for model evaluation.
Check node status, score, evidence and coverage before using the formal total;
interrupted or unobserved actions may leave it null/UNKNOWN. Video, controller
completion and successful simulator shutdown are not physical success evidence.

## Design boundary

FastSim owns configuration compilation, execution-plan locks, simulator and plugin
lifecycle, observation access, control authority, arbitration, and backend-neutral
command execution. A control-source plugin may interpret private model, device, or
task semantics, but it cannot bypass FastSim control:

```text
Model service / Teleop device / Rule-based planner
                         |
                         v
             authority-free ControlIntentBatch
                         |
                         v
        Host + FastSim Control Producer Kit 0.2.8
                         |
                         v
              canonical FastSim ControlChunk
                         |
                         v
       ControlChunkExecutor -> UniRoboSim backend
```

Model adapters, model transports, device drivers, and teleoperation mappings are
installed separately. They never receive a FastSim control session, generation
token, simulator-native handle, or `ControlChunk` constructor. Only the selected
Host can lower validated intents and submit them through its scoped FastSim session.

## Package inventory

| Distribution | Version | Purpose |
| --- | ---: | --- |
| `fastsim-control-producer-kit` | `0.2.8` | Lifecycle, generation fences, heartbeat, bounded ownership, `ControlChunk` construction, and receding-horizon replacement |
| `fastsim-control-source-spi` | `0.1.0` | Dependency-light observation, intent, and inference envelope contracts |
| `fastsim-model-adapter-spi` | `0.1.0` | Semantic adapter contract: observation/request encoding and response/intent decoding |
| `fastsim-model-transport-spi` | `0.1.0` | Local or remote model-transport contract |
| `fastsim-model-reference-remote` | `0.1.9` | Deterministic reference Adapter, TCP Transport, configuration preset, and independent fake remote-model service |
| `fastsim-plugin-model` | `0.2.11` | Model Host with sequential and receding-horizon scheduling |
| `fastsim-teleop-driver-spi` | `0.1.0` | Immutable device-frame and Driver contracts |
| `fastsim-teleop-mapping-spi` | `0.1.0` | Device-frame to control-intent Mapping contract |
| `fastsim-teleop-virtual-reference` | `0.1.8` | Installable virtual Driver, Mapping, and deterministic safety-sequence preset |
| `fastsim-teleop-capture-glove` | `0.1.0` | Read-only POSIX serial glove Driver and explicit 28-to-29 joint Mapping; hardware calibration required |
| `fastsim-plugin-teleop` | `0.2.8` | Teleop Host with deadman, watchdog, disconnect, reconnect, neutral, and sequence-rollback safety gates |
| `fastsim-control-source-conformance` | `0.1.8` | Installed-distribution conformance helpers for the current Core contract |
| `fastsim-plugin-mission` | `0.1.24` | Ordered Mission execution, profiled navigation/arm motion, attachment tails, and Core-declared visual-only particle fills |
| `fastsim-recording-format` | `0.3.3` | Structural integrity, typed media reads, and checkpoint branch projection for backend-neutral `.fsr` containers |
| `fastsim-plugin-record` | `0.3.13` | Ordered numeric, camera, fluid, lifecycle, and checkpoint-event capture with asynchronous `.fsr` persistence |
| `fastsim-plugin-replay` | `0.2.17` | SDK-free data access and continuous terminal-branch replay after checkpoint retries |
| `fastsim-plugin-server` | `0.8.4` | Asynchronous HTTP, WebSocket, optional WebRTC, public kinematics, deformable state, and visualization interface |
| `fastsim-plugin-interactive-debug` | `0.1.3` | Demand-activated watches, breakpoints, entity inspection, lifecycle control, and scene-camera screenshots |
| `fastsim-plugin-visualizer` | `0.1.0` | Simulator-native overlays, planning-geometry inspection, live metrics, and task-event visualization |
| `fastsim-plugin-mcp` | `0.2.3` | Optional MCP stdio gateway with setup, configuration launch, debug bundles, IK, visualization, screenshots, and control |
| `fastsim-plugin-tui` | `0.1.2` | Independent responsive terminal workstation for Server lifecycle, scene, camera, control, plugins, logs, operations, and metrics |
| `fastsim-kinematics-solver-spi` | `0.1.0` | Backend-neutral FK/IK provider contracts, cancellation, failure semantics, and capability discovery |
| `fastsim-kinematics-solver-portable` | `0.1.0` | Deterministic URDF serial-chain FK and local damped-least-squares IK |

Runtime plugin packages publish `fastsim.components` for static discovery and
`fastsim.plugins` for the selected runtime factory. Adapter, transport, Driver, and
Mapping packages publish their own SPI entry-point groups. No FastSim source patch
or central registration table is required.

## Compatibility

| Release train | Python | FastSim Core | Producer Kit |
| --- | --- | --- | --- |
| Model Host `0.2.9` and Teleop Host `0.2.8` | `>=3.11,<3.13` | `>=0.1.0a15,<0.2` | `>=0.2.7,<0.3` |
| Record `0.3.11` and managed Replay `0.2.17` | `>=3.11,<3.13` | Record `>=0.1.0a23`; Replay `>=0.1.0a21` | not required |
| Mission `0.1.17` | `>=3.11,<3.13` | `>=0.1.0a27,<0.2` | `>=0.2.8,<0.3` |
| Installed conformance `0.1.8` | `>=3.11,<3.13` | `>=0.1.0a15,<0.2` | not required |
| Server `0.8.4` | `>=3.11,<3.13` | `>=0.1.0a19,<0.2` | optional `kinematics` extra |
| Interactive Debug `0.1.3` | `>=3.11,<3.13` | `>=0.1.0a15,<0.2` | not required |
| Visualizer `0.1.0` | `>=3.11,<3.13` | `>=0.1.0a19,<0.2` | not required |
| MCP Gateway `0.2.3` | `>=3.11,<3.13` | Server `>=0.8.3,<0.9` with optional kinematics extras | not required |
| TUI Workstation `0.1.2` | `>=3.11,<3.13` | Server `0.8.x` public HTTP/WebSocket contract | not required |
| Kinematics SPI / Portable `0.1.0` | `>=3.11,<3.13` | not required | not required |

Compatibility ranges stay below the next breaking minor line. Most release trains remain validated
with FastSim Core `0.1.0a20`; Record/Replay require at least `0.1.0a21`, while Mission requires at least `0.1.0a27`. Mission uses its public planning-geometry batch,
sealed planning-submission, and `scene.command` grant contracts. MCP and TUI are lightweight Server clients; the kinematics packages
do not import FastSim Core or a simulator SDK. Record uses Core-owned capture ordering
and terminal fences for deterministic camera and numeric streams.

## Install Model or Teleop

For the physical capture glove protocol and calibrated live-display setup, see
[Capture Glove Teleop](packages/fastsim-teleop-capture-glove/README.md). Its serial
and control path are tested with PTYs, the public Core executor and a native
Isaac Lab smoke test; physical calibration and live performance still require
device acceptance.

The repository is installed from source; no package-index publication is implied.
Start with a Python 3.11 or 3.12 environment and the matching Core wheel:

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install /path/to/fastsim-0.1.0a20-py3-none-any.whl

git clone https://github.com/FastSim-Benchmark/FastSim-Plugins.git
cd FastSim-Plugins
```

Install the Model Host and deterministic remote reference:

```bash
python -m pip install \
  ./packages/fastsim-control-source-spi \
  ./packages/fastsim-model-transport-spi \
  ./packages/fastsim-model-adapter-spi \
  ./packages/fastsim-control-producer-kit \
  ./packages/fastsim-model-reference-remote \
  ./packages/fastsim-plugin-model
```

Install the Teleop Host and virtual reference input:

```bash
python -m pip install \
  ./packages/fastsim-control-source-spi \
  ./packages/fastsim-teleop-driver-spi \
  ./packages/fastsim-teleop-mapping-spi \
  ./packages/fastsim-control-producer-kit \
  ./packages/fastsim-teleop-virtual-reference \
  ./packages/fastsim-plugin-teleop
```

Install Interactive Debug with the current Core release train:

```bash
python -m pip install ./packages/fastsim-plugin-interactive-debug
```

The managed plugin is disabled by default and adds no per-tick hook. Its application-owned
`InteractiveDebugSession` provides pause, resume, single-step, guarded reset/stop,
conditional breakpoints, entity inspection, and configured scene-camera RGB capture.

Install and register the MCP gateway in its own lightweight environment:

```bash
./packages/fastsim-plugin-mcp/install.sh
```

The installer uses a standalone system Python 3.11/3.12 when available; otherwise,
Conda creates a dedicated MCP environment. It never reuses the Isaac environment and
registers Codex when available. Start FastSim normally with `fastsim-server run.yaml`;
use `fastsim-mcp doctor` only when connection diagnostics are needed.

Install the independent terminal workstation in any lightweight Python 3.11 or
3.12 environment that can reach FastSim Server:

```bash
python -m pip install ./packages/fastsim-plugin-tui
fastsim-tui --url http://127.0.0.1:8000 --connect
```

The TUI is a separate Server client and does not import FastSim Core or a simulator
SDK. Leaving it stopped adds no callback, polling, serialization, or per-tick work to
the simulation.

Confirm the active installation before compiling a Run:

```bash
fastsim --version
fastsim doctor --json
```

Choose a Core version satisfying the selected plugins' compatibility ranges and
required public contracts. The Action evaluation tutorial above uses Core `0.1.0a45`.
`doctor` is an installation diagnostic; it is not evidence that a simulator,
physical device, or real learned model has passed an integration gate.

Install the portable kinematics provider when an application needs simulator-independent
URDF FK or local IK:

```bash
python -m pip install \
  ./packages/fastsim-kinematics-solver-spi \
  ./packages/fastsim-kinematics-solver-portable
```

The portable provider is a deterministic local damped-least-squares solver. It does not
perform collision checking or global multi-start search; unsupported requests are returned
explicitly instead of silently running a weaker solve.

## Quick start with a preset

The recommended authoring form selects an installable preset. The preset supplies
the reference Adapter/Transport, observation selection, joint mapping, scheduling,
and lockable defaults. The user supplies only values that are application-specific:

```yaml
schema: fastsim/2
name: plugin-readme-quickstart
backend: pybullet

scenario:
  scene:
    robots:
      robot:
        use: robot://example/readme-arm

control:
  precedence: [policy]

plugins:
  policy:
    use: plugin://fastsim/model
    config:
      preset: model-preset://fastsim/reference-droid
      params:
        endpoint: tcp://127.0.0.1:9000
```

The maintained files are:

- [`examples/quickstart/run.yaml`](examples/quickstart/run.yaml)
- [`examples/quickstart/robot-index.yaml`](examples/quickstart/robot-index.yaml)
- [`examples/quickstart/source-project.yaml`](examples/quickstart/source-project.yaml)

The example robot is metadata-only. This is a configuration, discovery, and lock
smoke test, not a physical simulation asset. A real Run also needs backend-loadable
assets and the matching UniRoboSim provider.

Start the deterministic fake remote-model service in a separate process before a
Model reference run:

```bash
fastsim-reference-model-service --host 127.0.0.1 --port 9000
```

The service receives inference envelopes and returns deterministic 40-frame
responses. It does not import FastSim Core and cannot submit control. The Host
requests the successor after exactly 20 applied frames and asks Core to replace the
active horizon. This fixture validates the integration contract; it is not a real
learned model.

The corresponding minimal Teleop configuration is:

```yaml
plugins:
  operator:
    use: plugin://fastsim/teleop
    config:
      preset: teleop-preset://fastsim/reference-droid
```

That preset installs a deterministic fake device sequence for safety and DROID
control-path verification. It is not evidence for a physical teleoperation device.

Advanced users may expand or materialize a preset and replace its Adapter,
Transport, Driver, or Mapping with another installed implementation. FastSim locks
the exact selected implementation and its validated private `config`.

## FastSim CLI workflow

FastSim Core `0.1.0a20` exposes four top-level command groups:

```text
fastsim doctor
fastsim config ...
fastsim plugins ...
fastsim run ...
```

There is no `fastsim config compile` command. `config validate` compiles and checks a
Run; `config expand` prints the canonical effective configuration.

### Validate and inspect configuration

With Model and its reference distribution installed:

```bash
fastsim config validate examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json

fastsim config expand examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
```

For a deterministic source-checkout check, disable installed discovery and provide
all three indexes explicitly:

```bash
fastsim config validate examples/quickstart/run.yaml \
  --project examples/quickstart/source-project.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --registry packages/fastsim-plugin-model/src/fastsim_plugin_model/catalog/index.yaml \
  --registry packages/fastsim-model-reference-remote/src/fastsim_model_reference_remote/catalog/index.yaml \
  --offline --json
```

Additional inspection and conversion commands are available:

```bash
fastsim config explain examples/quickstart/run.yaml plugins.policy.config.scheduling \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim config diff before.yaml after.yaml --registry registry-index.yaml --offline --json
fastsim config materialize examples/quickstart/run.yaml --output materialized.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim config convert examples/quickstart/run.yaml --to json --output run.json
```

`materialize` replaces preset shorthand with editable `use` and `config` blocks. It
does not discard component identity; compilation still resolves and locks the chosen
implementations.

### Inspect installed plugin selection

```bash
fastsim plugins list examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim plugins inspect examples/quickstart/run.yaml policy \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim plugins diagnose examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
```

`list` and `inspect` read compiled metadata without importing unselected runtime
code. `diagnose` loads only the selected factories and verifies distribution,
version, entry-point, API, manifest, and capability provenance.

### Create and verify a lock

```bash
fastsim config lock examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --output run.lock.yaml --offline --json
fastsim config verify-lock run.lock.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
```

Nested Adapter/Transport and Driver/Mapping selections are recorded with these
fields:

```yaml
schema: fastsim-config-component-lock/1
identity: model-adapter://fastsim/reference-joint
version: 0.1.8
variant: "*"
manifest_sha256: <64 lowercase hexadecimal characters>
api_version: fastsim-model-adapter/1
capability_digest: sha256:<64 lowercase hexadecimal characters>
distribution: fastsim-model-reference-remote
distribution_version: 0.1.8
entry_point_group: fastsim.model_adapters
entry_point_name: model-adapter://fastsim/reference-joint
entry_point_value: fastsim_model_reference_remote.adapter:adapter_factory
config:
  binding_role: robot
  resource_group: arm
  controller_id: joint.passthrough@1
  command_space_id: joint.position@1
  horizon_frames: 40
  frame_dt_s: 0.016666666666666666
  joint_indices: [0, 1, 2, 3, 4, 5, 6]
```

The lock is generated output. Authors should use a preset or editable `use` form;
they should not hand-copy digests or installed provenance.

### Run a physical application

```bash
fastsim run path/to/physical-run.yaml \
  --lock path/to/physical-run.lock.yaml \
  --duration 10 --timeout 30 --offline --json
```

`fastsim run` verifies the supplied lock, loads only selected factories, constructs
the application, starts simulation, and performs bounded shutdown. A backend may be
overridden only while compiling an unlocked Run.

## Plugin configuration contract

The normal plugin instance has five authoring blocks:

| Block | Meaning |
| --- | --- |
| `use` | Selects the Host component |
| `bindings` | Maps plugin-local roles to Scenario entity aliases |
| `access` | Optionally narrows services, observation channels, and control groups |
| `session` | Optionally overrides FastSim-owned freshness, heartbeat, and lease policy |
| `config` | Contains plugin-owned options or a configuration preset |

When `bindings` is omitted, the Model and Teleop manifests discover eligible robot
and articulation aliases. When `access` is omitted, FastSim grants `access: all`
within the manifest contract and the selected bindings. Explicit restrictions are
for deployment isolation, not routine boilerplate. Multiple active control sources
must have a complete `control.precedence` ordering.

## Repository layout and development

```text
FastSim-Plugins/
├── packages/                     independently released official packages
├── templates/minimal-control-plugin/
├── examples/quickstart/          preset-based compile and lock example
├── docs/                         English and Chinese contribution guides
├── tests/                        repository contract tests
├── tools/test_non_mission.py     isolated non-Mission package test runner
└── acceptance/                   isolated build/install/conformance gates
```

Install packages in editable mode against the matching Core release train:

```bash
python -m pip install -e packages/fastsim-control-producer-kit
python -m pip install -e packages/fastsim-plugin-model
python -m pip install -e packages/fastsim-plugin-teleop
python tools/test_non_mission.py
python -m ruff check .
python -m ruff format --check .
```

`python tools/test_non_mission.py` discovers every package except the externally
owned Mission package and runs each suite in a separate subprocess from that
package's directory. This preserves the package's own `pyproject.toml`, prevents
same-named fixtures from colliding, shows missing dependencies as ordinary failing
packages, and prints one final summary. It never installs dependencies or accesses
the network; prepare the active environment first.

Useful focused forms are:

```bash
python tools/test_non_mission.py --list
python tools/test_non_mission.py --package fastsim-plugin-server
python tools/test_non_mission.py --package 'fastsim-plugin-*' -- -k camera
```

Root `python -m pytest` now means only the repository-level contract suite in
`tests/`; it is not an aggregate package test command. The root contracts require
the matching FastSim Core development environment and may cover repository metadata
for externally owned packages. Use the isolated runner for the supported
non-Mission all-package gate.

Build each distribution independently with `python -m build packages/<name>`. The
release gate must also resolve dependencies without `--no-deps`, install wheels into
a clean environment, run `pip check`, verify exact entry points and source isolation,
and exercise failure cleanup.

To add an official plugin, use:

- [Add a plugin — English](docs/adding-a-plugin.md)
- [添加插件 — 简体中文](docs/adding-a-plugin.zh-CN.md)
- [Minimal control-source template](templates/minimal-control-plugin)

The checked-in template is aligned with the validated release workspace and
pins FastSim Core `0.1.0a20` together with Control Producer Kit `0.2.8`.

Project-specific and community plugins may live in independent repositories. They
use the same installed discovery and runtime contracts as official packages.

## Verification scope and limitations

- The deterministic reference Model runs as a separate TCP process and verifies the
  Model Host contract; it is not a learned model.
- The virtual Teleop Driver/Mapping verifies input, mapping, safety, and canonical
  control flow; no physical teleoperation hardware is claimed as verified.
- Model and Teleop source-state DROID gates use the canonical FastSim control path.
  A release claim still depends on the corresponding resolver-installed Wheel and
  backend evidence recorded by the release process.
- Record `0.3.11`, Replay `0.2.17`, and Recording Format `0.3.3` pass their complete CPU suites. Checkpoint retry branch extraction is validated with Core `0.1.0a34`; visible Isaac fluid replay remains a separate acceptance gate.
- Interactive Debug `0.1.3` is validated with Core `0.1.0a20`; its real visible Isaac
  acceptance used a configured 1280x720 scene camera rather than desktop capture.
- Model/Teleop `0.2.8` and conformance `0.1.8` are validated with Core `0.1.0a20`.
- Mission `0.1.17` requires Core `>=0.1.0a27,<0.2` and Producer Kit `>=0.2.8,<0.3`; particle fills reference Core-owned emitters under `scenario.scene.fluids`.
- Portable IK `0.1.0` is collision-free local DLS, not a production global or collision-aware planner.
- The quick-start robot is compile-time metadata, not a physical asset.
- Support for a simulator, model runtime, physical device, planner, or asset is
  claimed only after its separate integration gate passes.

## License

The repository currently uses `LicenseRef-Pending`. See [LICENSE](LICENSE) before
copying or redistributing the source.
