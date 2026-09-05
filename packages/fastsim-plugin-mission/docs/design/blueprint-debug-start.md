# Blueprint first-node debugging configuration increment

[English](blueprint-debug-start.md) | [简体中文](blueprint-debug-start.zh-CN.md)

Status: proposed public configuration, awaiting authorization. No configuration
schema or execution implementation has been changed. Checkpoint remains deferred.

## Current problem and existing interfaces

Mission calls `BlueprintRuntime.run()` immediately after publishing
`mission.blueprint.control`. A short Blueprint can finish before the browser
receives the event and connects, so current pause and breakpoint commands cannot
guarantee access before the first node. The existing command protocol can pause a
ready dispatcher; the missing piece is an authored initial-pause Run setting.

Post-run viewing can use a browser file picker for the existing `execution.json`,
without adding an HTTP endpoint. This read-only frontend uses the existing
`mission-execution/1` artifact, verifies original bytes and value digests against
an optional publication event, and does not expose controls for historical state.
Its independent file limit is 128 MiB, with explicit rejection above the limit;
the runtime's 64 MiB values budget is not a total artifact limit. This frontend
work can continue within the existing editor authorization without changing a
public runtime protocol or configuration.

## Minimum public configuration

```yaml
plugins:
  mission:
    config:
      blueprint:
        control_enabled: true
        start_paused: true
```

Add `plugins.mission.config.blueprint.start_paused` as a strict boolean defaulting
to `false`. Admission rejects `true` when `control_enabled` is `false`. Existing
configurations continue starting automatically; `mission-blueprint/1` is unchanged.

When enabled, close the dispatch gate through the existing `pause_dispatch`
command before publishing the control event, then enter the existing runtime.
After connecting, the browser can inspect the first ready invocation, set
breakpoints, step or resume. The internal initial pause uses its own command
identity with actual receipts and events; it does not impersonate browser input
or add a control protocol method.

Only Mission node dispatch pauses; the physical simulation keeps advancing.
Existing Blueprint `limits.timeout_s` and node timeouts still include waiting.
This is neither an indefinite wait nor a paused wall-clock budget. Authors must
declare a sufficient finite debugging budget. Excluding debug pauses from that
budget would require a separate time-semantics design, not an implicit change
inside this boolean option.

## Scope, verification and authorization

Changes are confined to Mission in FastSim-Plugins: configuration admission,
plugin manifest, initial execution wiring, documentation and tests. No dependency,
FastSim Core, UniRoboSim or backend change is needed. This does not create or start
a new Run and does not involve checkpoint work.

Verification covers default behavior, strict types and incompatible settings,
closing the gate before publication, zero node execution before connection,
first-node step/resume, cancellation and bounded timeout. Integration continues
through existing public services without modifying protected implementations.

The workspace collaboration protocol requires impact disclosure and user consent
before adding or changing public contracts. This report requests authorization
only for the `start_paused` configuration and wiring above; the report itself
does not authorize implementation.
