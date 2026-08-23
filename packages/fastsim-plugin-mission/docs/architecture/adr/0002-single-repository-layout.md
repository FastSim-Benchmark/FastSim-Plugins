# ADR 0002 — Single repository and top-level product boundary

- Status: Accepted
- Scope: repository root

## Context

Task execution and UniSolver were stored as sibling project repositories with
separate packaging and documentation roots. Their supported lifecycle is
nevertheless one ownership chain: one `TaskExecution` owns one solver session
and coordinates one downstream Simulator port.

## Decision

- Maintain one Git repository and one Python distribution from the repository root.
- Expose application-facing APIs through `task_execution` and solver extension
  APIs through `unisolver`.
- Treat `TaskExecution` as the product composition root. UniSolver is owned by
  Task execution rather than composed independently by application callers.
- Keep all human-facing documentation under the single root `docs/` tree, apart
  from the conventional root README and this root `AGENTS.md` instruction file.
- Keep exactly one `AGENTS.md`, at the repository root.

## Consequences

The Task and solver source packages, tests, examples, build metadata, and
contracts are versioned and verified together. Upstream application and
downstream simulator obligations are discoverable from one system interface.
