# Changelog

## 0.2.3 - 2026-08-29

- Add tools to publish portable visualization primitives and metrics/events, read
  bounded visualization snapshots, and clear selected layers.
- Exercise the complete Agent workflow through real MCP stdio, Server HTTP, and an
  active Isaac Lab Run, including pause, layout edit, step, resume, screenshot, and
  overlay cleanup.

## 0.2.2 - 2026-08-28

- Add `fastsim_deformable_state` for bounded whole-body bounds, centroid,
  velocity statistics, and optional deterministic node samples.
- Read the new Server 0.8.2 deformable binary contract only on explicit tool calls.

## 0.2.1 - 2026-08-28

- Add `fastsim_solve_ik`, a beginner-first read-only compute tool that calls
  FastSim Server's selected kinematics service and never moves the robot.
- Install the bounded FastSim, Server, SPI, and Portable Provider train through
  the optional Server integration.

## 0.2.0 - 2026-08-28

- Add beginner-first tools for existing-entity pose updates and drag
  begin/update/end/cancel over FastSim Server `0.8`.
- Keep simulation `generation` and `command_id` optional, automatically fence
  the current Server slot, and preserve Core settlement fields and HTTP error
  details for agents.
- Require FastSim Core `>=0.1.0a17,<0.2` and FastSim Server `>=0.8.0,<0.9` for
  the optional integrated installation.

## 0.1.4 - 2026-08-28

- Let the optional Server integration resolve FastSim Core
  `>=0.1.0a15,<0.2` and FastSim Server `>=0.7.6,<0.8`.
- Keep the MCP tool protocol and lazy standalone installation unchanged.
