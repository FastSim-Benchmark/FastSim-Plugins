# Changelog

[English](CHANGELOG.md) | [简体中文](CHANGELOG.zh-CN.md)

## 0.8.4 - 2026-09-02

- Added per-Run `planning_reads` selection to dynamic launch requests. Omitted values inherit the Server default, while ordinary launches remain lightweight by default.
- Report the active Run's effective planning-read mode through capabilities and enforce planning endpoints against that exact mode.

## 0.8.3 - 2026-08-29

- Expose FastSim `0.1.0a19` visualization publication, snapshot, layer visibility,
  and clear operations through the existing authenticated HTTP boundary.
- Report visualization support truthfully in capabilities and preserve structured
  FastSim errors for browser and MCP clients.

## 0.8.2 - 2026-08-28

- Expose on-demand deformable node position and velocity snapshots as a bounded
  little-endian float64 binary endpoint.
- Declare deformable read support truthfully and keep the read path dormant
  until explicitly requested.

## 0.8.1 - 2026-08-28

- Expose Core's selected `kinematics.solve@1` provider through descriptor and
  beginner-first IK endpoints without executing the returned joint solution.
- Preserve current-state capture, generation fencing, bounded errors, and exact
  solver evidence from the public FastSim Application service.
- Add a pay-for-play `kinematics` installation extra and require FastSim
  `>=0.1.0a18,<0.2`.

## 0.8.0 - 2026-08-28

- Add direct HTTP access to Core's existing-entity `set_pose` and drag
  begin/update/end/cancel scene commands.
- Preserve Core command IDs, generation fences, drag IDs, idempotent
  settlements, rejection results, and structured boundary errors without a
  Server-side simulation or idempotency implementation.
- Declare pose and drag write capabilities separately and require FastSim Core
  `>=0.1.0a17,<0.2`.

## 0.7.7 - 2026-08-28

- Replace the exact Core alpha pin with the bounded compatible range
  `fastsim>=0.1.0a15,<0.2`.
- Keep `fastsim-http/1`, runtime behavior, and the next Core minor line as an
  explicit compatibility review boundary.

## 0.7.6 - 2026-08-28

- Preserve integer log cursors with an explicit internal entry type instead of
  repeatedly coercing untyped values while serving log pages.
- Verify strict typing and the real multi-camera WebRTC negotiation path with
  the complete `webrtc` dependency extra installed.
- Keep WebRTC imports demand-driven and retain the explicit snapshot/auto
  compatibility behavior.

## 0.7.5 - 2026-08-27

- Advance the exact FastSim Core dependency from `fastsim==0.1.0a14` to
  `fastsim==0.1.0a15` without changing Server runtime behavior.

## 0.7.4 - 2026-08-27

- Advance the exact FastSim Core dependency from `fastsim==0.1.0a13` to
  `fastsim==0.1.0a14` without changing Server runtime behavior.

## 0.7.3 - 2026-08-27

- Add repeatable `--trusted-host HOST` values so a wildcard bind can securely
  accept explicitly named browser-facing API authorities.
- Keep wildcard listeners closed to arbitrary `Host` values and retain all
  existing Origin, Fetch Metadata, bearer-token, and TLS checks.
- Apply the same trusted-host policy to HTTP and realtime WebSocket requests.

## 0.7.2 - 2026-08-27

- Advance the exact FastSim Core dependency from `fastsim==0.1.0a12` to
  `fastsim==0.1.0a13`.
- Retain WebSocket compatibility as `websockets>=12,<17`.
- Keep the `fastsim-http/1` protocol and runtime behavior unchanged from `0.7.1`.

## 0.7.1 - 2026-08-27

- Extend the supported WebSocket dependency range to `websockets>=12,<17`.
