# FastSim Mission contribution rules

These rules apply to this package.

- The product is FastSim Mission. Keep one installed Python package:
  `fastsim_plugin_mission`.
- The public Scenario boundary is exactly `scenario.behavior.task`; `task` is
  the non-empty ordered Action list. Do not add `actions`, schema markers,
  external Task envelopes, or compatibility aliases at that boundary.
- Use only FastSim public APIs and services. Do not import Core internals,
  backend SDKs in the formal plugin adapter, or require FastSim source changes.
- Keep the component manifest on `fastsim-component/2`, the runtime on
  `fastsim-plugin-runtime/1`, and exactly the `fastsim.components` and
  `fastsim.plugins` entry-point groups.
- Treat compiled binding, target, service, and resource grants as authority.
  Reject unavailable capabilities explicitly; do not silently downgrade.
- Preserve bounded asynchronous lifecycle, Host-visible background failures,
  coherent capture provenance, deterministic cleanup, and exact error types.
- Internal Task, Action, Motion, solver, and imported runtime code lives below
  `fastsim_plugin_mission`; it is not a second product or distribution.
- Add typed tests for successful and rejected paths. Run pytest, Ruff, mypy,
  build, installed discovery, and wheel-content checks before release.

中文约束：产品统一为 FastSim Mission；公共配置只有
`scenario.behavior.task`，其中 `task` 直接是 Action 列表。正式适配层只能使用
FastSim 公共接口与编译后 grant，缺少能力时明确拒绝，不得修改 FastSim Core 或通过
内部对象绕过权限、provenance 与生命周期约束。
