# Integration guide / 接入指南

Install the Mission wheel beside the matching FastSim wheel. FastSim discovers
the component index without importing runtime code, compiles the Run, and loads
the factory only when the Run selects `plugin://fastsim/mission`.

把 Mission wheel 与匹配的 FastSim wheel 安装到同一环境。FastSim 在不导入运行时代码
的情况下发现 component index，编译 Run，并且只在 Run 选择
`plugin://fastsim/mission` 后加载 factory。

<!-- contract-example:behavior:start -->
```yaml
scenario:
  behavior:
    task:
      schema: mission-blueprint/3
      name: mission
      entry: close
      close:
        kind: action
        action:
          type: custom
          motions:
          - name: close
            kind: joints
            arm: arm
            joints:
              joint1: 0.0
              joint2: 0.0
        actor: actor_1
      actors:
        actor_1:
          robot: arm
```
<!-- contract-example:behavior:end -->

The Action `robot` and Motion `arm` values are selectors into FastSim's compiled
binding and resource-group grant. They are not repository names or backend
identifiers. Run `fastsim plugins list`, `inspect`, and `diagnose` before a real
simulation. See [the public contract](fastsim-plugin.md) for capability gaps.

Action 的 `robot` 与 Motion 的 `arm` 是 FastSim 编译后 binding/resource-group grant
中的 selector，不是仓库名或 backend 标识。真实仿真前先运行 `fastsim plugins list`、
`inspect` 与 `diagnose`。能力缺口见[公共契约](fastsim-plugin.md)。
