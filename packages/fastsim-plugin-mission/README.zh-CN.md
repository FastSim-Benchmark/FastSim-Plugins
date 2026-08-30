# FastSim Mission

[English](README.md) | [简体中文](README.zh-CN.md)

FastSim Mission 是一个可独立安装的 FastSim `control_producer` 插件。它只通过
FastSim 公共 `scenario.read` 服务读取不可变 Scenario，接纳
`scenario.behavior.task`，并通过公共 scoped 服务提交有界控制。连贯的实时 world
capture 必须显式开启，因此默认 direct-joint 路径不会承担 planning 或碰撞几何
capture 的额外开销。

distribution 为 `fastsim-plugin-mission`，组件 URI 为
`plugin://fastsim/mission`。wheel 只发布 Core 要求的两组 entry point：
`fastsim.components` 与 `fastsim.plugins`。

Task 持有的求解器在 Mission 插件私有 `config.solvers` mapping 中声明。原生导航
backend 默认允许后退和原地旋转，因此通常不需要调整参数：

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      solvers:
        navigation:
          backend: fastsim_navigation
          role: navigation
          config: {}
```

需要接规划器或验收公共合同时，可显式开启可选 world-capture 路径：

```yaml
plugins:
  mission:
    use: plugin://fastsim/mission
    config:
      world_capture:
        enabled: true
        geometry: true
```

开启后，每个 Motion 都通过 FastSim 公共 `PluginClient` 捕获实时关节、entity、link、
articulation 和 frame 状态。`geometry: true` 还会捕获几何变换，并以有界 bytes 解析
所有摘要固定的资源。提交现有 direct joint Motion 前会重新验证同一个一次性 capture；
reset 或 world change 会 fail closed，不会提交旧命令。该接线不是 motion solver，也不会
伪装成 solver。

## 唯一 Scenario 结构

`task` 本身就是有序 Action 列表。`behavior` 内不再出现 `schema`、`actions`、
外部 Task 文档或任何兼容别名。

```yaml
scenario:
  behavior:
    task:
      - name: close
        type: grasp
        robot: arm
        motions:
          close:
            kind: joints
            arm: arm
            joints:
              joint1: 0.0
              joint2: 0.0
```

FastSim 要求 `behavior` 是 mapping，并把它锁进 ExecutionPlan。Mission 会拒绝
未知的 `behavior` 字段和空 Task 列表。

## 已完成的 FastSim 对接

- 静态 `fastsim-component/2` catalog 与摘要校验的 component index；
- 符合 `fastsim-plugin-runtime/1` 的 installed `PluginFactory`；
- 正式 `prepare/start/stop/close` 生命周期；
- 精确校验锁定的 Scenario identity，并读取 `scene`/`behavior`；
- 使用编译期生成的动态 robot/articulation binding 与 scoped control grant；
- 必需的 `control`、`control.targets`、`event.publish`、`scenario.read` 公共服务，以及可选的
  `planning.capture` 依赖；
- 从锁定后的 Scenario pose 与初始关节状态建立确定性的直接 Motion 状态，并用权威
  control-session context 提交每一个 `joint.position@1`；
- 可选的公共 planning capture：实时 joints、scene/link/articulation 状态、frames、
  geometry transforms、有界资源读取、SHA-256 校验、revalidation 和带 planning
  authority 的 control submission；
- 发布有界的进度、capture 和终态事件，供应用通过公共接口验证完成状态；
- 由 Host 追踪的后台执行、有界 timeout、取消与清理。

当前直接 joint Motion 与直接 navigation Motion 都可以到达 control。直接导航会把
world `x/y/yaw` 目标映射到唯一一个由 Manifest 声明的 holonomic embedded-base
group；它不会运行避障规划。成功的 segment 会推进 Mission 内部的已命令状态，因此
该直接路径不需要碰撞几何或 `planning.capture`。无法支持的 Task 内容会在 `prepare`
阶段明确失败，绝不静默降级。

## FastSim Core 尚缺的接口

当前公共插件接口没有提供：

- attach/detach 场景变更服务；
- 插件 checkpoint/restore；
- planner 发现与锁定后的 planner grant；
- 通用 Task/pose resource grant；
- dynamic plugin 的 object binding。

Mission 会把这些情况报告成明确的 admission failure。Pose、规划导航、规划轨迹、
retry/rollback 与 attachment 执行，需要 Core 提供公共合同，或公共 adapter 能以同等
provenance/authority 保证闭环后才能启用。本仓库没有修改 FastSim 源码。

## 安装与验证

使用 Python 3.11 或 3.12，并安装当前兼容的 FastSim：

```bash
python -m pip install /path/to/fastsim-0.1.0a19-py3-none-any.whl
python -m pip install .

# 配置原生导航 backend 时一并安装。
python -m pip install '.[navigation]'

fastsim plugins list examples/scenario.yaml \
  --registry examples/robot-index.yaml --offline --json
fastsim plugins diagnose examples/scenario.yaml \
  --registry examples/robot-index.yaml --offline --json
```

源码验证：

```bash
python -m pip install -e '.[dev]'
python -m pytest -q
python -m ruff check src tests
python -m mypy --config-file pyproject.toml src/fastsim_plugin_mission
python -m build
```

`examples/` 中的 robot 只有用于发现与编译的 metadata，不是 backend 可加载的物理资产。
