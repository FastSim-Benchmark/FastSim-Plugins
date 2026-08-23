# FastSim Plugins

[English](README.md) | [简体中文](README.zh-CN.md)

`FastSim-plugins` 是 FastSim 官方插件及控制源共享小型 SDK 的开发仓库。每个
Python 包独立构建、安装、版本化和发现；仓库根目录不是一个聚合 Python 包。

## 仓库内容

| 包 | 用途 | 当前状态 |
| --- | --- | --- |
| `fastsim-control-producer-kit` | 控制源无关的生命周期、代际隔离、心跳、有限执行所有权和 `ControlChunk` 构造工具 | 可用的辅助库 |
| `fastsim-control-source-conformance` | 面向已安装发行包的一致性测试工具 | 可用的测试库 |
| `fastsim-plugin-model` | 模型控制源的工厂与异步生命周期边界 | 仅生命周期骨架 |
| `fastsim-plugin-teleop` | 遥操作控制源的工厂与异步生命周期边界 | 仅生命周期骨架 |

Model 包目前不加载或推理模型；Teleop 包目前不实现硬件驱动或控制循环。它们的
Manifest 和生命周期契约已经适配 FastSim `0.1.0a1`，实际业务能力属于后续实现。

## 开发安装

使用 Python 3.11 或 3.12，并先安装匹配的 FastSim `0.1.0a1`。按需安装正在
开发的包：

```bash
python -m pip install -e packages/fastsim-control-producer-kit
python -m pip install -e packages/fastsim-plugin-model
```

FastSim 通过两组 Python entry point 发现已安装插件：

- `fastsim.components` 暴露静态组件索引；
- `fastsim.plugins` 暴露运行时工厂。

因此，安装发行包后 FastSim 就能发现组件，不需要再修改中心注册表源码。

## 使用插件

最简控制源实例只需填写 `use`：

```yaml
plugins:
  policy:
    use: plugin://fastsim/model
```

对于当前 V2 控制源 Manifest，省略 `bindings` 时会从 Scenario 中选择符合条件的
机器人和铰接物体别名；省略 `access` 时，在这些绑定范围内使用 Manifest 声明的
默认授权（`all`）。需要限制控制范围或覆盖策略时，仍可显式填写 `bindings`、
`access`、`session` 和 `config`。

## 添加官方插件

请从[插件贡献指南](docs/adding-a-plugin.zh-CN.md)开始。文档完整说明包目录、两组
entry point、`fastsim-component/2` Manifest、索引 SHA-256、工厂和生命周期、配置、
安装发现、测试与 Pull Request 检查。

- [添加插件 — 简体中文](docs/adding-a-plugin.zh-CN.md)
- [Add a plugin — English](docs/adding-a-plugin.md)
- [可复制的最小控制源模板](templates/minimal-control-plugin)

FastSim 官方插件放在本仓库 `packages/` 下。社区或项目专用插件可以使用独立
仓库；只要安装后发布相同的 entry point，FastSim 就能以同样方式发现。

## 验证

在仓库根目录运行源码检查：

```bash
python -m pytest
python -m ruff check .
python -m ruff format --check .
```

分别构建四个正式发行包：

```bash
python -m build packages/fastsim-control-producer-kit
python -m build packages/fastsim-plugin-model
python -m build packages/fastsim-plugin-teleop
python -m build packages/fastsim-control-source-conformance
```

发布门禁还会把 wheel 安装进隔离环境，验证 entry point 发现与来源、公共生命周期
一致性，以及卸载后无残留。

### 已知 FastSim Core 限制

FastSim `0.1.0a1` 对使用 `scenario_aliases` 推导 bindings 的合法 V2 插件执行
lock 校验时，目前会误报“推导 binding 的来源不匹配”。全新配置编译、已安装插件
发现、工厂加载和生命周期一致性均已通过。该动态 binding 场景的 lock 校验属于
FastSim Core 问题，本仓库不会越界修改 Core。

## 职责边界

FastSim 负责配置验证、仿真生命周期、服务授权和后端无关的控制 Chunk 执行。
FastSim 不解释 `task`、`action`、`grasp`、`place` 等领域语义。这些语义由插件或
更上层应用负责，并通过 FastSim 的公共服务转换为观测、查询和控制命令。

## 许可证

仓库当前使用 `LicenseRef-Pending`。复制或再分发源码前请阅读 [LICENSE](LICENSE)。
