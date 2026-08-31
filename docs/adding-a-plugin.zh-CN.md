# 添加一个 FastSim 官方插件

[English](adding-a-plugin.md) | [简体中文](adding-a-plugin.zh-CN.md)

本文说明 FastSim 官方插件在本仓库中的开发契约。示例采用控制源，因为它覆盖了
最严格、最常见的一组约束。其他插件角色使用相同的包结构和工厂结构，但只应申请
实际会使用的服务。

## 1. 先确定代码放在哪里

通用且由 FastSim 官方维护的插件放在本仓库 `packages/` 下。若插件有独立发布
策略、依赖或维护者，项目专用和社区插件可以放在独立仓库。两者都通过安装发行包
被 FastSim 发现，运行机制没有区别。

一个运行时插件对应一个发行包和一个 Python 导入包：

```text
packages/fastsim-plugin-example/
├── README.md
├── pyproject.toml
├── src/fastsim_plugin_example/
│   ├── __init__.py
│   ├── _contract.py
│   ├── factory.py
│   ├── plugin.py
│   └── catalog/
│       ├── __init__.py
│       ├── index.yaml
│       └── example.yaml
└── tests/
    └── test_example.py
```

[最小模板](../templates/minimal-control-plugin)是可构建的生命周期骨架。复制后，
统一替换全部 `example` 标识，再加入真实行为和测试。

## 2. 声明两组安装入口

每个运行时插件必须发布一个组件索引入口和一个运行时工厂入口。纯辅助库两者都
不要发布。

```toml
[project]
name = "fastsim-plugin-example"
version = "0.1.0"
requires-python = ">=3.11,<3.13"
dependencies = [
  "fastsim==0.1.0a20",
  "fastsim-control-producer-kit==0.2.8",
]

[project.entry-points."fastsim.components"]
"fastsim.example" = "fastsim_plugin_example.catalog:component_index"

[project.entry-points."fastsim.plugins"]
"fastsim.example" = "fastsim_plugin_example.factory:plugin_factory"
```

entry point 名称（`fastsim.example`）、Python 路径、发行包名和版本共同构成来源
身份，必须与组件 Manifest 和工厂描述符完全一致。

官方模板精确锁定当前已验证的 Core 与 Producer Kit 组合，保证复制出的骨架可复现。
升级时应让这两个版本与根 README 的兼容矩阵保持一致。独立发布的插件也可以声明
经过测试的有界兼容范围，但上界必须低于下一条破坏性版本线。

Catalog 函数只返回包内静态路径，不应导入运行时代码：

```python
from pathlib import Path


def component_index() -> Path:
    return Path(__file__).with_name("index.yaml")
```

## 3. 编写完整的 V2 Manifest

下面是控制源的最小完整契约。它不会在 Manifest 中指定机器人、铰接物体、控制
组、关节顺序或后端。

```yaml
schema: fastsim-component/2
id: plugin://fastsim/example
version: 0.1.0
kind: plugin
capabilities: [plugin.control_producer]
defaults: {}
semantics:
  plugin:
    role: control_producer
    runtime:
      api_version: fastsim-plugin-runtime/1
      distribution: fastsim-plugin-example
      distribution_version: 0.1.0
      entry_point: fastsim.example
      value: fastsim_plugin_example.factory:plugin_factory
    bindings:
      allowed_entity_kinds: [articulation, robot]
      implicit: scenario_aliases
      mode: dynamic
    control:
      target_discovery: bound_entities
    services:
      required: [control, control.targets]
      optional: []
    session:
      defaults:
        freshness: {max_observation_age_sim_s: 0.25}
        heartbeat: {timeout_s: 2.0}
        lease: {timeout_s: 5.0}
config_schema:
  type: object
  properties: {}
  additionalProperties: false
variants:
  "*": {}
```

关键规则如下：

1. 运行时插件必须使用 `fastsim-component/2`，V1 Plugin Manifest 会被拒绝。
2. `scenario_aliases` 根据 Scenario 内符合条件的实体别名动态生成 binding role。
   同一个插件因此可以适配单机器人、多机器人和非机器人铰接物体，而不写死
   `robot` 角色。
3. `bound_entities` 从本次运行绑定的实体发现可控资源组。
4. `control_producer` 必须同时把 `control` 和 `control.targets` 声明为必需服务。
5. 只有实现确实会读取 Scenario 时才声明 `scenario_inputs`。`scene`、`behavior`、
   `evaluation` 可分别设为 `required`、`optional` 或 `none`；若有必需输入，还需
   把 `scenario.read` 声明为必需服务。
6. 插件私有选项放在 `defaults`，并用 `config_schema` 验证。不要在 `config` 中
   重复定义核心的 `use`、`bindings`、`access`、`session`。

只申请实现真正使用的公共服务。当前服务目录包括 `control`、`control.targets`、
`observations`、`scenario.read`、`scene.query`、`scene.geometry`、`frame.query`、
`planning.capture`、`artifact.read`、`run.info` 和 `event.publish`。

## 4. 在组件索引中锁定 Manifest

Index 把稳定组件 ID 映射到精确版本，并用 SHA-256 保护 Manifest 原始字节：

```yaml
schema: fastsim-registry-index/1
components:
  plugin://fastsim/example:
    stable: 0.1.0
    releases:
      0.1.0:
        manifest: example.yaml
        sha256: <lowercase-sha256>
```

每次修改 Manifest 后都重新计算并替换摘要：

```bash
sha256sum packages/fastsim-plugin-example/src/fastsim_plugin_example/catalog/example.yaml
```

不能在未审查 Manifest diff 的情况下只更新摘要。

## 5. 实现工厂和生命周期

把稳定身份常量集中在一个模块：

```python
PLUGIN_ID = "plugin://fastsim/example"
PLUGIN_VERSION = "0.1.0"
PLUGIN_API_VERSION = "fastsim-plugin-runtime/1"
```

工厂是同步且无副作用的。FastSim 使用编译后不可变的 `PluginBinding` 创建一次
插件实例：

```python
from fastsim.plugins import PluginBinding, PluginFactoryDescriptor

from ._contract import PLUGIN_API_VERSION, PLUGIN_ID, PLUGIN_VERSION
from .plugin import ExamplePlugin


class ExamplePluginFactory:
    @property
    def descriptor(self) -> PluginFactoryDescriptor:
        return PluginFactoryDescriptor(PLUGIN_ID, PLUGIN_VERSION, PLUGIN_API_VERSION)

    def create(self, binding: PluginBinding) -> ExamplePlugin:
        return ExamplePlugin(binding)


def plugin_factory() -> ExamplePluginFactory:
    return ExamplePluginFactory()
```

运行时实现遵守四个异步生命周期方法：

- `prepare(context)`：校验上下文、取得已授权服务、分配资源，但不开始失控工作；
- `start()`：启动工作线程、设备输入、推理或控制生产循环；
- `stop(reason)`：停止接收新工作，并取消或排空插件拥有的操作；
- `close()`：释放资源，且重复清理仍然安全。

只能使用 `context.services` 中由编译后 access 授权的服务。不要导入某个仿真器
后端，也不要穿透访问 native handle。模型、规划器或设备的耗时工作应离开仿真
线程，通过运行时边界提交公共控制命令。

## 6. 在运行配置中使用插件

FastSim 对人暴露五个配置块，其中只有 `use` 始终必填：

```yaml
plugins:
  controller:
    use: plugin://fastsim/example
    bindings:
      primary: mobile_manipulator
    access:
      services: [control, control.targets]
      control:
        primary: [arm, gripper]
      observe: []
    session:
      heartbeat: {timeout_s: 2.0}
      lease: {timeout_s: 5.0}
    config: {}
```

每个配置块职责不同：

- `use` 选择已安装组件版本；
- `bindings` 把插件局部角色映射到 Scenario 实体别名；
- `access` 收窄服务、观测和控制组；
- `session` 覆盖 FastSim 管理的心跳、新鲜度和租约策略；
- `config` 保存经 Manifest 校验的插件私有选项。

没有限制需求时优先使用最简写法：

```yaml
plugins:
  controller:
    use: plugin://fastsim/example
```

省略 `bindings` 就使用符合条件的 Scenario 实体别名；省略 `access` 等价于在
Manifest 契约和选中 bindings 范围内使用 `access: all`。只有部署隔离或刻意收窄
时才显式填写 access。Manifest 不能预设机器人或控制组。

同时启用多个控制源时，运行配置必须用 `control.precedence` 给出完整仲裁顺序。

## 7. 领域语义留在插件内

FastSim 不理解 `task`、`action`、`grasp`、`place` 或应用流程语义。Rule-based
插件可以解释这些概念，Model 插件可以解码模型输出，Teleop 插件可以映射硬件
输入；它们最终都通过 FastSim 公共服务获取观测或查询数据，并输出后端无关控制
命令。

不要为了某个插件，把这些领域概念加入 FastSim Core 或通用 Manifest。

## 8. 安装并验证发现

开发期间使用 editable 安装：

```bash
python -m pip install -e packages/fastsim-plugin-example
```

候选发布版本必须构建 wheel，并在干净环境中安装：

```bash
python -m build packages/fastsim-plugin-example
python -m pip install packages/fastsim-plugin-example/dist/fastsim_plugin_example-0.1.0-py3-none-any.whl
```

随后从已安装元数据验证两组 entry point，用 Plugin ID 编译一次运行，根据选中的
Execution Plan 创建工厂，并执行 FastSim 公共插件一致性测试。最终包门禁不能靠
源码树 `PYTHONPATH` 通过。

## 9. 测试并提交

官方插件 Pull Request 至少应包含：

1. 配置与行为的针对性单元测试；
2. Manifest 与 Index 摘要一致性测试；
3. 精确两组 entry point 元数据测试；
4. 工厂描述符和生命周期一致性测试；
5. 重复 stop/close 与异常清理测试；
6. wheel 和 sdist 构建；
7. 干净已安装发行包的发现与一致性测试；
8. 只针对已经实现能力提供对应的真实后端或硬件证据；
9. 在 README 中明确区分“已实现行为”和“仅生命周期骨架”。

提交前运行仓库公共检查：

```bash
python -m pytest
python -m ruff check .
python -m ruff format --check .
python -m build packages/fastsim-plugin-example
```

如果新包会成为官方发布物，还需更新根 README 的包清单和验收矩阵。未经真实集成
门禁，不得宣称已支持模型、设备、规划器、后端或硬件。
