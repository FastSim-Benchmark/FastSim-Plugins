# FastSim Plugins

[English](README.md) | [简体中文](README.zh-CN.md)

FastSim Plugins 是 FastSim 官方运行时插件和控制源共享小型库的源码仓库。
`packages/` 下的每个包都是独立 Python 发行包，分别维护版本、依赖、构建产物和
安装入口。仓库根目录只是开发工作区，不是一个聚合运行时包。

## 包清单

| 发行包 | 安装后的用途 | 当前实现状态 |
| --- | --- | --- |
| `fastsim-control-producer-kit` | 控制源无关的生命周期、代际隔离、心跳监督、有限执行所有权和 `ControlChunk` 构造 | 已实现的辅助库 |
| `fastsim-control-source-conformance` | 面向已安装发行包的公共一致性测试工具 | 已实现的测试库 |
| `fastsim-recording-format` | 后端无关、可校验完整性的 `.fsr` 容器与离线读写器 | 已实现的格式库 |
| `fastsim-plugin-mission` | 接纳 Scenario `behavior.task` 并按序执行 Mission | 已实现直接 joint 执行；Core 缺失能力默认拒绝 |
| `fastsim-plugin-model` | 模型控制源的组件目录、运行时工厂和异步生命周期 | 仅生命周期骨架，尚不加载或推理模型 |
| `fastsim-plugin-teleop` | 遥操作控制源的组件目录、运行时工厂和异步生命周期 | 仅生命周期骨架，尚无硬件驱动和控制循环 |
| `fastsim-plugin-record` | 按需启用的全序采集与异步 `.fsr` 落盘 | 包级实现已完成；仍待 Core 终止切面与真实后端发布门禁 |
| `fastsim-plugin-replay` | 无 SDK 的离线读取与新会话命令回放 | 包级实现已完成；仍待最终生命周期接入和 DROID 三后端门禁 |
| `fastsim-plugin-server` | 面向直接应用开发与服务部署的异步 `fastsim-http/1` 传输层 | 已实现生命周期、控制、Operation、状态、场景、坐标系与 RGB 接口 |

Mission、Model、Teleop、Record 和 Replay 均精确发布两组 entry point：

- `fastsim.components` 暴露静态组件索引，不加载运行时代码；
- `fastsim.plugins` 暴露由编译后 Run 选择的运行时工厂。

FastSim 通过这些已安装入口发现插件，不需要修改 FastSim 源码或中心注册表。

## 兼容版本

当前仓库版本通过了以下契约验证：

| 项目 | 支持版本 |
| --- | --- |
| Python | `>=3.11,<3.13` |
| FastSim | `0.1.0a3` |
| Plugin Runtime API | `fastsim-plugin-runtime/1` |
| Plugin Component Schema | `fastsim-component/2` |
| 官方插件与辅助包 | `0.1.0`；Mission 为 `0.1.2`；Server 为 `0.4.0` |

五个控制插件/辅助发行包固定依赖 `fastsim==0.1.0a3`。Mission、Model 和 Teleop 还固定依赖
`fastsim-control-producer-kit==0.1.0`。如果需要另一版 FastSim 契约，应使用独立
环境，不要强行覆盖这些版本约束。HTTP Server 接受兼容的
`fastsim>=0.1.0a3,<0.2` Application API 修订。

Record 当前固定到同一 FastSim 检查点，并依赖
`fastsim-recording-format==0.1.0`。Replay 的离线读取只依赖格式包；执行托管回放时
还需要兼容的 FastSim Runtime。在终止生命周期和真实后端门禁完成之前，Record 与
Replay 只是已提交的实现检查点，不代表公开发布。

## 安装官方插件

当前安装方式是从源码安装；本文不假设这些包已经发布到 Python 包索引。先创建
Python 3.11 或 3.12 环境，安装匹配的 FastSim，再按应用需要安装对应插件。

```bash
python -m venv .venv
source .venv/bin/activate
python -m pip install /path/to/fastsim-0.1.0a3-py3-none-any.whl

git clone https://github.com/FastSim-Benchmark/FastSim-Plugins.git
python -m pip install \
  ./FastSim-Plugins/packages/fastsim-control-producer-kit \
  ./FastSim-Plugins/packages/fastsim-plugin-mission
```

需要 Teleop 时，可以替换或同时安装 Teleop：

```bash
python -m pip install \
  ./FastSim-Plugins/packages/fastsim-control-producer-kit \
  ./FastSim-Plugins/packages/fastsim-plugin-teleop
```

进行阶段性的 Record/Replay 开发时，安装格式包和需要的运行时包：

```bash
python -m pip install \
  ./FastSim-Plugins/packages/fastsim-recording-format \
  ./FastSim-Plugins/packages/fastsim-plugin-record \
  ./FastSim-Plugins/packages/fastsim-plugin-replay
```

确认当前环境使用了预期 FastSim：

```bash
fastsim --version
fastsim doctor --json
```

`fastsim --version` 必须输出 `fastsim 0.1.0a3`。`doctor` 会报告当前包和 Python
安装信息；其中 `backend_integration` 是安装诊断字段，不能代替真实仿真器运行
验收。

## 可真实编译的快速示例

仓库提供了一个仅含元数据的机器人组件，以及一个选择已安装 Model 生命周期骨架
的 Run：

- [`examples/quickstart/run.yaml`](examples/quickstart/run.yaml)
- [`examples/quickstart/robot-index.yaml`](examples/quickstart/robot-index.yaml)
- [`examples/quickstart/source-project.yaml`](examples/quickstart/source-project.yaml)，用于源码仓库的确定性冒烟测试，并关闭已安装包发现

完整 Run 配置如下：

```yaml
schema: fastsim/2
name: plugin-readme-quickstart
backend: pybullet

scenario:
  scene:
    robots:
      arm:
        use: robot://example/readme-arm

control:
  precedence: [policy]

plugins:
  policy:
    use: plugin://fastsim/model
    bindings:
      arm: arm
```

`policy` 是本次运行中的插件实例名；`plugin://fastsim/model` 是从已安装组件索引
解析的稳定组件 URI。显式 binding 把插件局部角色 `arm` 映射到 Scenario 实体
别名 `arm`。FastSim 会把它编译成规范实体 ID `robots.arm`，并从机器人 Manifest
推导授权控制组。

快速示例中的机器人只有组件元数据，因此它用于配置、发现和生命周期契约冒烟
测试，不是物理机器人资产，也不应被描述为真实仿真运行。真正运行时必须引用后端
可加载的机器人和场景资产，并安装匹配的 UniRoboSim Provider。

## FastSim CLI 工作流

FastSim `0.1.0a3` 只有四个顶层命令：

```text
fastsim doctor
fastsim config ...
fastsim plugins ...
fastsim run ...
```

不存在 `fastsim config compile`。`config validate` 会调用编译器并报告 Run 是否可
解析；`config expand` 调用同一个编译器并输出规范化后的有效配置。

### 1. 校验 Run

已经安装 Model 后，只需要显式提供示例机器人索引：

```bash
fastsim config validate examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --offline \
  --json
```

成功 JSON 包含 `ok: true`、选中后端、源码路径和确定性的 `plan_digest`。
`--registry` 可以重复使用；`--offline` 禁止远程下载，适合可复现检查。

如果直接在源码仓库中验证、尚未安装 Model，则再显式提供它的组件索引：

```bash
fastsim config validate examples/quickstart/run.yaml \
  --project examples/quickstart/source-project.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --registry packages/fastsim-plugin-model/src/fastsim_plugin_model/catalog/index.yaml \
  --offline \
  --json
```

### 2. 查看编译结果

```bash
fastsim config expand examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --offline \
  --json
```

`expand` 输出 `fastsim-effective/2`，其中包括规范化运行频率、规范 Scenario 实体、
插件组件来源、推导后的 bindings、access、session 策略和插件私有配置。应根据它
审查 FastSim 实际要执行的内容，而不是只从原始 YAML 猜测。

其他真实存在的配置检查命令如下：

```bash
fastsim config explain examples/quickstart/run.yaml plugins.policy.bindings.arm \
  --registry examples/quickstart/robot-index.yaml --offline --json
fastsim config diff before.yaml after.yaml --registry registry-index.yaml --offline --json
fastsim config materialize run.yaml --output materialized.yaml \
  --registry registry-index.yaml --offline --json
fastsim config convert run.yaml --to json --output run.json
```

`explain` 说明某个有效字段的来源；`diff` 比较两个规范有效配置；`materialize` 写出
内联 Scenario 的可运行 authoring；`convert` 在可移植 YAML、JSON、TOML 配置间
转换。

### 3. 检查并诊断选中的插件

```bash
fastsim plugins list examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json

fastsim plugins inspect examples/quickstart/run.yaml policy \
  --registry examples/quickstart/robot-index.yaml --offline --json

fastsim plugins diagnose examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml --offline --json
```

- `plugins list` 在不导入运行时代码的前提下，列出全部已选择插件的锁定元数据；
- `plugins inspect` 在不导入运行时代码的前提下，查看一个编译后实例的 component、
  bindings、access、session、role 和 runtime 来源；
- `plugins diagnose` 只加载本次 Run 选择的工厂，并检查已安装发行包名、版本、
  entry point、API 和工厂描述符是否与编译后计划一致。

安装完成后应先执行 `diagnose`，在启动仿真器前发现缺失 wheel、过期 entry point
或来源不匹配问题。

### 4. 生成并校验内容寻址 Lock

```bash
fastsim config lock examples/quickstart/run.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --output run.lock.yaml \
  --offline \
  --json

fastsim config verify-lock run.lock.yaml \
  --registry examples/quickstart/robot-index.yaml \
  --offline \
  --json
```

`config lock` 写入精确 Execution Plan、组件来源、资源位置、`plan_digest` 和
`lock_digest`。`verify-lock` 校验 Lock 及引用资源完整性，并返回 `valid`、
`problems` 和已检查资源数量。`valid` 为 false 时不能启动正式生产任务。

### 5. 运行真实物理应用

真实 Run 必须包含后端可加载资产、已安装的 UniRoboSim Provider 和所需插件：

```bash
fastsim run path/to/physical-run.yaml \
  --lock path/to/physical-run.lock.yaml \
  --duration 10 \
  --timeout 30 \
  --offline \
  --json
```

该命令会编译 authoring 或校验给定 Lock，只加载已选择插件工厂，构造应用、启动
仿真并执行有界清理。`--duration` 是可选的墙钟运行时长；省略后持续运行直到收到
中断。`--timeout` 是生命周期操作超时秒数。`--project` 选择明确的
`.fastsim/project.yaml`，可重复的 `--registry` 增加组件索引。只有编译未锁定 Run
时才能用 `--backend` 覆盖后端；锁定后端不能被覆盖。

当前 Model 插件能完成生命周期操作，但不会输出模型控制命令。当前 Teleop 插件能
完成生命周期操作，但不会读取设备输入。因此，选择任一骨架可以验证集成，但不会
让机器人运动。

## 插件配置契约

当 Manifest 默认行为足够时，最简插件实例只需要 `use`：

```yaml
plugins:
  policy:
    use: plugin://fastsim/model
```

FastSim 对插件暴露五个 authoring 配置块：

| 配置块 | 所有者和含义 |
| --- | --- |
| `use` | 选择已安装组件 URI 和版本 |
| `bindings` | 把插件局部角色映射到 Scenario 实体别名 |
| `access` | 收窄已授权服务、观测通道和控制组 |
| `session` | 覆盖由 FastSim 管理的新鲜度、心跳和租约策略 |
| `config` | 保存经组件 Manifest 校验的插件私有选项 |

当前 V2 控制源 Manifest 使用动态 `scenario_aliases` bindings 和
`bound_entities` 控制目标发现。省略 `bindings` 时会动态选择符合条件的机器人和
铰接物体别名；省略 `access` 等价于在 Manifest 契约及选中 bindings 范围内使用
`access: all`。显式 access 用于部署隔离或有意收窄，不应成为普通配置样板。

同时启用多个有效控制源时，Run 必须用 `control.precedence` 给出完整仲裁顺序。

## 仓库结构

```text
FastSim-Plugins/
├── packages/                     独立发布的官方包
├── templates/minimal-control-plugin/
│   └── ...                       可构建、仅含生命周期的模板
├── examples/quickstart/          README 配置冒烟示例
├── docs/                         中英文插件贡献指南
├── tests/                        仓库契约和 CLI 文档回归测试
└── acceptance/                   隔离构建、安装和一致性门禁
```

通用且由 FastSim 官方维护的插件放在本仓库 `packages/` 下。项目专用和社区插件可
放在独立仓库；两者都通过相同的已安装 entry point 被 FastSim 发现。

## 开发环境

针对 FastSim `0.1.0a3`，用 editable 模式安装正在开发的包：

```bash
python -m pip install -e packages/fastsim-control-producer-kit
python -m pip install -e packages/fastsim-plugin-model
```

运行仓库检查：

```bash
python -m pytest
python -m ruff check .
python -m ruff format --check .
```

分别构建每个官方发行包：

```bash
python -m build packages/fastsim-control-producer-kit
python -m build packages/fastsim-control-source-conformance
python -m build packages/fastsim-recording-format
python -m build packages/fastsim-plugin-mission
python -m build packages/fastsim-plugin-model
python -m build packages/fastsim-plugin-record
python -m build packages/fastsim-plugin-replay
python -m build packages/fastsim-plugin-server
python -m build packages/fastsim-plugin-teleop
```

发布门禁还会把各 wheel 安装到隔离环境，检查元数据和精确 entry point，验证只加载
选中插件和工厂来源，执行公共生命周期一致性测试，并验证卸载后无残留。

## 添加官方插件

请使用完整贡献指南和可构建模板：

- [添加插件 — 简体中文](docs/adding-a-plugin.zh-CN.md)
- [Add a plugin — English](docs/adding-a-plugin.md)
- [最小控制源模板](templates/minimal-control-plugin)

指南覆盖包目录、两组已安装 entry point、完整 `fastsim-component/2` Manifest、
动态 bindings、服务依赖、配置 Schema、组件索引 SHA-256、工厂和生命周期代码、
安装发现、测试及 Pull Request 检查。

官方插件的完整加入路径如下：

1. 复制模板并放到 `packages/fastsim-plugin-<name>`，统一改名；
2. 只使用 FastSim 公共服务实现功能；
3. 把新包加入仓库清单和验收矩阵；
4. 测试源码行为及异常清理；
5. 构建 wheel 和 sdist；
6. 验证干净安装后的发现、工厂来源、一致性和卸载；
7. 每一项真实能力声明都补充对应后端或硬件证据；
8. 提交 Pull Request，准确说明状态和限制。

## 发布清单

- 包版本和 FastSim 版本约束精确；
- 运行时发行包分别发布一个 `fastsim.components` 和一个 `fastsim.plugins` 入口，
  辅助包不发布这两组入口；
- Manifest runtime 来源与安装元数据、工厂描述符一致；
- `catalog/index.yaml` 中 Manifest SHA-256 与实际字节一致；
- 配置默认值不选择机器人、控制组、关节顺序或后端；
- 源码测试、Lint、格式、wheel 和 sdist 构建通过；
- 干净安装后的发现和公共一致性测试通过；
- stop、close、异常及卸载清理通过；
- README 明确区分已实现能力和生命周期骨架；
- 涉及仿真器、设备、模型或规划器的声明有对应真实集成证据。

## 职责边界

FastSim 负责配置校验、Execution Plan 锁定、仿真和插件生命周期、服务授权、控制源
仲裁，以及后端无关 Control Chunk 执行。FastSim 不解释 `task`、`action`、
`grasp`、`place` 等领域概念。

Rule-based 插件可以解释 action 程序，Model 插件可以解码模型输出，Teleop 插件
可以映射硬件输入。它们必须通过 FastSim 公共服务，把私有语义转换为查询、观测和
控制命令。插件代码不得导入特定仿真器后端，也不得穿透访问 native handle。

## 当前限制

- Model 和 Teleop 是生命周期骨架，不是完整控制产品；
- 目前不宣称已发布到 Python 包索引，安装步骤使用源码仓库；
- 快速示例机器人是编译期元数据，不是物理资产；
- FastSim `0.1.0a3` 校验某些完全由 `scenario_aliases` 推导 bindings 的 V2 插件
  Lock 时，可能误报推导 binding 来源不匹配。本文验证的 quick start 使用显式
  binding，其 Lock 校验通过。剩余推导 binding 情况属于 FastSim Core 问题，本
  仓库不会越界修改 Core；
- 仿真器后端、硬件设备、模型运行时、规划器或物理资产，只有通过各自真实集成门禁
  后才算支持。

## 许可证

仓库当前使用 `LicenseRef-Pending`。复制或再分发源码前请阅读 [LICENSE](LICENSE)。
