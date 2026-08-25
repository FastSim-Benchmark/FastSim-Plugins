# FastSim Record

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-plugin-record` 是 FastSim 的官方异步录制插件。它消费可移植的 Runtime、
Control、插件事件和 Observation 数据流，并写入单个自描述的
`fastsim-recording/1`（`.fsr`）主数据文件。

该包的插件角色是 `data_consumer`。它不持有仿真控制权，不导入仿真器 SDK，也不会
获得 backend 对象、宿主机路径或文件描述符。安装该包只会注册组件目录和运行时工厂；
只有 Run 明确启用 `plugin://fastsim/record` 时才会产生录制开销。

## 当前状态

`0.2.0` 是首个与 FastSim Core `0.1.0a5` 和
`fastsim-recording-format==0.1.1` 对齐的 Record 发行包。
插件直接使用 Core 的精确 `FinalizerRegistrationRequest`、`FinalizerResult` 和
`TerminalSemanticCut`，只有消费完切面内全部已选数据源后才会提交文件，并把 required
finalizer 结果返回 Core 终态协调器。剩余发布门禁是真实 backend 的 DROID 录制与跨 backend
Replay 证据。

`0.2.0` 使用新身份是因为早期 `0.1.0` checkpoint 之后已更改终态协调、捕获失败
传播和 reset-generation 处理。组件目录仍保留旧 Manifest，以便旧 Lock 能够定位原版本；
新编译默认选择 `0.2.0`。

相机录制当前也会被明确拒绝。该功能依赖 Core 发布逐通道、带统一序号和时钟戳的相机
信封，才能在不复制全局录制序号的前提下保持 numeric 与 media lane 相互独立。

## 安装

支持 Python 3.11 和 3.12。先安装匹配的 Core 与录制格式包：

```bash
python -m pip install "fastsim==0.1.0a5" \
  "fastsim-recording-format==0.1.1" \
  "fastsim-plugin-record==0.2.0"
```

从源码安装：

```bash
python -m pip install /path/to/fastsim-next
python -m pip install /path/to/fastsim-plugins/packages/fastsim-recording-format
python -m pip install /path/to/fastsim-plugins/packages/fastsim-plugin-record
```

安装后会发布两个 entry point：

- `fastsim.components / fastsim.record`：组件目录入口；
- `fastsim.plugins / fastsim.record`：托管插件工厂入口。

## 最小配置

将插件加入普通的 FastSim v2 Run，FastSim 编译器会合并组件默认值：

```yaml
schema: fastsim/2
name: recorded-run
backend: isaaclab

scenario:
  scene:
    robots:
      robot:
        use: robot://example/robot

plugins:
  record:
    use: plugin://fastsim/record
```

默认 Observation 模式是 `all_numeric`。如果场景没有声明 numeric channel，Record 不会
申请 Observation grant，也不会创建 Observation pump。若只录制生命周期、控制和插件
事件，可以明确关闭 Observation：

```yaml
plugins:
  record:
    use: plugin://fastsim/record
    config:
      streams:
        observations: {mode: none, include: {}}
```

## 高级配置

下面是一份当前可执行的完整配置。它录制一个必需的关节通道，并让所有 lane 保持无损：

```yaml
plugins:
  record:
    use: plugin://fastsim/record
    config:
      output:
        name: episode.fsr
      streams:
        lifecycle: true
        events: true
        control: true
        observations:
          mode: explicit
          include:
            joints:
              channel: robot.joint_position
              required: true
              every_n_samples: 1
        cameras: {}
      queues:
        critical:
          max_items: 4096
          max_bytes: 67108864
          overload: fail_run
        numeric:
          max_items: 2048
          max_bytes: 268435456
          overload: fail_run
        media:
          max_items: 64
          max_bytes: 536870912
          overload: fail_run
      batching:
        max_items: 256
        max_bytes: 16777216
        max_sim_duration_s: 1.0
      finalize:
        requested_timeout_s: 60
        preserve_incomplete: true
        postprocessors: {}
```

当前 `lifecycle`、`events` 和 `control` 必须保持为 `true`，因为全局捕获 source mask 会在
插件启动前编译。Observation 的 `every_n_samples` 目前必须为 `1`。相机条目、
postprocessor 和 `preserve_incomplete: false` 会在 `prepare` 阶段明确失败，不会被静默忽略。

只有 numeric 或 media lane 中的所有流均为 optional 时，才允许使用
`degrade_recording`、`drop_oldest` 或 `drop_newest`。critical lane 以及包含任意 required
流的 lane 必须使用 `fail_run`。

## 异步与性能语义

Record 使用三个有界 lane：

| Lane | 内容 | 过载规则 |
| --- | --- | --- |
| `critical` | 生命周期、控制审计、控制结果、插件事件 | 仅 `fail_run` |
| `numeric` | 选中的非媒体 Observation | 无损，或明确声明的 optional 丢弃 |
| `media` | 相机和其他大型媒体信封 | 等待带戳相机信封接通 |

每个订阅都有独立 pump。pump 只校验已带统一序号与时钟戳的不可变信封，并调用非等待的
`try_publish`；它不会编码、压缩、哈希、访问文件或等待 worker。生命周期、插件事件和
Observation 均从全局录制序号 `1` 申请原子的“历史 + 实时”订阅，因此 Record 的
`prepare` 之前已经发布的数据不会丢失。Control 会在控制源插件启动前订阅。

唯一的 worker 线程持有不透明写 lease，按照全局序号合并三个 lane，在 worker 内编码并
执行有界批写。以下任意阈值达到时都会 flush：

- item 数量；
- 入队时采用的保守字节数；
- 同一 generation 内，已排序记录的仿真时间跨度。

generation 变化会结束当前 batch，finalize 会强制 flush 尚未达到阈值的尾部 batch。
慢盘或停滞的输出不能阻塞仿真发布路径；required 队列过载会被锁存为致命录制错误。仅在
启用 Record 时存在的轻量 monitor 会把 pump、lane 或 worker 的锁存故障转换成一次普通 Core
结束请求。如果已有其他控制源先请求结束，required finalizer 仍会报告故障，避免错误成功。

## 输出、校验与失败处理

目标输出事务顺序如下：

```text
打开写 lease -> 写入/flush/关闭 -> seal
  -> 打开同一事务的不透明回读 lease
  -> worker 使用 FSRReader 做全量校验并计算整文件 SHA-256
  -> 关闭回读 lease
  -> confirm_validation(同一个 lease, 不可变 receipt)
  -> commit
```

校验 receipt 包含 validator schema/profile、已校验字节数、整文件 SHA-256、FSR footer
身份和 completion 身份。发生损坏、无法解释的全局序号空洞、缺少终止切面、编码结果超过
入队上界、worker 超时或回读 lease 身份不一致时，均不会尝试 commit。

允许丢失的 optional 数据会写为精确有序的 `GapRecord`，并将主文件标记为 `degraded`；
required 数据丢失是致命错误。成功 finalize 前调用 `close` 会中止输出事务。是否保留以及
如何发布 `.incomplete` 临时文件由可信 Core `RunOutputPolicy` 控制，而不是由插件选择宿主
路径。当前配置中的 `preserve_incomplete` 必须保持为 `true`，且不会覆盖部署策略。

Host 在绝对截止时间取消 finalizer 时，Record 会取消 pump 与 writer，但不会调用公开的无界
transaction abort。Core 负责在统一截止时间内撤销 lease 并隔离 incomplete 文件，从而避免
停滞文件系统把终态清理变成无期限等待。

## 验证

在 `fastsim-plugins` 仓库根目录运行：

```bash
PYTHONPATH=/path/to/fastsim-next/src:\
packages/fastsim-recording-format/src:\
packages/fastsim-plugin-record/src \
python -m pytest packages/fastsim-plugin-record/tests -q

python -m ruff check \
  packages/fastsim-plugin-record/src \
  packages/fastsim-plugin-record/tests

cd packages/fastsim-plugin-record
PYTHONPATH=/path/to/fastsim-next/src:../fastsim-recording-format/src:src \
python -m mypy --config-file pyproject.toml
python -m build
```

当前测试覆盖有界过载与精确 gap、并发丢失记账、全局有序合并、reset generation 定位、
四类 batch flush、慢盘和停滞写入、仅 worker 编码、真实 Core source 的启动历史回放、精确
终止切面、正常/失败/取消/停止四类结束、required finalizer 优先级、finalizer 超时、捕获故障
传播、prepare 全阶段故障清理、损坏回读、精确 lease 身份、stop/close 幂等、双 Python 源码
测试、隔离 Wheel 依赖解析、`pip check`、安装态 entry point 发现和源码隔离。真实仿真器
Record 与跨 backend Replay 证据属于集成 backend 验收阶段，不由上述包级门禁代替。

## 许可证与作者

作者：Hofee <lexhofee@gmail.com>

仓库许可证确定前，本包暂用 `LicenseRef-Pending`。
