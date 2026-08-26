# Model Host 一致性验收

> 历史证据：本文记录早期 a8 / Model Host 0.2.3 验收，仅用于保留验证来源，
> 不代表当前 a10 发布线的验收结论。

日期：2026-08-26

本报告覆盖不依赖仿真 SDK 的 Model 控制纵切。测试使用真实 FastSim
`RuntimeKernel`、`ControlChunkExecutor`、控制会话、Control Producer Kit 与标准
控制准入路径；后端是提供 13 维关节观测的确定性 DROID 形态测试后端。本报告
不代表 Isaac Lab DROID 渲染或物理后端已经通过。

本次协同版本线为 FastSim Core `0.1.0a8`、Control Producer Kit `0.2.3` 和
Model Host `0.2.3`。Adapter、Transport 与确定性远端参考实现使用 `0.1.3`；共享
SPI 发行包仍为 `0.1.0`。

## 契约边界

已验证链路为：

```text
FastSim observation
  -> 受能力约束的 ObservationView
  -> ModelSemanticAdapter
  -> InferenceRequest
  -> TCP ModelTransport
  -> 独立假远端模型进程
  -> InferenceResponse
  -> ModelSemanticAdapter
  -> ControlIntentBatch
  -> Model Host
  -> Control Producer Kit
  -> 标准 ControlChunkExecutor
```

假远端服务不依赖 FastSim Core 或 Control Producer Kit，只接收和返回推理信封，
无法构造、lower、提交、替换或取消 `ControlChunk`。语义 Adapter 也拿不到控制
session 和 generation token。Model Host 是整条链路中第一个、也是唯一一个把
intent 转换为 FastSim 标准控制的模块。

## 40 -> 20 精确替换门禁

验收用例为
`tests/test_model_host_vertical.py::test_out_of_process_model_host_real_core_exact_40_20_preemption`。

第一次独立进程推理返回 40 帧机械臂 intent。Host 不用 sim tick、task 计数、
fixture 回调或 Runtime pause 调用触发下一次推理；它只读取
`ControlProducerKernel.progress(handle)`，并且仅在标准
`ChunkProgress.applied_frames == 20` 时请求第二个推理结果。

前驱 chunk 的实测终态证据为：

| 字段 | 值 |
|---|---|
| Chunk ID | `response-model-g2-r1` |
| 计划帧数 | `40` |
| 已执行帧数 | `20` |
| 终态 | `PREEMPTED` |

后继通过标准 replace 操作准入。Actuation 端记录到前驱恰好执行 20 帧、全程共
两个不同 chunk ID，后继完整执行 40 帧。全部 60 个七轴实控向量都与两段期望
插值轨迹逐项比较，绝对误差门限为 `1e-12`。结构化状态同时证明
`max_inflight_requests == 1`、rejected/stale/overrun 均为零、推理延迟为正，
最终结果为 `SUCCEEDED 40/40`。如果前驱上述三个字段任意一个不一致，Host 都会
拒绝本次替换。

测试在初始化时一次性把 Runtime 设置为确定性 single-step authority-clock 模式，
以便逐个检查控制边界。Model Host 本身拿不到 Runtime pause/resume service，也
不会改变该状态。

## 请求与响应 basis

替换请求的已验收标识如下：

| 字段 | Request | Response |
|---|---|---|
| Request ID | `model-g2-r2` | `model-g2-r2` |
| Response ID | 不适用 | `response-model-g2-r2` |
| Run ID | `run-model` | `run-model` |
| Generation | `2` | `2` |
| Observation ID | 标准投影 observation ID | 完全相同的 ID |

Transport 与 Host 都会校验完整 basis：`(request_id, trace_id, run_id,
generation, observation_id)`。任一字段不一致，都会在 intent lowering 之前被
拒绝。

假远端模型故意使用从 `1`、`2` 开始的独立 monotonic 时钟。第二个响应报告的
远端时间为 `2`，Host 同时记录自己的本机接收时间。请求 deadline 与标准控制
provenance 只使用本机时间，不会错误比较两台机器的 monotonic 时间原点。

## Reset generation 门禁

验收用例为
`tests/test_model_host_vertical.py::test_reset_discards_delayed_old_generation_before_any_chunk_admission`。

假服务延迟响应 `model-g2-r1`，FastSim 在响应到达前 reset。Host 通过 Producer
Kit generation fence 发现新一代，取消并丢弃旧推理，reset 语义 Adapter，然后
基于新 observation 发出 `model-g3-r2`。

实测证据：

- stale response：`1`；
- 旧 generation 提交的 chunk：`0`；
- 旧 generation 准入的 chunk：`0`；
- 唯一准入的是 `response-model-g3-r2`，并完整执行 40 帧。

## 验证结果

本纵切涉及的五个发行包共有 17 个测试；完整测试集在 Python 3.11 和 Python
3.12 下均通过。Ruff 与 strict mypy 通过，五个 wheel 均可构建，隔离安装态
测试能够按完整 URI 发现 Adapter 与 Transport，并通过 entry-point provenance
和 capability lock 的精确校验。安装后的 `fastsim-reference-model-service`
命令也能正常启动、发布已绑定的 TCP endpoint，并在收到 `SIGTERM` 后干净退出。

两条真实 Core 纵切还在隔离虚拟环境中用复制出的测试 harness 重新执行了一次。
Host、Producer Kit、四个 SPI/参考发行包、Adapter factory、Transport factory 和
服务进程全部来自该环境的 `site-packages`；测试显式清空 `PYTHONPATH`，Host 使用
默认 installed-component loader。结果为 `2 passed`，没有源码树导入泄漏。

源码元数据已经统一到 Control Producer Kit `0.2.3` 和 Model Host `0.2.3`。
a8 协同包分别在全新的 Python 3.11 和 3.12 环境中通过 Wheel resolver 安装；
两套环境均通过 `pip check`、精确版本断言与安装态 Plugin entry point 发现。
针对 a8 的完整源码测试集在两个 Python 版本下均通过 `1063` 条测试，另有一条
不适用的空参数用例被跳过。

## 故障收敛与 deadline 门禁

另有两条真实 Core 回归专门验证失败路径，而非只验证成功替换：

- 独立远端进程在 Model 自有 Chunk 执行期间退出时，Host 只取消自己的活动执行；取消经下一 authority
  boundary 线性化，之后不再产生控制，公共 scoped session 仍保持打开并可 heartbeat。
- 远端接收请求但不返回时，Host 使用本机 canonical request deadline 有界终止推理，取消 Transport task，
  报告 `TimeoutError`，不准入任何 Chunk，并保持 session 打开。Transport 的 open/close 也受五秒上限约束。

worker done callback 不会再覆盖更具体的 `cancel_failed:*` 状态，因此清理失败不会被外层异常类型隐藏。

## 可见 Isaac Lab DROID 源码态门禁

同一 Host 链路已在 Isaac Lab 3.0 / Isaac Sim 6.0.1 可见模式下控制真实 DROID USD。假模型是独立 TCP
进程，接收标准 DROID observation，且不导入 FastSim Control。场景内相机输出 103 帧 H.264/yuv420p、
1280x720、30 FPS 视频。native control 证据包含前驱 20 帧和后继 40 帧；Host 精确报告
`PREEMPTED 20/40`，随后 `SUCCEEDED 40/40`，最终机械臂目标最大误差为 `0.03302 rad`。清理后 live
entity/camera 均为零，也没有残留 asyncio task。视频、native control trace 和结构化
结果保存在平台集成证据包的 `source-model/` 目录中。

这仍是源码态后端门禁；正式发布前必须再通过最终 resolver 安装 Wheel 的同等纵切。
