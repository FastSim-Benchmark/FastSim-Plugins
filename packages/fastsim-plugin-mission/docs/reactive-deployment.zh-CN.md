# 状态触发模块：分支交付说明

本分支在官方 FastSim-Plugins 基线 `271374daf428cd92143a88e3cd26a7e8c82f5943` 上，
仅修改 `packages/fastsim-plugin-mission`。交付通用判定、触发、并行执行框架和立即出水示例。
生产场景资产、1200 份任务、FSR 数据集、模型权重和其他平台包不随分支交付。

## 安装

从本分支检出仓库，在生产方已有官方依赖的 Python 环境中安装 Mission：

```bash
python -m pip install --force-reinstall --no-deps ./packages/fastsim-plugin-mission
```

本分支沿用 Mission 版本号 `0.1.48`，请记录所用分支提交 SHA，不能仅凭版本号区分官方版和本分支。
`--no-deps` 保留已经准备好的平台依赖。核对过的官方源码基线：

| 组件 | 版本 | 官方提交 |
| --- | --- | --- |
| FastSim Core | 0.1.0a56 | `4b8fa1d511c5515badc03a4a7d354dac18ec80be` |
| UniRoboSim | 0.10.13 | `b818db826ce3a7d7bbc30d3e10b8ca360498372b` |
| IsaacLab provider | 0.10.30 | `c571b2b5b041b99f9e446e600ba5bb84ce37180d` |
| Model / Replay / Record | 0.2.9 / 0.2.26 / 0.3.22 | FastSim-Plugins 官方基线同上 |

SDK 使用 provider 官方 README 指定的 IsaacLab 提交
`2e44ddb2e19536579140496023b5ccb060bc4152` 和 provider 发布的安装补丁。
触发插件只使用公开 SceneQuery 和 fluid.emitters 服务，不需要本地修改的 Core、Replay 或 provider。

## 模型推理接入

保留推理任务现有 Model 控制插件，加入
[`examples/reactive/coffee-machine.yaml`](../examples/reactive/coffee-machine.yaml) 的环境插件配置，
并保留生产场景的咖啡机和流体资产。此示例是配置片段，不是独立 Run。
注册安装后的 Mission 组件索引，使任务能解析 `plugin://fastsim/reactive-environment@0.1.48`。

按实际实体、关节、单位和出水口位置调整示例；从原机器人 Mission 动作序列移除直接出水操作，
使出水仅由条件触发。环境插件不申请机器人控制资源。
每次运行使用独立 `output_directory`。慢渲染时应给控制生产者配置适当的会话预算，例如：

```yaml
session:
  heartbeat: {timeout_s: 30.0}
  lease: {timeout_s: 3600.0}
```

按钮示例：相对初始位移达到 0.2 mm 时触发，回落至 0.05 mm 后重新武装；按住不重复；
出水期间再次按下拒绝且不排队。动作保持忙碌直至原生发射器完成 15 仿真秒、75 ml 的发射。
不设置规则 guard 或执行 timeout，松开不会取消已经开始的出水。仿真调度端应在动作完成后再结束 Run。
粒子池是有限资源，重复任务应提供足够预算；提前耗尽明确记为失败。

当前仅支持立即出水；`delay_simulation_s` 可省略或为 0，非零值在配置阶段拒绝。
状态读取和物理服务提交存在正常的步间调度间隔，不承诺触发快照和第一批粒子具有相同时间戳。

## 已完成验证与边界

基于实际安装的 wheel，137 项触发框架及组件产物测试、65 项官方 Model 接口测试通过；
Ruff 与依赖一致性检查通过。另有 1 项既有 configured-SDK 适配器测试因未安装可选
`fastsim_model` SDK 未执行，不计入通过项；触发框架本身不依赖该 SDK。

官方 Core + Model 宿主的模拟后端并行测试通过：设备 action 活跃期间，模型控制继续推进 69 个物理 tick，
模型两个控制块均获准，零拒绝；机器人动作结束后设备 action 仍可独立完成。

原有功能的隔离性审查见[差异回归报告](validation/reactive-isolation-20261111.json)：
298 个原有 Python 文件逐字节未变，未配置新插件的任务编译出相同执行计划；
独立进程禁止导入 reactive 模块时，普通 Mission 仍完成既有生命周期验证。
7,996 个原有测试与官方原版的结果相同，零新增失败。两边同样存在既有失败与错误，未将它们计为通过。

官方代码组合上的完整物理回归尚未完成。运行在约 46.683 秒触发，最后观测到 50.267 秒；
检查时进程已不在且 FSR 未封口，终止原因尚未确认，不能确认完整 15 秒出水或整段物理轨迹通过。
该回归使用独立的轨迹输入测试驱动，通过官方插件控制 SPI 提交原 FSR 的机器人轨迹；
驱动不发射流体、不写入按钮状态，也不是生产部署依赖。官方 Application 直控接口的固定 1 秒心跳
曾在慢渲染时失败，本分支没有修改该接口。未运行真实模型权重，也未物理回归全部 1200 个布局。
