# 状态触发模块：分支交付说明

本分支在官方 FastSim-Plugins 基线 `271374daf428cd92143a88e3cd26a7e8c82f5943` 上，
仅修改 `packages/fastsim-plugin-mission`。交付通用判定、触发、并行执行框架和即时/延迟出水示例。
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
最新快照无需覆盖每个物理 tick；相邻有效样本的仿真时间间隔默认不超过 0.25 秒。
超长采样间隔或缺失测量会重新等待松开，连续 tick 判定仍要求实际相邻的物理 tick。
出水期间再次按下拒绝且不排队。动作保持忙碌直至原生发射器完成 15 仿真秒、75 ml 的发射。
不设置规则 guard 或执行 timeout，松开不会取消已经开始的出水。仿真调度端应在动作完成后再结束 Run。
粒子池是有限资源，重复任务应提供足够预算；提前耗尽明确记为失败。

默认即时示例保持不变；`action.delay_simulation_s` 可省略或为 0。
需要延迟时，采用另存的 [3.3 秒配置片段](../examples/reactive/coffee-machine-delayed-3p3.yaml)。
这是通用动作宿主按 SceneQuery 仿真时间等待后放行，延迟期间也保持忙碌，重复按压拒绝且不排队。
仿真暂停时不倒计时，取消等待不会创建出水器。开始出水后仍完整持续 15 仿真秒。
官方服务没有未来 tick 预约参数；3.3 秒是提交前的最短仿真等待，
第一批粒子的实际间隔还包含状态采样与物理提交调度，不能声明精确等于 3.3 秒。

## 已完成验证与边界

基于实际安装的 wheel，192 项触发框架、隔离性及组件产物测试、65 项官方 Model 接口测试通过；
新增模块的 Ruff 与依赖一致性检查通过。另有 1 项既有 configured-SDK 适配器测试因未安装可选
`fastsim_model` SDK 未执行，不计入通过项；触发框架本身不依赖该 SDK。

官方 Core + Model 宿主的模拟后端并行测试通过：设备 action 活跃期间，模型控制继续推进 69 个物理 tick，
模型两个控制块均获准，零拒绝；机器人动作结束后设备 action 仍可独立完成。

原有功能的隔离性审查见[差异回归报告](validation/reactive-isolation-20261111.json)：
298 个原有 Python 文件逐字节未变，未配置新插件的任务编译出相同执行计划；
独立进程禁止导入 reactive 模块时，普通 Mission 仍完成既有生命周期验证。
7,996 个原有测试与官方原版的结果相同，零新增失败。两边同样存在既有失败与错误，未将它们计为通过。

官方代码组合上的[完整立即出水物理回归](validation/reactive-native-immediate-20261111.json)已通过。
使用官方 `headless-physics` 模式，60 Hz 物理、30 Hz 控制与状态记录；没有可视化窗口。
27 段原始机器人轨迹全部成功，控制帧逐项一致，记录至 107.867 仿真秒。
按钮在 46.700 秒触发一次，第一批粒子在 46.733 秒出现；901 个连续发射 tick 跨度为 15.0 秒，
合计 4800 粒子、75 ml。按钮松开后发射继续，实际粒子位置进入场景；最终任务与资源均空闲。

3.3 秒延迟配置的[完整物理回归](validation/reactive-native-delayed-3p3-20261111.json)也已通过。
触发时间 46.700000 秒，仿真等待截止 50.000000 秒，
有效快照放行时间 50.000000 秒；第一批粒子在 50.033333 秒出现，
实测按钮到粒子间隔 3.333333 秒。超过 3.3 秒的 0.033333 秒来自正常物理提交调度，
不声称第一批粒子精确延迟 3.3 秒。发射仍跨完整 15 秒、4800 粒子、75 ml，27 段机器人轨迹全部成功，最终设备空闲。

轨迹测试驱动通过官方插件控制 SPI 提交原 FSR 的机器人轨迹，不发射流体、不写入按钮状态，
也不是生产部署依赖。真实模型权重推理与其余布局由生产方继续验收。

## 已发布普通任务的验证快照

[普通任务原生回归证据](validation/reactive-production-noninterference-20261112.json)
记录了提交 PR 时的验证覆盖。1b 的一个已发布代表任务在官方原版与本分支独立安装环境中均完成原生物理执行：
8 个 action、11 个 motion、7 个控制块全部成功，FSR 完整性校验通过。
两侧执行计划、动作顺序与结果、控制结果状态计数一致，未导入 reactive、未产生触发事件或流体发射。
独立 GPU 规划的数值轨迹及耗时可以不同，不将本结果解释为逐帧物理一致。

1a / 1b / 1c / 1d 四个代表配置均已完成原版与本分支的编译计划一致性检查；
共 4,800 份发布 YAML 的静态清点未发现触发插件选用。这不是 4,800 次物理运行。
截至本次证据快照，1a 完整原生对照尚未完成：首次官方原版运行触及外部测试脚本 1,800 秒墙钟上限，未计为通过；
后续脚本预算已放宽到 7,200 秒，提交版已开始启动。1c / 1d 原生运行尚在队列中，均未计为通过。
原发布 YAML 未修改；测试副本统一将 Mission 旧版本引用改为 `0.1.48`，展开规划资产路径，并启用 30 Hz 状态记录。
旧版本锁不能直接代表本分支的安装结果，部署时须刷新索引并重新生成锁。

## 复现实验配置

更换分支提交后，刷新安装后的 Mission 索引并重新生成 Run lock。
流体资产使用原生产咖啡出水口；本次粒子间距为 0.0025 m，粒子池 40000，
黏度 5000 Pa·s、表面张力 0.072 N/m。每次完整出水消耗 4800 粒子，可支持 8 次完整发射。
验证启动器使用官方后端支持的以下流体参数，复现外观与物理效果时一并配置：

```bash
export UNIROBOSIM_ISAACLAB_FLUID_RENDER_MODE=isosurface
export UNIROBOSIM_ISAACLAB_FLUID_MAX_VELOCITY=2
export UNIROBOSIM_ISAACLAB_FLUID_MAX_DEPENETRATION_VELOCITY=1
export UNIROBOSIM_ISAACLAB_FLUID_DAMPING=10
export UNIROBOSIM_ISAACLAB_FLUID_COHESION=0
export UNIROBOSIM_ISAACLAB_FLUID_ADHESION=0
export UNIROBOSIM_ISAACLAB_FLUID_FRICTION=0.2
export UNIROBOSIM_ISAACLAB_FLUID_CFL=1
```

这些是场景与后端配置，不需要修改官方平台代码。
