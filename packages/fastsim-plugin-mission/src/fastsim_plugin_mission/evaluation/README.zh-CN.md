# 通用在线评测与 FSR 假推理

通用实现位于本目录。任务、机器人、关节名、控制资源组、相机通道、FSR、源 YAML 和输出位置均来自配置或组件声明；代码不按数据集名称选择动作接口。

## 控制与评分

`model-adapter://fastsim/configured-sdk@0.1.0` 把配置授权的观测转成标准 SDK 推理请求，并把响应转成无控制权限的 `ControlIntentBatch`。只有既有 Model Host 负责授权、构造和提交控制。Model Host 会核验配置要求的观测没有超过该实例授权范围，投影必需通道，同时保留旧适配器行为。

`fsr_inputs.admit_controls()` 校验 FSR SHA256，读取选定终端分支的初始状态、控制轴、单位和观测元信息，并从机器人组件声明里求互不重叠的控制资源覆盖。当前 FSR 假推理支持单个机器人的关节位置命令；不支持的命令形式或缺失资源立即报错，不猜测轴顺序。其他机器人只需提供其组件声明和配置。

`python -m fastsim_plugin_mission.evaluation.fsr_policy policy.json --port 9027` 启动标准 SDK 假推理服务。根据当前新仿真的时间，返回 FSR 的后续关节命令。审计记录含新 Run ID、观测 ID、源 FSR 指纹、选中源时间和输出指纹。初始状态只在建世界时恢复一次；执行期间不恢复录制物体位置，不重放物理 attachment，不以参考标签决定成功。这是接口和轨迹重执行评测，不是学习模型自主性能；原录制使用物理辅助时，重执行结果可以与录制标签不同。

`typed_spec.compile_typed()` 从源 YAML 的 pick、物体目标与 detach/open 结构解析抓取、放置目标；中间控制动作不作为额外评分项。外部目标 JSON 必须提前缓存，多个目标作为候选集合，相对活动部件的目标每次由实测位姿转换。按钮等其他任务通过 YAML 显式原子规则补充；不会仅凭动作名字推断成功。也可直接配置任意数量的 `evaluation.atomic_tasks`，包括通用物理指标。

重复抓取使用源 YAML 声明的开合意图和实际关节开合划分尝试；前一次抓取、放置失败不会自动抹掉后一次的独立得分。按钮要求实测按压及回弹。评分只读新 Run 的 SceneQuery；控制器完成信号和参考标签都不是物理成功证据。

## 配置与运行

已有模型或假推理都走同一入口：`fastsim-mission-evaluate run batch.yaml`。断点恢复必须使用原批次、原配置，并显式传入 `--resume`。

批次使用 `fastsim-evaluation-batch/1`，必填 `project`、`output_directory`、非空 `episodes`。每条指定唯一 `id`、`run_yaml`、`source_yaml`、`duration_s`；必要时提供 `robot_manifests`、`initial_snapshot`、`fsr`。本地或 S3 输入可以使用 `{uri, local, sha256}`，本地缓存同样核对指纹。S3 凭据走运行环境，不写进配置或报告。

`source_yaml` 保留原始生产任务，`evaluation_yaml` 可单独提供 `atomic_tasks` 或已编译原子规格，避免把派生规则当成原始 YAML。两者的指纹与来源分别进入报告，原始任务副本、规则副本和最终规格分别保存在 `admission`。

`evaluation_mode: fsr_mock_inference` 标记假推理；默认 `model_inference`。假推理服务和批次应使用同一份配置，输出帧数与 Host 的 `horizon_frames` 必须一致。后台 `headless` 相机渲染可实时提供画面；冻结推理模式需要每个推理边界都有完整新观测，应配置相机采样周期与控制块长度对齐。物理频率、动作时间和渲染频率分别记录。

`cameras` 是任意名称到观测通道的映射，`capture_hz` 与实际相机采样率一致。`dashboard` 默认在 127.0.0.1:8766 提供实时页面，并在每条及批次结束自动生成完整页面 PNG 和离线 HTML；视频导出使用实际 RGB 和评分时间线。

### 通用接口配置示例

下面是 Model Host 的 `config.policy` 片段。示例名称仅表示配置值，适配器代码没有这些名称。`binding_role` 必须是该 Model 实例已授权的角色，资源组、控制器和命令空间必须来自机器人组件声明；轴顺序和单位由 Host 按声明核验。项目还需注册兼容 SDK 编码的传输组件，并通过 `config.transport` 选择它。

```yaml
policy:
  use: model-adapter://fastsim/configured-sdk@0.1.0
  config:
    required_channels:
      - sensors.overhead.rgb
      - robots.manipulator.slide_position
      - robots.manipulator.hinge_position
    instruction: sample-001
    targets:
      manipulator:
        binding_role: robot
        resource_group: arm
        controller_id: joint.passthrough@1
        command_space_id: joint.position@1
        space: joint.position
```

模型通过 SDK 返回 `target="manipulator"` 的动作。关节位置动作的 SDK `space` 为 `joint.position`；其他动作空间需与模型响应及控制器声明一致。`required_channels` 同时必须列在 Model 实例授权的观测配置中。相机数量、名称和机器人资源组均可以改变。

FSR 假推理准备顺序：

1. 下载 FSR 与它对应的生产 YAML、机器人组件和资产；核对清单 SHA256 与组件指纹。
2. 调用 `fsr_inputs.admit_controls(fsr, sha256, robot_manifest_dict, output_directory)`，取得初始快照、轴、单位、观测通道和不重叠资源组。
3. 用这些返回值生成运行 YAML 与假推理服务的 `samples` 配置。服务配置每个样本包含 `fsr`、`sha256`、`robot_entity_id`、`axes`、`initial_positions`、`physics_hz`、`horizon_frames`、`targets` 与 `audit`；每个目标声明 `axes` 和逐轴 `units`。样本键对应 SDK 观测的 `instruction`。服务不读取评分规则或参考标签。
4. 按源任务语义生成原子规格，或明确提供 `evaluation.atomic_tasks`。`compile_typed` 的便利解析器适用于线性 pick/对象目标/release 任务；其他动作、分支及多机器人控制需要显式配置或扩展对应解析器，不能声称自动支持任意 YAML。
5. 启动 SDK 服务，再运行批次。初始快照只在创建世界时恢复一次。源 FSR 的录制成功与新仿真成功分开记录。

最小批次结构如下，路径相对本配置文件解析。任务数量、相机数量和每条原子任务数量都不固定。

```yaml
schema: fastsim-evaluation-batch/1
evaluation_mode: fsr_mock_inference
project: project.yaml
output_directory: results/run-001
cameras:
  overview: sensors.overhead.rgb
capture_hz: 10
physics_hz: 60
video_fps: 10
export_video: true
dashboard:
  enabled: true
  port: 8766
  export_image: true
episodes:
  - id: sample-001
    source_yaml: inputs/original-run.yaml
    evaluation_yaml: inputs/atomic-rules.yaml
    run_yaml: inputs/model-run.yaml
    robot_manifests:
      robots.manipulator: inputs/robot.yaml
    initial_snapshot: inputs/snapshot.json
    duration_s: 300
```

安装时，假推理使用 `evaluation-mock` 可选依赖，视频使用 `evaluation-video`，页面图片使用 `evaluation-dashboard`；页面图片还需要可用的 Chromium/Chrome。FSR 1.3 输入需要兼容该格式的 recording-format 读取器（本接口要求至少 0.3.6），应在部署环境中固定实际代码版本。仿真后端、组件注册表、SDK 传输和资产仍按项目配置提供。

## 输出与判定

每条：原始任务、原子规则、实际运行配置、评分 JSON、物理证据、实时 RGB、页面 PNG/HTML、带评分视频及视频审计。整批：summary.json、逐条与逐原子 CSV、报告、汇总图和拼接视频。源码指纹写入批次清单；已入批期间不得修改评测源码。

单条总分是本条所有原子任务得分的平均；单条成功要求所有原子任务达标，且无控制器执行失败或仿真超时。单条最多300秒仿真。控制器失败/超时时已完成原子任务锁存，其他项按实际已有得分结算；系统或证据异常保留未知。

每个原子任务及整条任务都有自己的有效结算分母，实时更新平均分和成功率。可选 `task_family`/`group` 与 `expected_success` 仅用于分组统计和参考标签对照；不进入物理评分。
