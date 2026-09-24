# Mission Action 状态评测（PDF 基线）

本实现基于 FastSim-Plugins `049d0f711f4cec57808a4098039598cbb50b8cfa`，只读评测与模型控制同时工作。`plugins.mission_evaluation` 是 YAML **实例名**；`use: plugin://fastsim/mission-evaluation@0.1.24` 是组件身份。模型插件持有控制权，Mission 只通过 `scene.query` 读取状态，不发送动作。上游沿用一份 `scenario.behavior.task`，无需再写对象绑定表。

## 启用

```yaml
scenario:
  evaluation:
    schema: mission-evaluation/2
    metrics: {}
  behavior:
    task:  # 现有 mission-blueprint/3 Action 图
      schema: mission-blueprint/3
      name: task
      entry: pick
      pick:
        kind: action
        action: {type: pick, robot: g2, ee: right_gripper_center, solver_profile: arm, gripper: {open: {gripper_joint: 0.0}, close: {gripper_joint: -0.7}}, pose: {name: world_to_ee, pose: {source: inline, frame: object, object: fruit, data: [{name: grasp, position: [0, 0, 0], quaternion: [1, 0, 0, 0]}]}, trans: []}}
plugins:
  model:
    use: plugin://fastsim/model@0.2.10
    # 按 PDF 设置模型服务与控制绑定
  mission_evaluation:
    use: plugin://fastsim/mission-evaluation@0.1.24
    bindings: {g2: g2}
    config:
      blueprint:
        control_enabled: false
        artifact_directory: /path/to/evaluation-runs
      action_evaluation:
        poll_s: 0.02
```

上面是字段示意；实际可运行的 1e YAML 在隔离目录 `config/1e/run-model-action-evaluation.yaml`。`physical_grasp_assist` 只用于参考策略链路验证，通用评测不依赖它。

## 判定与评分

每个 Action 图节点单独计分；依赖节点完成后才激活下游节点，AND 等待全部输入，choice 未选中分支标记 skipped。完成只由物理状态决定，不采用模型命令、规划成功、控制器 done 或视频时间。除 place 外，目标状态满足为 100；运行中未满足保持 active；正常评测窗口结束且证据有效为 0；缺证据为 UNKNOWN。中断时保留已经完成的分数，未完成节点标记 interrupted/unknown，完整总分为 null。`observed_average` 是已评部分平均值，不能当作完整总分。

| 基线实际入口 | 依据 | 边界/限制 |
| --- | --- | --- |
| `pick` | 抓取目标末端位姿，再检查夹爪关节闭合 | 不使用后续抬升；`acquire` 只在旧动作序列实际展开为 Motion 时按子 Motion 检查 |
| `move`、`insert`、`retreat` | 解析后的目标位姿与实际末端或被操作物体位姿 | `trans.from_object` 指定被操作对象；目标 `pose.object` 是参考对象。EE/robot 相对目标在动作首次观测时固定 |
| `navigate` 或 `custom` navigation Motion | 机器人根位姿或嵌入底盘关节到 YAML 目标 XY/朝向 | 不看杯子进入哪个区域 |
| `move_to_joint_state`、`grasp`、`release` 或 `custom` joints Motion | 实际关节位置到目标 | 不能由闭爪推断物体已抓住；执行时临选的 `goalset` 未记录候选则 UNKNOWN |
| `place` | 被放对象到目标距离，且随后夹爪达到打开目标 | 距离 ≤2/4/6/8/10 cm 得 100/80/60/40/20，其余 0；以上阈值来自既有 1e 评分。当前完成窗口为 10 cm |
| `click` | 唯一可确定的按钮棱柱关节按入位移 ≥0.2 mm，且开始回弹 ≥0.05 mm | 读取按钮自身关节；多个候选或缺状态 UNKNOWN。阈值可由 `action_evaluation` 配置 |
| `revolute` 或 `custom` revolute Motion | 对应门关节角度到目标 | 使用 YAML 指定对象/关节 |
| `custom` physical attachment Motion | 实际附件关系 | 纯辅助节点不计总分 |
| `custom` curobo attachment Motion | 规划器附件状态不可当成物理抓取 | 纯辅助节点不计总分 |
| `custom` fluid Motion | 当前液量或设备状态不可读 | UNKNOWN，不拿手臂倾斜代替 |

PDF 当前 Blueprint 作者入口实际接受 `move`、`navigate`、`move_to_joint_state`、`retreat`、`pick`、`place`、`pick_and_place`、`revolute`、`insert`、`click`、`grasp`、`release`、`custom`；`custom` 可直接展开 7 类 Motion。旧 `ActionType` 枚举另外含 `safe_release`、`acquire`、`push`、`pull`、`twist`、`pour`、`fill` 等，但**不能仅凭枚举声称它们能通过 PDF Blueprint 作者入口**。遇到当前编译器不接受的节点，配置验证明确失败；不会静默改套别的评分。组合节点按内部 Motion 顺序验证，对外只算一次。

特别注意：现有 1e 示例的按按钮节点 `press-coffee-button-03` 原本写成 `type: move` 且目标是世界系末端位姿，因此动作图报告只能证明末端到位，**不能宣称按钮真实按入**。要用通用按钮规则，任务节点须按现有 `click` 语义给出可唯一定位按钮的 object_link 目标；或者沿用已有独立的按钮物理状态指标，不能从节点名字猜测。

## 产物与复算

每个 Run 的目录为 `<artifact_directory>/<run_id>/`：

- `action-evaluation.json`：节点状态、绑定、物理证据、完成时间、分数、覆盖率与总分。
- `action-evaluation-report.md`：人读报告。
- `action-evaluation-live.json`：运行中的当前节点及已完成节点；仅当有进展时原子更新。
- `action-state-snapshots.jsonl` 与 `action-scene-catalog.json`：在线实际读取的状态，供同源离线复算。

同源离线复算：

```bash
python -m fastsim_plugin_mission.evaluation.offline_actions \
  /path/to/evaluation-runs/<run-id> \
  --format snapshots --yaml /path/to/run.yaml --output /path/to/offline.json
```

视频导出仅读取上述报告与同一次 Run 的 FSR RGB 流，按仿真时间戳叠加；不参与判定或打分：

```bash
python -m fastsim_plugin_mission.evaluation.action_video \
  /path/to/run.fsr /path/to/action-evaluation.json --output /path/to/evaluation.mp4
```

原始 1e native physics 轨迹可用 `--format native` 离线复算，但采样源不同，不能用来证明与某次在线 Run 逐帧一致。进程被 SIGKILL 或机器断电时，已写入的快照文件可能保留，JSON 最终报告不能保证生成；需要对 Run 目录执行独立恢复。PDF Core 旧 CLI 结果对某些模型/插件失败只给 `ok=false`，无法可靠细分原因时写 `RUN_FAILED_UNATTRIBUTED`，不得归咎模型。
