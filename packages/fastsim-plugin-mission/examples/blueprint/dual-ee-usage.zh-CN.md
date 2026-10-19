# 双末端联合规划用法

[English](dual-ee-usage.md) | [简体中文](dual-ee-usage.zh-CN.md)

本接口让同一机器人的两个或更多末端，在一次 cuRobo 规划中共同满足目标，生成一条关节轨迹并一次提交控制。本文对应 [FastSim-Plugins 的 main 分支源码](https://github.com/FastSim-Benchmark/FastSim-Plugins/tree/main/packages/fastsim-plugin-mission)，当前 Mission 源码版本为 `0.1.27`；这不表示该版本已经发布到 PyPI。请使用包含本接口实现的源码提交。

## 从 main 安装源码

先按项目安装说明在 `isaac6` 中准备兼容的 FastSim、Isaac Lab 和项目 cuRobo fork；以下命令只安装本仓库的 Producer Kit 与 Mission。不要用其他来源的同名 cuRobo 包替代项目 fork。

在准备存放仓库的目录执行：

```bash
conda run -n isaac6 git clone --branch main https://github.com/FastSim-Benchmark/FastSim-Plugins.git
conda run -n isaac6 python -m pip install -e FastSim-Plugins/packages/fastsim-control-producer-kit -e FastSim-Plugins/packages/fastsim-plugin-mission
conda run -n isaac6 python -c "import importlib.metadata as m; import fastsim_plugin_mission as mission; print(m.version('fastsim-plugin-mission')); print(mission.__file__)"
```

已有 main 检出时可跳过 clone，并把安装命令中的相对目录换成该检出位置。安装后版本应为 `0.1.27`，导入位置应指向所用检出的 `packages/fastsim-plugin-mission/src`。安装源码不包含场景、机器人资产、OSS 核验或完整 Run 配置。

## 运行前提

- 现有 Run 已声明机器人、场景、Mission 插件以及完整的 `fastsim-robot/2` 模型。模型包含全机独立关节，`plugins.mission.config.robots.g2.tool_frames` 包含下面使用的左右末端名称。
- `solver_profile: curobo` 必须指向该机器人已有的 cuRobo solver 配置；这里的 `g2`、`curobo` 和末端名称应替换为实际 Run 中的名称。一个 Motion 只选择一份 profile，双臂关节必须在这份 profile 的 `motion.lock_joints` 中保持可动。
- 底座、腰和躯干等两条链共享的关节，在全机配置向量 `q` 中各出现一次。两手目标共同约束这一个 `q`，不会先各算一条手臂轨迹再拼接。共享关节解锁后可参与联合求解；锁定后保持本次规划捕获的位置。锁臂关节不等于在底座移动时固定手的世界位姿。
- `motion.lock_joints` 和 Action/Motion 的 `constraints` 最终形成一份全局锁与限速配置；Motion 覆盖 Action，显式约束覆盖 profile 默认值。解锁共享关节时应核对控制授权和物理限制。两个独立 Action 若申请相同物理关节，会等待资源，不会同时写入不同目标。
- 实际运行必须先完成项目规定的 OSS 前置核验：以本机已配置凭据直连本次所用的桶和对象，核对清单、对象版本、SHA-256、本地副本及依赖引用。失败时停止；本文不包含凭据，也不替代该核验。

机器人配置细节见[完整模型接口](../../docs/interfaces/fixed-model.zh-CN.md)和[机器人配置](../../docs/reference/robot-configuration.zh-CN.md)。

## 标准 move Action

下面是完整、可解析的 `mission-blueprint/3` 蓝图，坐标仅为示例。`position` 使用米，`quaternion` 按 `[w, x, y, z]` 排列；`frame: world` 表示世界坐标。请按实际模型、初始姿态和场景替换为可达目标。

```yaml
schema: mission-blueprint/3
name: dual-ee-move
entry: move_both
move_both:
  kind: action
  action:
    type: move
    robot: g2
    solver_profile: curobo
    targets:
      left_gripper_center:
        name: world_to_left_gripper_center
        pose:
          source: inline
          frame: world
          data:
            - name: left-goal
              position: [0.55, 0.25, 1.0]
              quaternion: [1.0, 0.0, 0.0, 0.0]
        trans: []
      right_gripper_center:
        name: world_to_right_gripper_center
        pose:
          source: inline
          frame: world
          data:
            - name: right-goal
              position: [0.55, -0.25, 1.0]
              quaternion: [1.0, 0.0, 0.0, 0.0]
        trans: []
```

把整个蓝图映射放入**已有完整 Run** 的 `scenario.behavior.task`。此蓝图自身不是包含机器人资产与插件配置的 Run 文件。仓库同时提供等价片段 [dual-ee-move.yaml](dual-ee-move.yaml)。从 Mission 包目录可做离线检查：

```bash
conda run -n isaac6 python -m fastsim_plugin_mission.blueprint.cli validate examples/blueprint/dual-ee-move.yaml --json
```

完成机器人资产、OSS 核验、solver 配置和控制授权准备后，运行合并后的 Run 文件：

```bash
conda run -n isaac6 fastsim run run.yaml
```

结构检查不证明目标可达、无碰撞或物理任务成功。

## custom Action 中的 multi_pose

需要在同一 Action 中安排其他顺序 Motion 时，可采用以下完整蓝图。`kind: multi_pose` 位于 custom Action 的 `motions` 中，仍只发起一次双末端联合规划。

```yaml
schema: mission-blueprint/3
name: dual-ee-custom
entry: move_both
move_both:
  kind: action
  action:
    type: custom
    robot: g2
    motions:
      - name: move_both
        kind: multi_pose
        robot: g2
        solver_profile: curobo
        targets:
          left_gripper_center:
            name: world_to_left_gripper_center
            pose:
              source: inline
              frame: world
              data:
                - name: left-goal
                  position: [0.55, 0.25, 1.0]
                  quaternion: [1.0, 0.0, 0.0, 0.0]
            trans: []
          right_gripper_center:
            name: world_to_right_gripper_center
            pose:
              source: inline
              frame: world
              data:
                - name: right-goal
                  position: [0.55, -0.25, 1.0]
                  quaternion: [1.0, 0.0, 0.0, 0.0]
            trans: []
```

## 目标与能力边界

- `targets` 至少包含两个已声明的末端，每个末端最终只能产生一个确定目标。原有单目标 `ee` + `pose` / `target` 写法保持兼容；同一请求不能混用单目标字段与 `targets`。
- 原生 MissionPlugin 可在同一次捕获中解析 `world`、`robot`、`ee`、`object` 和 `object_link` 参考，以及确定的常量或查询变换。local/remote pose 来源会在 admission 时冻结；每个末端仍必须恰好有一个候选。
- 多末端 Motion 拒绝采样变换，包括 `samples: 1`；也不接受 `hold_axis`、`withdrawal` 或边界碰撞选项。需要这些行为时不能通过拆成两个独立单臂请求冒充联合规划。
- 两手终点必须共同满足；它不保证整个运动过程中两手相对位姿不变，也不提供插入过程、接触力或闭链约束。多个独立持物的碰撞支持不在本接口范围内，现有单 payload 限制仍然存在。
- 任一目标不完整、规划失败或取消时，不会提交另一只手的部分轨迹。完成检查从同一个新鲜捕获读取全部目标末端。
- 保留的同步 Task runtime 仅接通无 `trans` 的 world 目标；动态参考和变换要求使用上述原生 Run 路径。保留的旧异步 Task runtime 会明确拒绝多末端 Motion。

## 已运行验证

Mission `0.1.27` 源码的完整测试结果为 **6,405 passed、2 failed、41 skipped**。两个失败来自缺少 `fastsim_model` 模块；这不是全量测试全绿。跳过项目包括部分真实后端、资产和 CUDA 集成。

另外，原生 cuRobo 的合成共享父关节回归测试为 **1 passed，7.69 秒**：两条分支共享同一个父关节，验证完整 `q`、联合末端目标、输出轨迹以及冲突目标整体拒绝。这是合成模型的数值验证，**不是 G2 场景的物理双臂验收**。接口测试还覆盖一次联合请求与控制提交、锁定冲突、失败不部分执行、取消及双末端同捕获完成检查。

示例蓝图离线编译、131 个变更 Python 文件的 Ruff 检查及 `0.1.27` wheel 构建均通过。全包 Ruff 仍有 67 个问题，严格 mypy 仍有 892 个错误。仓库根契约测试为 **45 passed、11 failed、1 skipped**，失败涉及旧版本与 CLI 断言、配置受信路径及扫描忽略的依赖目录；这些检查未全绿。

本次验证直接读取当前源码；`isaac6` 中已有 Mission 安装元数据仍为 `0.1.26`，未重装环境。使用本版原生 Run 前应按上述安装步骤刷新到 `0.1.27`，再核查插件版本与导入路径。
