# 持物开门碰撞豁免与 30 Hz 验证（2026-11-05）

本次更新在 `codex/door-lead-calibration-20261105` 原分支上增加 Motion 级别的
机器人／指定物体碰撞豁免。实现位于 `fastsim-plugin-mission`；核心 QP 库未修改。
本地其他未发布的自适应参考与工作区调参实验没有并入主源码。

## 配置

在已有 `revolute_door` Motion 中，与 `door`、`contact` 同级添加：

```yaml
robot_collision_exempt_objects: [held_box]
```

`held_box` 是场景物体别名。对于 `scene.objects` 物体，还需向已有
`plugins.mission.access` 合入以下字段，保留原来的服务、控制与观测授权：

```yaml
planning:
  expected_motion_entities: [objects.held_box]
```

该配置只豁免指定物体与机器人的 QP 碰撞检查。下一 Motion 省略或清空列表即恢复。
机器人自碰撞、门和其他物体继续执行原有检查；物体没有从捕获中删除。
此选项不生成抓取、不改变物理接触过滤、不自动检测掉落，也不新增物体对环境的
主动避障模型。完整约束见
[Motion 配置说明](../../packages/fastsim-plugin-mission/docs/reference/revolute-door-motion.zh-CN.md)。

30 Hz 试验只将成功基线的 `runtime.control_hz` 从 60 改为 30；
`physics_hz=60`、QP `dt=0.1`、相机采样 15 Hz、初始状态、夹爪指令、碰撞配置、
门角目标及其他参数均保持不变。这不是把 QP 的积分步长改为 `1/30`。

## 实测与复现范围

- 右手预固定一个 0.08 kg、关闭重力的测试盒，左手抓住冰箱把手开门。
  视频和测试从预先持物状态开始，不包含抓取测试盒的过程。
- 前两轮本地 30 Hz 测试均由 `mission.completed` 确认成功，最终门角
  分别为 57.1136°、57.1565°；目标为 57.2958°，满足原有完成容差。
  最后抓握误差分别为 0.707 mm、0.734 mm。
- 整理后的上传分支通过 `PYTHONPATH` 明确加载其源码，以完全相同的 30 Hz 配置
  另跑一轮实际物理仿真，也由 `mission.completed` 确认成功。完整指标记录于
  `results.json` 的 `upload_branch_integration_trial`。
- 60 Hz 行是此前的一次成功基线，不代表所有 60 Hz 运行均成功；此前部分复跑
  发生过把手接触丢失。两次 30 Hz 成功不能证明总体可靠性优于 60 Hz。
- `results.json` 保存实测指标与原始 FSR 的 SHA-256；
  `source-manifest.json` 区分本地试验源码与上传分支源码，保留移植边界。
- `run-control30.authored.yaml` 和 `solvers/` 为实际配置快照。60 Hz 对照只需恢复
  `runtime.control_hz: 60`。它们依赖外部的 G2、冰箱、测试盒组件注册表与机器人资产；
  机器人配置保留了原机器的 URDF 路径。这里没有打包这些资产、注册表、视频或原始 FSR，
  因此此目录不是开箱即用的独立仿真工程。

## 分支验证

在上传分支工作区运行以下测试，验证配置往返、别名约束、实体资源绑定、场景重校验、
真实 QP 中的碰撞豁免以及下一 Motion 恢复碰撞检查：

```bash
python -m pytest \
  packages/fastsim-plugin-mission/tests/task/test_revolute_door_motion.py \
  packages/fastsim-plugin-mission/tests/plugin/test_wholebody_geometry.py \
  packages/fastsim-plugin-mission/tests/plugin/test_revolute_door_pose.py \
  packages/fastsim-plugin-mission/tests/plugin/test_revolute_door_runtime.py -q
```

需将 `packages/fastsim-plugin-mission/src` 放在当前环境的 `PYTHONPATH` 首位，
确保测试加载上传分支而非其他 editable 安装。结果为 **253 通过，14 失败**。
当前环境缺少可选的 `fastsim-kinematics>=0.1.3`，这 14 个串行换手相关用例均
因此失败；这不是完整测试集全绿的声明。
