# Blueprint 原生验收环境同步报告

[English](blueprint-native-environment.md) | [简体中文](blueprint-native-environment.zh-CN.md)

状态：环境同步和安装验证已完成，三组直接 JointMotion 原生物理验收已通过。
证明范围见[验收报告](blueprint-native-acceptance.zh-CN.md)。checkpoint 仍暂缓。

## 授权与执行结果

用户在收到本报告后授权同步，并明确允许撤回本地改动。执行范围限定为本次同步的
`UniRoboSim-isaaclab`：撤回下文列出的两个文件修改，再仅快进到 `63a14b1`。
后端工作区现已干净；Mission 和其他仓库的现有改动保留。下文“保留后端修改”是
原申请方案，已由这次授权替代。

已在 `isaac6` 中依次完成 UniRoboSim、UniRoboSim-isaaclab、FastSim 的 editable
重装。安装版本分别为 `0.10.5`、`0.10.18`、`0.1.0a37`，均与各自 pyproject
一致，导入路径均指向当前工作区。Isaac Lab entry point 的 distribution、版本和
value 与 FastSim 冻结元数据一致；`python -m pip check` 返回
`No broken requirements found.`。环境校验通过不代表物理验收已通过。

## 已核对的阻断

2026-09-05 获取九个已检出的第一方仓库的 origin 引用后，确认：

- FastSim 工作区干净，`main` 与 `origin/main` 一致，HEAD 为
  `16d27babf5014fc4edf35d01f252a7f1b4c252dc`。其公开 Isaac Lab alias
  冻结 `unirobosim-isaaclab==0.10.18`。
- 后端源码与 `isaac6` 中的安装版本均为 `0.10.17`。本地 HEAD 为
  `bd1c5518cf0585814b1ad21088da1c69ad8b9d07`，落后 origin/main 两个提交。
- origin/main 已提供真实的 `0.10.18` 源码，HEAD 为
  `63a14b1383b3614c83b96ba57aea6ae011ba24f6`。无需伪造版本或改写 Core 冻结值。
- 后端工作区存在用户已有的 `native_planning.py` 与
  `test_composite_planning_helpers.py` 修改。两个待同步提交均不修改这两个文件，
  但工作区不是干净状态，仍需按协作协议另行授权更新。

现有公开 Run 入口在 prepare 阶段拒绝上述版本不一致。再次安装本地 0.10.17
不能修复，编译测试或浏览器测试也不能替代原生验收。

## 所需的最小操作

1. 再次核对后端工作区与上述提交，确认原有修改未变且仍不与远端更新重叠。
2. 仅对 `UniRoboSim-isaaclab` 执行 `git merge --ff-only origin/main`，保留已有
   未提交修改。不暂存、不提交、不变基、不切换分支、不强制重置。若不能快进或
   发现新的重叠，停止同步并报告。
3. 按协议顺序，在 `isaac6` 中对当前工作区的 `UniRoboSim`、
   `UniRoboSim-isaaclab`、`fastsim` 执行 editable 重装。
4. 核对三个 distribution 的版本与各自 pyproject 一致、导入路径指向当前工作区，
   并确认 `unirobosim.backends` 中的 Isaac Lab entry point 的 distribution、
   version、value 与 Core 冻结元数据一致；执行 `python -m pip check`。
5. 通过公开 prepare 接口采集真实 SceneCatalog，将原生验收配置中的 joint ID
   显式绑定到实际权威身份，然后执行单机器人多部位、多机器人和协调组验收。

所有 Python、安装和验证命令均使用 `conda run -n isaac6 ...`。本报告不申请修改
Core、UniRoboSim 或后端的功能实现，也不申请丢弃任何现有改动。

## 兼容性与风险

待同步的两个提交是 `f278440`（小世界 GPU 分区调度）和 `63a14b1`
（balanced runtime physics profile）。它们包含实际配置与物理运行行为更新，
不是只修改版本号。同步后需要重新执行原生能力探测和本次物理验收；不能沿用
0.10.17 的运行结果来证明 0.10.18。

原申请方案保留后端规划修改；实际执行按后续授权撤回这两处修改，后端对应干净的
0.10.18 远端源码。若 editable 重装发现其他第一方安装包仍钉住旧版本，列出冲突，
不忽略依赖，也不自行扩大安装范围。

其余仓库本次仅获取和检查引用。Navigation、Plugins、Demo 均有既有修改；Studio
当前分支没有 upstream。没有对这些仓库执行合并或源码更新。

## 已评估的替代方案

- 保持现状：可继续上层功能与确定性测试，原生验收仍不能启动。
- 重装当前后端：仍为 0.10.17，与冻结值不一致。
- 改冻结值、伪造安装版本或绕过准入：不接受，会掩盖真实的版本契约。
- 暂存或覆盖用户改动后更新：没有必要，也不在本次申请范围内。

建议采用上述只快进同步与环境校验流程。checkpoint 继续保持暂缓。
