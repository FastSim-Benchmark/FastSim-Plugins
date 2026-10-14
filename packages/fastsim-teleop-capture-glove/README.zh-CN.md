# Capture Glove 遥操

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-teleop-capture-glove` 0.1.0 将手套只读 USB CDC/POSIX 串口输入接到现有
FastSim Teleop Host。Driver 和 Mapping 只使用公开的 Teleop、Control Source SPI，
不接触仿真器句柄或控制 session，也不向实物手套发送命令。

```text
USB CDC → 有界 ASCII CSV 解析 → 标定后的设备角度
        → DeviceFrame → Teleop Host → 绝对关节 intent
        → Producer Kit → FastSim 控制 → Isaac Lab 实时窗口
```

串口与控制链路已使用真实 POSIX 伪终端、实际 Teleop Host 和 Core 公共执行器测试。
本机原生烟测还将原始 29 关节资产的显示副本接入 Isaac Lab/RTX：8° 合成目标进入
1° 跟踪误差范围，并成功回放日志中的前 100 条 MAG 角度，通过公开相机接口取得 RGB。
修后的原生烟测使用人工标定、约 100 Hz 伪终端输入、20 Hz 最新姿态投递与 150 ms
watchdog，公开控制审计和关节观察均通过。未使用实物串口；实物对应关系、渲染帧率和
设备到画面的延迟仍需实机验收。

Core 需支持编译计划中的 `configuration-lock/1` 可选字段。配置来源经过严格校验，
但不授予控制权限；权限仍由既有控制契约决定。本包不删除编译字段或绕过控制授权。

## 环境与安装

使用现有 `isaac6`，其中应已有 FastSim、Isaac Lab 后端、`fastsim-plugin-teleop`
0.2.8，以及 `pyproject.toml` 中的三个 SPI 包。Driver 使用 POSIX 标准库，无需
pyserial 或厂商 SDK；非 POSIX 系统及不支持的波特率会明确报错。场景准备还需仿真器
环境已有的 OpenUSD SDK。

在 FastSim-Plugins 仓库中，获得环境变更授权后安装：

```bash
conda run -n isaac6 python -m pip install --no-build-isolation -e packages/fastsim-teleop-capture-glove
```

包提供 `fastsim.teleop_drivers`、`fastsim.teleop_mappings` 和 `fastsim.components`
entry point，由现有 Host 发现和核验选中的组件。原生启动仍要求 Core 的配置编译与
控制授权契约一致。

## 协议与标定

输入是 ASCII CSV，支持 LF/CRLF，以及任意拆包、粘包。

- `MAG`：时间戳与 28 个有限编码器角度，范围 `[0,360]` 度。顺序为 Thumb1–5、
  Index1–5、Middle1–5、Ring1–5、Pinky1–4、Wrist1–4。五指均从指尖向手掌编号 1–5，
  MAG 仅提供 Pinky1–4。不完整 MAG 整包拒绝并计数，
  不刷新关节控制的新鲜度。
- `IMU`：时间戳与六个原始值，不推断单位换算或积分为世界位姿。旧协议的微单位整数
  与此次小数日志不同，换算前需确认固件元数据。
- `FOR`：五组 Fn、Ft、方向；保留空方向和整指三项全空的位置。有效方向为 `[0,360]`
  的整数。力和方向不被当成使能信号。

未知、错误和过长行都有可见计数，并在下一换行处恢复同步。串口超时不会把半包当作
整行；`ByteFramer.finalize()` 仅用于离线文件明确 EOF。

Driver 根据 **28 个显式配置的编码器零点**，输出 `axis.thumb1` 至 `axis.wrist4`
相对零点的最短有符号角差，单位度，范围 `[-180,180)`。Mapping 使用
`model_zero_rad + sign * radians(delta_degrees)` 计算绝对目标，按控制组顺序输出
完整 29 个关节，其中一个未观测关节必须显式配置。越界明确拒绝，不裁剪、不缩放，
也不从机器人上一姿态累加。标定行程应避开 ±180° 歧义；本 Mapping 不处理多圈编码器。

旧合成演示的 180° 零偏、统一 +1、同名对应、固定 `little_j5` 和 ±30° 限位均不属于
实物标定。CAD 零位也不一定是张手姿态。需逐通道确认机械关节、方向、编码器零点、
模型零位、显示范围及缺测关节的处理。

本设备的物理参考姿态已由操作者定义为完全伸直、没有弯曲。编码器在这个姿态下的
读数仍需确认；这一定义本身不表示所有原始读数或 CAD 装配偏移都为 0。

## 准备显示 Run

```bash
conda run -n isaac6 python -m fastsim_teleop_capture_glove.configure template \
  --usd /path/to/capture_glove.usdc --output calibration.json
```

模板采用操作者已确认的指尖到手掌编号：Thumb、Index、Middle、Ring 的
`axis.<finger>N` 对应 `<finger>_j(6-N)`；Pinky1–4 对应 `little_j5` 至 `little_j2`，
未观测关节为 `little_j1`。腕部通道保持同号对应。`joint_names` 与控制组顺序保留源 USD
遍历顺序，串口协议顺序也保持不变。

模板仍为 `confirmed=false`。方向、编码器零点、模型零位、限位及未观测关节的固定位置
继续留空；编号确认不能确定这些标定数值。核对设备、补全数值后才能把 `confirmed` 设为
true；未确认或不完整的标定会拒绝启动。

从设备配置取得 `GLOVE_PORT` 和 `GLOVE_BAUD` 后运行：

```bash
conda run -n isaac6 python -m fastsim_teleop_capture_glove.configure prepare \
  --usd /path/to/capture_glove.usdc --calibration calibration.json \
  --port "$GLOVE_PORT" --baud-rate "$GLOVE_BAUD" --output glove-live
conda run -n isaac6 fastsim config validate glove-live/run.yaml --json
conda run -n isaac6 fastsim config lock glove-live/run.yaml --output glove-live/run.lock --json
conda run --no-capture-output -n isaac6 fastsim run glove-live/run.yaml
```

工具保留源资产，另外生成显示 USD、机器人注册表、项目配置和可见 Isaac Lab Run。
项目显式加载机器人、Teleop Host 和本设备三个注册表，只信任对应目录，不扫描环境中
其他包的组件目录。Host 仍会核验已安装 Driver/Mapping 的分发元数据与能力摘要。
注册表路径由准备时的安装位置生成；移动项目或重装包后需重新准备。
显示副本采用显式标定范围和初始关节位置，关闭碰撞与重力，加入采用可视化估值增益的
加速度位置驱动，并在显示副本中移除源资产暂估的关节速度限制。这些改动用于显示，
不证明实物机械参数或物理安全。准备和配置验证成功不代表原生跟踪精度验收通过。
已有输出目录和标定文件不会被覆盖。

手套整体放在地面以上 0.3 m，避免默认地面遮挡原模型的负 Z 部分；这只是显示位置。
可见 Run 使用 Isaac Lab 原生窗口。当前公开配置不提供原生 viewport 自动取景，
首次运行需在窗口中选中手套并聚焦；实物姿态与画面的对应关系尚待验收。
原生 RGB 烟测中的默认 Dome 灯使浅色材质偏亮，当前 Run 配置未暴露其强度调节。

## 操作者使能与新鲜度

协议没有 deadman 字段。本适配器使用本地普通文件 `glove-live/enable` 作为显式的
**软件显示使能开关**：

```bash
set_glove_enable() {
  printf '%s\n' "$1" > glove-live/enable.next
  mv glove-live/enable.next glove-live/enable
}
set_glove_enable released
# 将设备保持在配置的参考姿态，等待 Host 进入 DISARMED。
set_glove_enable pressed
# 停止更新显示目标：
set_glove_enable released
```

原子替换使能文件，避免读取时遇到尚未写完的开关值。

初连、设备时间回退和 watchdog 后，都必须收到真实的零位/释放帧，再收到后续按下边沿。
不会伪造零位帧或自动按下。使能文件缺失、无效或不是普通文件时释放开关并记录诊断。
Host 检查全部 28 路零位差，因此每一路都必须满足配置中的零位容差。

Driver 持续解析约 100 Hz 的 MAG 输入，默认每秒最多投递 20 次最新关节目标。可选
`max_output_hz` 接受 `[1,1000]` 内有限值；prepare 显式设为 20。投递频率与串口输入、
渲染帧率分别计量，不承诺每条 100 Hz 记录都有独立控制更新或画面。配置高于 Host
消费能力的频率仍会触发原有队列溢出安全停控。CPU 可控对照中，每次更新的两次观察
各耗时 20 ms 时，100 Hz 投递复现了该停控，20 Hz 避免了同一过载；这证明该原因足以
触发现象，尚未证明此前原生 100 Hz 烟测失败的内部原因。

最新帧槽合并被替代的目标，不积压回放；额外只允许暂存一个真实释放边沿，避免快速
重新按下吞掉释放。释放边沿、新连接 epoch 与断连绕过普通节奏，持续释放帧仍按配置
频率投递。epoch 切换清除旧释放帧；释放帧过期时先返回读取超时，再允许读取更新的
按下帧，不合成零位或释放。总读取期限包含节奏等待，取消会移除计时器，丢弃过期帧
时不改写捕获时间。本机单调接收时间决定新鲜度，不假定 IMU/MAG 设备时钟同步。重复 MAG 时间戳
计数并丢弃，时间回退进入新 connection epoch。IMU/FOR 不刷新 MAG 新鲜度。

拔线会产生断开帧和终端读取错误，重新连接后需重启 Run。Host 在释放、断连和 watchdog
时取消控制；当前公共契约不支持由它终止 Run。Driver 诊断分别记录 MAG 解析、合并、
投递计数，并保留坏包、过期、丢帧计数、
终端异常和拔线后的预期清理异常；`telemetry` 仅保存各类型最近原始记录及独立的本机
接收时间，不承诺同步遥测 UI。

## 验证

在本包目录使用工作区环境：

```bash
conda run -n isaac6 python -m pytest -q
conda run -n isaac6 python -m ruff check src tests
conda run -n isaac6 python -m mypy --strict src/fastsim_teleop_capture_glove
conda run -n isaac6 python -m build --no-isolation --outdir /path/to/build-output
```

单元、PTY、组件发现和公共控制测试覆盖拆包/粘包、可空字段、环绕、拒绝、取消、清理、
完整关节顺序、元数据摘要、零位/使能门禁、连续替换与 watchdog。正式验收还需把标定
姿态与实物视频对照，并测量原生帧率、关节跟踪误差及设备到画面的延迟。
