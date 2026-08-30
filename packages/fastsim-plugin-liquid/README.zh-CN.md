# FastSim Liquid 插件

`fastsim-plugin-liquid` 把简洁配置转换为 FastSim Runtime 持有的储液与出液服务。插件不包含
任何仿真器专属代码；实际能力由本次 Run 选择的 backend 声明。

配置示例见英文 README。`bind` 可以填写公开的实体 ID、铰接 link ID 或已声明 Frame ID；省略
时表示世界坐标固定出口。出口位姿和方向均相对于父级，默认继承父物体在出口点的速度。

`flow.spray_half_angle_deg` 控制锥形喷洒半角。省略或设为 `0` 时，所有粒子沿同一方向形成
成簇连续流；设为正数时，粒子速度方向会在该锥角内确定性分散。`spread_radius_m` 只控制
出口尺寸，不能代替喷洒角度。

## 按需视觉出水

将手动触发器与 `enabled: false` 组合，可以在插件启动时注册出口但不立即出水：

```yaml
emitters:
  cup_faucet:
    fluid: water
    position_m: [0.0, 0.0, 0.8]
    direction: [0.0, 0.0, -1.0]
    enabled: false
    trigger: manual
    flow: {rate_ml_s: 60, volume_ml: 20, speed_m_s: 0.35}
```

Core 会让该 emitter 进入 `paused` 状态。对于直接持有插件实例的 host 和测试，
`LiquidPlugin.start_emitter`、`pause_emitter`、`stop_emitter` 与 `emitter_status` 分别提供
同一 generation 未失效时同步、单次服务调用的启用、暂停、永久停止和查询操作。每个返回值
都会与声明的 emitter ID、流体、reservoir、generation 和状态进行核对。`stop_emitter`
对当前 schedule 和 generation 永久生效；需要再次启用同一个尚未终止的调度时应使用
`pause_emitter`。插件关闭会按注册顺序的逆序停止所有 emitter；只有每个 emitter 都拿到
终态回执或经过二次查询确认已不存在后，关闭才具有幂等终态。部分注册失败时也会清理当前
和此前已经注册的 emitter。清理失败或非终态回执会作为 pending 保留，并与原始注册错误
一并报告；下一次 `stop` 或 `close` 只重试 pending，任何 pending 尚未清除时 controller
都不会宣称已经关闭。即使回滚完整成功，一次性的 `start()` 尝试也已经被消耗：同一个插件
实例不得再次调用 `start()`，此后只允许关闭；需要重试时必须新建并 prepare 插件实例。

同一 generation 内还会校验回执历史：`started_tick` 与预留粒子数必须稳定，已发粒子数和
体积不能倒退，reservoir 剩余量不能增加，终态不可离开；手动启用必须返回 `active` 且确实
flowing。创建 reservoir 时还会证明完整 `initial_volume_ml` 已存在，并要求所有配置的
reservoir 与 emitter 属于同一个正数 Runtime generation。

Core reset 会移除 emitter schedule。已配置 emitter 的操作若收到 unknown-ID `KeyError`，
controller 会先证明**整批**旧 ID 均已不存在，再核对严格递增且一致的 reservoir generation，
按原始 authored request 重注册完整批次，并且只重试一次原操作。旧批次部分存在、仍处于
同一 generation、第二次操作失败或回滚不完整时都会 fail closed。这只是 generation 级
schedule 重建，不是 checkpoint 恢复：它会从每个 request 的 authored 初态创建新一代
schedule，而不是复活旧 generation 中已经终止的 schedule。它不会恢复已发粒子、计数、
scheduler residual、receiver 内容或其他物理状态；这些数据必须由 Runtime/backend 的
显式物理快照契约恢复。

托管插件 SPI 只发布生命周期方法，并不支持一个插件发现另一个插件实例。因此 Mission
集成必须申请共享的公共 `fluid.emitters` 服务：它可以通过 `start/status/stop` 提交自己
带摘要、有限预算的确定性 request，也可以通过 `status/set_enabled/stop` 操作预配置的
paused emitter；两种方式都不能导入或查找 Liquid 插件实例。这些接口只控制粒子视觉
效果，不能据此证明水杯中已有可计量的液体体积。
