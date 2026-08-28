# FastSim Liquid 插件

`fastsim-plugin-liquid` 把简洁配置转换为 FastSim Runtime 持有的储液与出液服务。插件不包含
任何仿真器专属代码；实际能力由本次 Run 选择的 backend 声明。

配置示例见英文 README。`bind` 可以填写公开的实体 ID、铰接 link ID 或已声明 Frame ID；省略
时表示世界坐标固定出口。出口位姿和方向均相对于父级，默认继承父物体在出口点的速度。

`flow.spray_half_angle_deg` 控制锥形喷洒半角。省略或设为 `0` 时，所有粒子沿同一方向形成
成簇连续流；设为正数时，粒子速度方向会在该锥角内确定性分散。`spread_radius_m` 只控制
出口尺寸，不能代替喷洒角度。
