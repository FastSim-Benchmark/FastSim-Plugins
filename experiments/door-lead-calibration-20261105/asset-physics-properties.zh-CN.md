# 支撑开门加速结论的实验资产物理属性

整理日期：2026-11-05。本文只读取已完成实验的 USD 和原生物理属性记录，没有启动新仿真，没有修改资产或控制代码。

## 1. 统计范围：跟随加速结论，不选“最新资产”替代历史

纳入 R18 冰箱换半径汇总中的 7 条正向耗时结论、R22 高柜 068 的 1 条、R28 对比 R26/R27 小柜 009 的 3 条，以及 R29 插值对比的 15 条，共 **26 条已有正向耗时记录，涉及 8 个物体**。其中 R18 引用的实际运行分布在 R14–R18，必须回到那些运行的资产版本。

另外单列 C27：历史视频中的冰箱 015 / 0.8 m / 0.0375 rad 对比。它的相机源是 15 Hz 与 60 Hz，保留属性供追溯，不将它写成同采样条件的提速证明。

本文共核对 **56 条相关实际运行、27 个不同 SHA-256 的实验 USD**。只在物理属性相同时合并展示；同一物体不同轮次存在差异时分行。失败物体、未执行计划、只有成功但没有有效提速的组合，不纳入 26 条正向记录。尤其不纳入柜子 073 和柜子 009 / 1.0 m 的完成性比较。

## 2. 刚度、阻尼、摩擦和质量

以下 K、D 来自运行当时 PhysX 原生关节张量；门体线性、角阻尼来自当时加载的 USD 的解析属性记录。数值为展示作适度小数格式化；0.1 和 0.01 的底层浮点值约为 0.10000000149 和 0.009999999776。

| 属性组 | 物体 | 门铰链驱动刚度 K | 门铰链驱动阻尼 D | 门体线性阻尼 s⁻¹ | 门体角阻尼 s⁻¹ | 铰链摩擦系数 | 门体/把手质量 kg | 对应结论 |
|---|---|---:|---:|---:|---:|---:|---:|---|
| P01 | refrigerator014 | 0 | 0 | 未记录 | 未记录 | 0.1 | 0.01/0.01 | C01, C02, C03, C14, C20, C25 |
| P02 | refrigerator015 | 0 | 0 | 15 | 25 | 0.1 | 0.01/0.01 | C04, C15, C19, C21, C26, C27 |
| P03 | refrigerator016 | 0 | 0 | 未记录 | 未记录 | 0.1 | 0.01/0.01 | C05, C06, C07, C16, C22 |
| P04 | storagefurniture068 | 0 | 0 | 25 | 15 | 0 | 0.01/0.01 | C08 |
| P05 | storagefurniture009 | 0 | 0 | 25 | 25 | 0 | 0.01/0.01 | C09, C10, C11 |
| P06 | microwave024 | 0 | 0 | 35 | 35 | 0.1 | 0.01/0.01 | C12 |
| P07 | microwave025 | 0 | 0 | 40 | 40 | 0.1 | 0.01/0.01 | C13, C24 |
| P08 | storagefurniture009 | 0 | 0 | 25 | 25 | 0.1 | 0.01/0.01 | C17, C23 |
| P09 | storagefurniture022 | 0 | 0 | 25 | 15 | 0.1 | 0.01/0.01 | C18 |

关键解释：

- **目标门铰链的驱动 K=0、D=0，不等于整扇门完全没有阻尼或摩擦。** `drive:angular:physics:damping` 与 `physxRigidBody:angularDamping` 是不同字段，不能混填。
- 冰箱 014、016 的门体没有应用 `PhysxRigidBodyAPI`，当时记录的 `resolved_linear_damping`、`resolved_angular_damping` 为 null。表中写“未记录”，不能擅自填成 0、0.05 或其他默认值。这些运行没有保存门体阻尼的原生张量读回，因此不能断言该处的实际后端默认值。
- **柜子 009 必须分两组**：R26/R27/R28 支撑 0.4/0.6/0.8 m 加速结论的运行，铰链摩擦有效读回为 0；R29 的相关运行读回为 0.1。不能用 R29 的 0.1 改写早期结论所对应的属性。
- 高柜 068 仅采用 R22 的 0.6 m、外凸约 40 mm 把手修复后的同资产对比，此处铰链摩擦有效读回为 0；不混入 R29 的失败配置。
- 早期部分 USD 虽写有 `physxJoint:jointFriction=0.1`，目标关节缺少生效的 `PhysxJointAPI` 时，原生读回仍为 0。**数值写在 USD 里与实际生效不是同一回事**。本表优先使用当次原生读回，不把关节摩擦系数当成把手表面静/动摩擦系数。
- 门体和把手各约 0.01 kg 是这些仿真资产的实际读回；它不是整台冰箱/柜子的质量，也不是现实物体的质量标定。门框、其余门、抽屉、支撑台等另有质量。不能把这些速度收益直接解释为真实冰箱的同等收益。

本文中的“刚度”指关节驱动刚度，不是材料杨氏模量或接触柔顺刚度；没有对资产做材料刚度辨识。

## 3. 每条结论对应哪份物理属性

所有左侧原基线均为 0.03 rad。表中时间是各原报告采用的仿真时间；R18 使用接触至完成的干净成功样本中位数，部分新参数有两次记录；R22 是其历史接触至完成口径；R28/R29 是开门控制阶段口径。历史相机设置可能不同，因此本表是属性追溯，不把跨轮次百分比混算成统一平均提速。

| 结论 ID | 物体 | 半径 m | 新名义值 rad | 原基线 → 新参数时间 s | 原记录耗时缩短 | 属性组/资产版本 | 来源 |
|---|---|---:|---:|---:|---:|---|---|
| C01 | refrigerator014 | 0.400000 | 0.05500000 | 38.267 → 22.233 | 41.90% | P01/A01 | R18 汇总（原始运行 R14–R18） |
| C02 | refrigerator014 | 0.600000 | 0.04500000 | 37.983 → 27.750 | 26.94% | P01/A02 | R18 汇总（原始运行 R14–R18） |
| C03 | refrigerator014 | 0.800000 | 0.04250000 | 38.883 → 28.450 | 26.83% | P01/A03 | R18 汇总（原始运行 R14–R18） |
| C04 | refrigerator015 | 0.400000 | 0.05500000 | 38.750 → 22.533 | 41.85% | P02/A04 | R18 汇总（原始运行 R14–R18） |
| C05 | refrigerator016 | 0.400000 | 0.05500000 | 40.933 → 24.242 | 40.78% | P03/A05 | R18 汇总（原始运行 R14–R18） |
| C06 | refrigerator016 | 0.600000 | 0.04500000 | 40.683 → 29.133 | 28.39% | P03/A06 | R18 汇总（原始运行 R14–R18） |
| C07 | refrigerator016 | 0.800000 | 0.04250000 | 40.817 → 29.933 | 26.66% | P03/A07 | R18 汇总（原始运行 R14–R18） |
| C08 | storagefurniture068 | 0.600000 | 0.04000000 | 38.367 → 29.233 | 23.81% | P04/A08 | R22 同把手修复资产 |
| C09 | storagefurniture009 | 0.400000 | 0.05250000 | 37.183 → 22.617 | 39.18% | P05/A09 | R28 对比 R26/R27 |
| C10 | storagefurniture009 | 0.600000 | 0.04000000 | 37.283 → 28.633 | 23.20% | P05/A10 | R28 对比 R26/R27 |
| C11 | storagefurniture009 | 0.800000 | 0.03500000 | 37.700 → 33.767 | 10.43% | P05/A11 | R28 对比 R26/R27 |
| C12 | microwave024 | 0.480708 | 0.04745572 | 36.283 → 23.700 | 34.68% | P06/A12 | R29 插值对比 |
| C13 | microwave025 | 0.489900 | 0.04688125 | 37.417 → 25.317 | 32.34% | P07/A13 | R29 插值对比 |
| C14 | refrigerator014 | 0.510534 | 0.04559162 | 35.350 → 23.900 | 32.39% | P01/A14 | R29 插值对比 |
| C15 | refrigerator015 | 0.370778 | 0.05250000 | 36.183 → 21.667 | 40.12% | P02/A15 | R29 插值对比 |
| C16 | refrigerator016 | 0.398237 | 0.05250000 | 37.983 → 22.383 | 41.07% | P03/A16 | R29 插值对比 |
| C17 | storagefurniture009 | 0.370222 | 0.05250000 | 36.533 → 23.100 | 36.77% | P08/A17 | R29 插值对比 |
| C18 | storagefurniture022 | 0.340198 | 0.05250000 | 37.517 → 23.150 | 38.29% | P09/A18 | R29 插值对比 |
| C19 | refrigerator015 | 0.337408 | 0.05250000 | 36.350 → 21.983 | 39.52% | P02/A19 | R29 插值对比 |
| C20 | refrigerator014 | 0.400000 | 0.05250000 | 35.750 → 22.083 | 38.23% | P01/A20 | R29 插值对比 |
| C21 | refrigerator015 | 0.400000 | 0.05250000 | 36.133 → 21.750 | 39.81% | P02/A21 | R29 插值对比 |
| C22 | refrigerator016 | 0.400000 | 0.05250000 | 37.950 → 23.017 | 39.35% | P03/A22 | R29 插值对比 |
| C23 | storagefurniture009 | 0.400000 | 0.05250000 | 37.733 → 22.200 | 41.17% | P08/A23 | R29 插值对比 |
| C24 | microwave025 | 0.500000 | 0.04625000 | 37.717 → 25.317 | 32.88% | P07/A24 | R29 插值对比 |
| C25 | refrigerator014 | 0.500000 | 0.04625000 | 35.250 → 24.950 | 29.22% | P01/A25 | R29 插值对比 |
| C26 | refrigerator015 | 0.500000 | 0.04625000 | 36.400 → 24.200 | 33.52% | P02/A26 | R29 插值对比 |
| C27 | refrigerator015 | 0.800000 | 0.03750000 | 39.483 → 30.817 | 不作为同采样提速结论 | P02/A27 | R21 历史视频：R14 对比 R20；15/60 Hz |

C27 只列原视频中的两个成功时间，不新增正式提速结论。R18 的 014/016 / 0.8 m 使用的实测新参数是 0.0425，不应为了与后来推荐表的 0.0375 对齐而改写历史参数。R29 中半径相近的“原尺寸”和“指定半径”是不同资产版本，按上表的 A 编号区分。

对每条记录已核对：两侧使用相同资产 SHA-256，目标关节 K/D、目标关节摩擦、门体阻尼、门体与把手质量一致；门体惯性张量在浮点容差内一致。这保证**所列物理属性**在同一对比中匹配；相机频率、时间口径以及其他条件仍以对应原实验记录为准。

## 4. 驱动定义和关节范围

| 物体 | 实际操作关节 | USD 角度限位（度） | 驱动说明 |
|---|---|---|---|
| microwave024 | `Microwave24_Door_RevoluteJoint` | -90 ～ 0 | angular Drive；force 类型；K、D 有效值为 0 |
| microwave025 | `Microwave25_Door_RevoluteJoint` | -90 ～ 0 | angular Drive；force 类型；K、D 有效值为 0 |
| refrigerator014 | `Refrigerator014_Door1_RevoluteJoint` | -90 ～ 0 | angular Drive；force 类型；K、D 有效值为 0 |
| refrigerator015 | `Refrigerator015_Door1_RevoluteJoint` | -120 ～ 0 | angular Drive；force 类型；K、D 有效值为 0 |
| refrigerator016 | `Refrigerator016_Door2_RevoluteJoint` | -90 ～ 0 | 没有角 Drive API；原生 K、D 读回为 0 |
| storagefurniture009 | `Storagefurniture009_Door1_RevoluteJoint` | -90 ～ 0 | angular Drive；force 类型；K、D 有效值为 0 |
| storagefurniture022 | `Storagefurniture022_Door1_RevoluteJoint` | -90 ～ 0 | angular Drive；force 类型；K、D 有效值为 0 |
| storagefurniture068 | `StorageFurniture068_Door2_StorageFurniture068_Door2_RevoluteJoint` | -90 ～ 0 | angular Drive；force 类型；K、D 有效值为 0 |

除 016 外，这些目标关节有 angular Drive API；部分资产显式写入 K/D=0，部分使用该 API 的 0 默认值，最终以原生读回 0 为准。016 的目标关节未应用 angular Drive API，但原生 K/D 同样为 0。已应用 angular Drive 的 `maxForce` 未显式设置，解析为无限制；该字段不代表本次对门施加了无限扭矩。不能把原生驱动 K=0 理解为关闭刚体碰撞、关节约束或机器人夹持控制。

字段与单位：OpenUSD 的角驱动目标使用“度”，角驱动刚度、阻尼也含度单位；PhysX 原生角关节参数与 USD 字面值不应未经换算直接互填。本次目标关节 K/D 均为 0，零值不受该换算影响。门体线性/角阻尼是每秒衰减系数（s⁻¹），不是铰链 PD 阻尼。[OpenUSD Drive API](https://openusd.org/dev/api/class_usd_physics_drive_a_p_i.html)、[NVIDIA PhysxRigidBodyAPI](https://nvidia-omniverse.github.io/PhysX/ovphysx/latest/population/PhysxRigidBodyAPI.html)。这些网页只用于解释字段含义；所有实验数值来自本地冻结记录，不使用网页默认值补齐缺失数据。

物体 USD 中没有检出显式的材料静摩擦、动摩擦、恢复系数或 compliant-contact 刚度/阻尼设置；此次原生快照也没有保存接触材料参数。因此本文不为它们填入臆测值，也不把上表的铰链摩擦 0.1 当作接触材料摩擦。原生 PhysX 的额外 `get_dof_friction_properties` 三元组另有字段语义，不能替代本表的 `get_dof_friction_coefficients`。

## 5. 资产版本及转动惯量

门体/把手显式质量相同，不意味着更改半径后的转动惯量相同。下表给出当次原生门体惯性张量的对角分量；坐标系是该刚体的局部坐标系，单位 kg·m²，**不是包含把手等部件的铰轴总等效惯量**。原记录保留完整 3×3 张量。刚度、阻尼表可以合并，资产版本及惯量仍须逐条件区分。

| 资产版本 | 实际使用的 USD 文件名 | 对应结论 | 门体 Ixx, Iyy, Izz | USD SHA-256 |
|---|---|---|---|---|
| A01 | `f014-r040-official-friction.usd` | C01 | 0.0004446248, 0.0001657813, 0.0006068647 | `bf72056484d0a679eece8312cd0648047a6a78e446dd1aa71f344c34162db09c` |
| A02 | `f014-r060-official-friction.usd` | C02 | 0.0004452556, 0.0003720574, 0.0008138028 | `4d6d8caa865bb61ce300ae87d8535ceecb8c175685cb65375d25fe731738c0b1` |
| A03 | `f014-r080-official-friction.usd` | C03 | 0.0004469791, 0.0006672862, 0.001111228 | `266b224e08723c8d8c1d189fa9235cef00bfb12bbf12e47d015c4ef6d8130ed8` |
| A04 | `f015-r040-official-friction.usd` | C04 | 0.0008356459, 0.0001755592, 0.001009733 | `0ce99d5d518b7feaec80c62839afd9a04e0452a49ed3183a4f03dfd09a7b9f85` |
| A05 | `f016-r040-official-friction.usd` | C05 | 0.003024501, 0.0002369798, 0.003254187 | `2e11c78e1a48088961c06dd39f0f94236913c9adc6cbecfc6fd56db0b365c2f8` |
| A06 | `f016-r060-official-friction.usd` | C06 | 0.003060615, 0.0005777074, 0.003631287 | `dc2dd29dcd94dd294072aed2fe2508c0265b26309b3cddfb51e8973f2513b5f1` |
| A07 | `f016-r080-official-friction.usd` | C07 | 0.003080852, 0.001067891, 0.0041418 | `39004833970384f686dffad1a059e61f08a4d155b1ed9b4b35830e29766fb68e` |
| A08 | `storagefurniture068-r060-handle40mm.usd` | C08 | 0.002555134, 0.0003476795, 0.00290201 | `f56722f46fc53e1709c119d3e3d2d39523225bede8efadf7d015317c11aa0dca` |
| A09 | `storagefurniture009-r040-raised.usd` | C09 | 0.0006040332, 0.0001964518, 0.000799713 | `47348ccce0bb8b26d60164648a327c1ef8d63aa305d18c76ddc9c2f7f86a8ebe` |
| A10 | `storagefurniture009-r060-raised.usd` | C10 | 0.0006039289, 0.0004425572, 0.001045712 | `ce6b1da6fcf0d3c5ba65279fdcf9a0ce65d2748076fdaf56c68d34982ea5cd67` |
| A11 | `storagefurniture009-r080-raised.usd` | C11 | 0.0006039309, 0.0007866675, 0.001389825 | `76ee07a4b94c46e9a83ea2e5083e30aa29e1ca0b8642c08eb9c14b086c49e355` |
| A12 | `r29-microwave024-native-v1.usd` | C12 | 0.0001531649, 0.0002466885, 0.000399212 | `be7633fd38cc60a55dd6d8d1d475640baba206f2d500cd7bd049cb50b1e5b328` |
| A13 | `r29-microwave025-native-v1.usd` | C13 | 0.0001226102, 0.0003432902, 0.0004658913 | `b5b4066ccefdb35b9fb4cda56f9ccf545a221fc1737aae80caa0456b2e857516` |
| A14 | `r29-refrigerator014-native-v1.usd` | C14 | 0.000444679, 0.0002683049, 0.0007095008 | `d8e009469d1ea5554013aae5d4e044d02be7a69fa98a535d86f7fa7a745ce703` |
| A15 | `r29-refrigerator015-native-v1.usd` | C15 | 0.001012567, 0.0001498318, 0.001160716 | `3aa91a66a4281ee324f1a01bc84a7c244f4ceb678dbd3dc817c2ebebf7e2bbed` |
| A16 | `r29-refrigerator016-native-v1.usd` | C16 | 0.003032555, 0.0002349204, 0.00326023 | `ccaefa3cd8af02875c933a6920cbbcfd526deb384f742a60cf792e1a5c1a881b` |
| A17 | `r29-storagefurniture009-native-v1.usd` | C17 | 0.0006039458, 0.0001683398, 0.0007715126 | `e787e7f64d9646fa61a94fd28c6b24315963e74b03fd8c32f0b5647f3464a6b9` |
| A18 | `r29-storagefurniture022-native-v1.usd` | C18 | 0.001027363, 0.0001278535, 0.001154615 | `104129c0e4ea5cc718d8f03b1b8612a5b9f887c992bfaf67fae199b37a106948` |
| A19 | `r29-refrigerator015-historical091-v1.usd` | C19 | 0.0008385067, 0.0001240755, 0.0009611882 | `457a4f2f71b3572920e7a9dc45bb197c60450c2ea600f196a2513af5053407c5` |
| A20 | `r29-refrigerator014-r040-v1.usd` | C20 | 0.0004446248, 0.0001657813, 0.0006068647 | `91a26956fbc7932b45ae04fac80dabff411dad19cccd8b0aac26ee35b015c7af` |
| A21 | `r29-refrigerator015-r040-v1.usd` | C21 | 0.00101034, 0.0001757292, 0.001184362 | `0c80aa2c538259c0258a13b4759a23f92626305ff6d498991c38868f56fd92cd` |
| A22 | `r29-refrigerator016-r040-v1.usd` | C22 | 0.003024501, 0.0002369798, 0.003254187 | `45e771796179a407217278d55e3a18610ffd2050c96d2c9814809dff2f31d671` |
| A23 | `r29-storagefurniture009-r040-v1.usd` | C23 | 0.0006040332, 0.0001964518, 0.000799713 | `3b664540d8d30d84dc69028de07bab94b7209d57a7fb98e60536d6536628e891` |
| A24 | `r29-microwave025-r050-v1.usd` | C24 | 0.0001142634, 0.0003357424, 0.0004499973 | `b96b580e39c4eb4993f1b83d51d95d3eff860d3e44502de095e489fd1a036573` |
| A25 | `r29-refrigerator014-r050-v1.usd` | C25 | 0.0004453727, 0.0002573077, 0.000699185 | `ab32bb2670a10f12aee638a89fa93a645417a4bb610ae726a41726a9f08d2422` |
| A26 | `r29-refrigerator015-r050-v1.usd` | C26 | 0.001011461, 0.000275509, 0.001285281 | `21d2c3095f16d4a1fef0aa2dc11de3657862e4a18c0f9ee00f8f4d1cd115e0eb` |
| A27 | `f015-r080-official-friction.usd` | C27 | 0.0008350487, 0.0007217327, 0.001555163 | `02390ef48843cb7339e6ee65df700dd5da46993dbea1fcee324c124d1820e11b` |

以上对象的 USD 长度/质量单位按资产读取；本文所选资产均为 metersPerUnit=1、kilogramsPerUnit=1。根位姿、支撑高度、尺寸缩放、抓姿及夹紧值仍需使用对应实验配置；不能用相同刚度和阻尼替代完整场景配置。

## 6. 证据来源与核验范围

读取的是每次运行已有的 `native-physics-properties.json`：目标关节 K/D 来自 `get_dof_stiffnesses`、`get_dof_dampings`，摩擦来自 `get_dof_friction_coefficients`，质量/惯量来自 `get_masses`、`get_inertias`。门体阻尼来自该文件 `prims[].properties.resolved_linear_damping` 与 `resolved_angular_damping`。USD 的 Drive、Joint API 和限位由当次资产原文件补充核验，资产 SHA-256 与实验索引一致。

此快照是当时加载后的属性记录，不是逐帧参数变化曲线。原生记录路径规则为实验项目下 `optimization/<轮次目录>/runs/<运行名>/native-physics-properties.json`；这些原始物理快照留在实验项目中，下面提供其哈希用于追溯。本次 Git 提交只新增本说明和 README 入口，不更改任何运行代码。

<details>
<summary>展开每条结论对应的运行名与物理记录 SHA-256</summary>

### C01 · refrigerator014 / 0.400000 m

- 0.03 原基线：`r14-official-f014-r040-official-friction-l0300-01`；物理记录 SHA-256：`3301c6822dcfc116459573adfd0b67a1a163b7e9d4084ff91583d5500da711fc`。
- 新参数：`r15-upper-f014-r040-official-friction-l0550-01`；物理记录 SHA-256：`3301c6822dcfc116459573adfd0b67a1a163b7e9d4084ff91583d5500da711fc`。

### C02 · refrigerator014 / 0.600000 m

- 0.03 原基线：`r14-official-f014-r060-official-friction-l0300-01`；物理记录 SHA-256：`4ec4480ea98e625bdd3db30d8d651f235d5e6c47c99345818db55d4e3e5aef7f`。
- 新参数：`fridge014-r060-lead045-once`；物理记录 SHA-256：`4ec4480ea98e625bdd3db30d8d651f235d5e6c47c99345818db55d4e3e5aef7f`。

### C03 · refrigerator014 / 0.800000 m

- 0.03 原基线：`r14-official-f014-r080-official-friction-l0300-01`；物理记录 SHA-256：`ad220e69e9677f869a676dbba7c953fd0f2afa4a6110ab9a97286bfc9bf90fb3`。
- 新参数：`r18-f014-r080-l0425-once`；物理记录 SHA-256：`ad220e69e9677f869a676dbba7c953fd0f2afa4a6110ab9a97286bfc9bf90fb3`。

### C04 · refrigerator015 / 0.400000 m

- 0.03 原基线：`r14-official-f015-r040-official-friction-l0300-01`；物理记录 SHA-256：`78f94e99ed94309ecc4e10ce9022db4204b5dd9114de51255e73132843a03f76`。
- 新参数：`r18-f015-r040-l0550-once`；物理记录 SHA-256：`78f94e99ed94309ecc4e10ce9022db4204b5dd9114de51255e73132843a03f76`。

### C05 · refrigerator016 / 0.400000 m

- 0.03 原基线：`r14-official-f016-r040-official-friction-l0300-01`；物理记录 SHA-256：`0283727b27302b9b6095fb4e3e3fbd4fcb40d0b455c40aa9aabd94bf199921d5`。
- 新参数：`r15-upper-f016-r040-official-friction-l0550-01`；物理记录 SHA-256：`0283727b27302b9b6095fb4e3e3fbd4fcb40d0b455c40aa9aabd94bf199921d5`。
- 新参数：`r15-upper-f016-r040-official-friction-l0550-02`；物理记录 SHA-256：`0283727b27302b9b6095fb4e3e3fbd4fcb40d0b455c40aa9aabd94bf199921d5`。

### C06 · refrigerator016 / 0.600000 m

- 0.03 原基线：`r14-official-f016-r060-official-friction-l0300-01`；物理记录 SHA-256：`6a1091ef082f1b24cc3aa4c1f058f33facce0cd1c08f8aa21648c9a4328e0ebf`。
- 新参数：`r18-f016-r060-l0450-once`；物理记录 SHA-256：`6a1091ef082f1b24cc3aa4c1f058f33facce0cd1c08f8aa21648c9a4328e0ebf`。

### C07 · refrigerator016 / 0.800000 m

- 0.03 原基线：`r14-official-f016-r080-official-friction-l0300-01`；物理记录 SHA-256：`fd155937a12f9090daf9c50a82b512e34c000c29a4606c5f518412404229b6b1`。
- 新参数：`r15-upper-f016-r080-official-friction-l0425-01`；物理记录 SHA-256：`fd155937a12f9090daf9c50a82b512e34c000c29a4606c5f518412404229b6b1`。
- 新参数：`r15-upper-f016-r080-official-friction-l0425-02`；物理记录 SHA-256：`fd155937a12f9090daf9c50a82b512e34c000c29a4606c5f518412404229b6b1`。

### C08 · storagefurniture068 / 0.600000 m

- 0.03 原基线：`r22-c068-r060-handle40-g0-l0300`；物理记录 SHA-256：`0165f7aa0ded477489ac27276287f22beea8642f9a28ad043837fd5f772d29bd`。
- 新参数：`r22-c068-r060-handle40-g0-l0400`；物理记录 SHA-256：`0165f7aa0ded477489ac27276287f22beea8642f9a28ad043837fd5f772d29bd`。

### C09 · storagefurniture009 / 0.400000 m

- 0.03 原基线：`r28-c009-r040-baseline-l0300-once`；物理记录 SHA-256：`830863946e2132505decdc8e71780f08da8950967a8cca7a5db3a2e5cfa25b0d`。
- 新参数：`r27-c009-r040-raised-deep-l0525-once`；物理记录 SHA-256：`830863946e2132505decdc8e71780f08da8950967a8cca7a5db3a2e5cfa25b0d`。

### C10 · storagefurniture009 / 0.600000 m

- 0.03 原基线：`r28-c009-r060-baseline-l0300-once`；物理记录 SHA-256：`ae35adc6d7dd445419b88089ae0551a80664eac5c4e7da242ba1c5981074980c`。
- 新参数：`r27-c009-r060-raised-deep-l0400-once`；物理记录 SHA-256：`ae35adc6d7dd445419b88089ae0551a80664eac5c4e7da242ba1c5981074980c`。

### C11 · storagefurniture009 / 0.800000 m

- 0.03 原基线：`r28-c009-r080-baseline-l0300-once`；物理记录 SHA-256：`44b9f4fbb64657c32ed660a51baee04623534bf181d866ad51a596fe55b7a0b3`。
- 新参数：`r26-c009-r080-pose-repair-l0350-once`；物理记录 SHA-256：`44b9f4fbb64657c32ed660a51baee04623534bf181d866ad51a596fe55b7a0b3`。

### C12 · microwave024 / 0.480708 m

- 0.03 原基线：`r29-microwave024-native-v1-baseline`；物理记录 SHA-256：`f690c7d10d68885f113dbe7868f8ffd42cf519157776f440be7e47cb3a6e47ac`。
- 新参数：`r29-microwave024-native-v1-interpolation`；物理记录 SHA-256：`f690c7d10d68885f113dbe7868f8ffd42cf519157776f440be7e47cb3a6e47ac`。

### C13 · microwave025 / 0.489900 m

- 0.03 原基线：`r29-microwave025-native-v1-baseline`；物理记录 SHA-256：`93936acaab7dfeead70d997b9615360f0fb1d33f9d9cd1b0489593b13a6b45ca`。
- 新参数：`r29-microwave025-native-v1-interpolation`；物理记录 SHA-256：`93936acaab7dfeead70d997b9615360f0fb1d33f9d9cd1b0489593b13a6b45ca`。

### C14 · refrigerator014 / 0.510534 m

- 0.03 原基线：`r29-refrigerator014-native-v2-baseline`；物理记录 SHA-256：`686d3d65052fe38784cc745394f9406eac31cadf7b0be1f242efd4894a96ef4f`。
- 新参数：`r29-refrigerator014-native-v2-interpolation`；物理记录 SHA-256：`686d3d65052fe38784cc745394f9406eac31cadf7b0be1f242efd4894a96ef4f`。

### C15 · refrigerator015 / 0.370778 m

- 0.03 原基线：`r29-refrigerator015-native-v1-baseline`；物理记录 SHA-256：`5e8f526a4a3b5b37a179b2a7e90e3e48f5abafda7cf2997aca0824116793cf00`。
- 新参数：`r29-refrigerator015-native-v1-interpolation`；物理记录 SHA-256：`5e8f526a4a3b5b37a179b2a7e90e3e48f5abafda7cf2997aca0824116793cf00`。

### C16 · refrigerator016 / 0.398237 m

- 0.03 原基线：`r29-refrigerator016-native-v1-baseline`；物理记录 SHA-256：`f87874c5ce02a036b699572263101035bdcc4a1b74f655a16c161556f193fc6b`。
- 新参数：`r29-refrigerator016-native-v1-interpolation`；物理记录 SHA-256：`f87874c5ce02a036b699572263101035bdcc4a1b74f655a16c161556f193fc6b`。

### C17 · storagefurniture009 / 0.370222 m

- 0.03 原基线：`r29-storagefurniture009-native-v1-baseline`；物理记录 SHA-256：`a3f99767ddb9114a0c70f980804afb4b915141edf42aa577bba1f7c851807ece`。
- 新参数：`r29-storagefurniture009-native-v1-interpolation`；物理记录 SHA-256：`a3f99767ddb9114a0c70f980804afb4b915141edf42aa577bba1f7c851807ece`。

### C18 · storagefurniture022 / 0.340198 m

- 0.03 原基线：`r29-storagefurniture022-native-v1-baseline`；物理记录 SHA-256：`0eb39c3c9b284fea93765617ff30074ff809254cdf063a97c5a86b03eb075f4b`。
- 新参数：`r29-storagefurniture022-native-v1-interpolation`；物理记录 SHA-256：`0eb39c3c9b284fea93765617ff30074ff809254cdf063a97c5a86b03eb075f4b`。

### C19 · refrigerator015 / 0.337408 m

- 0.03 原基线：`r29-refrigerator015-historical091-v1-baseline`；物理记录 SHA-256：`ac18da8ad228b78f030e6696bda89beeb75466f66b3a83324f811b1fa05a6864`。
- 新参数：`r29-refrigerator015-historical091-v1-interpolation`；物理记录 SHA-256：`ac18da8ad228b78f030e6696bda89beeb75466f66b3a83324f811b1fa05a6864`。

### C20 · refrigerator014 / 0.400000 m

- 0.03 原基线：`r29-refrigerator014-r040-v1-baseline`；物理记录 SHA-256：`a5522d4a4d73f259c6986016ee51a3c114f39c0bf745c960e853061d7f8480fa`。
- 新参数：`r29-refrigerator014-r040-v1-interpolation`；物理记录 SHA-256：`a5522d4a4d73f259c6986016ee51a3c114f39c0bf745c960e853061d7f8480fa`。

### C21 · refrigerator015 / 0.400000 m

- 0.03 原基线：`r29-refrigerator015-r040-v1-baseline`；物理记录 SHA-256：`181cdf3d43d95fb9112651feb87fff2fa73a62bbd8142c66d7d74de62d05a4f7`。
- 新参数：`r29-refrigerator015-r040-v1-interpolation`；物理记录 SHA-256：`181cdf3d43d95fb9112651feb87fff2fa73a62bbd8142c66d7d74de62d05a4f7`。

### C22 · refrigerator016 / 0.400000 m

- 0.03 原基线：`r29-refrigerator016-r040-v1-baseline`；物理记录 SHA-256：`62bc6dda2e349a0fdc84e9c66630ebfa16435023dac7332f2db958cf3fb12d26`。
- 新参数：`r29-refrigerator016-r040-v1-interpolation`；物理记录 SHA-256：`62bc6dda2e349a0fdc84e9c66630ebfa16435023dac7332f2db958cf3fb12d26`。

### C23 · storagefurniture009 / 0.400000 m

- 0.03 原基线：`r29-storagefurniture009-r040-v1-baseline`；物理记录 SHA-256：`5d03944eab8f7ed10629a740e4f5883e10385d1b23ed132a670ffcbdd12d6d78`。
- 新参数：`r29-storagefurniture009-r040-v1-interpolation`；物理记录 SHA-256：`5d03944eab8f7ed10629a740e4f5883e10385d1b23ed132a670ffcbdd12d6d78`。

### C24 · microwave025 / 0.500000 m

- 0.03 原基线：`r29-microwave025-r050-v1-baseline`；物理记录 SHA-256：`7f17ff6e547a85da1dbef8619f3debdf8849d70ffe6bd27c1742cb561c3acfa7`。
- 新参数：`r29-microwave025-r050-v1-interpolation`；物理记录 SHA-256：`7f17ff6e547a85da1dbef8619f3debdf8849d70ffe6bd27c1742cb561c3acfa7`。

### C25 · refrigerator014 / 0.500000 m

- 0.03 原基线：`r29-refrigerator014-r050-v1-baseline`；物理记录 SHA-256：`93d1ebece8080ca84628a1a948df699a28f391ef92e499b4768243a6b8cff8fb`。
- 新参数：`r29-refrigerator014-r050-v1-interpolation`；物理记录 SHA-256：`93d1ebece8080ca84628a1a948df699a28f391ef92e499b4768243a6b8cff8fb`。

### C26 · refrigerator015 / 0.500000 m

- 0.03 原基线：`r29-refrigerator015-r050-v1-baseline`；物理记录 SHA-256：`e316ab41648c44928c13b4bff75c153dd9de760021ebc117af1d30d05dd70d92`。
- 新参数：`r29-refrigerator015-r050-v1-interpolation`；物理记录 SHA-256：`e316ab41648c44928c13b4bff75c153dd9de760021ebc117af1d30d05dd70d92`。

### C27 · refrigerator015 / 0.800000 m

- 0.03 原基线：`r14-official-f015-r080-official-friction-l0300-01`；物理记录 SHA-256：`4a93131c46bd74dce902d03165c6f986a707588cf803b533d020cd839c05c495`。
- 新参数：`r20-f015-r080-l0375-camera60-once`；物理记录 SHA-256：`4a93131c46bd74dce902d03165c6f986a707588cf803b533d020cd839c05c495`。

</details>

代码基底及运行到源码变体的映射见同目录 [experiment-source-manifest.json](experiment-source-manifest.json)。本文件是此前领先量说明的补充；若早期文字把不同轮次统称为同一物理属性，以本文件逐结论关联的原生记录为准。
