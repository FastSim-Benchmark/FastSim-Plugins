# 统一 RPL 模型入口与 Mission 在线评测

每个模型提供一份 `schema: rpl-infer/1` 入口。批次以 `rpl_inference` 选择模型，以 `episodes[].source_yaml` 选择真实生产场景。Mission 自动解析引用、生成内部配置、管理真实 `fastsim-model serve` 与原生模型服务，并逐条执行真实 `fastsim run`、物理评分和导出。

完整可移植示例位于本包 `examples/cloud/four-tasks/`，其中 `generate_batch.py` 将部署参数和已冻结的源 URI/SHA 清单生成普通批次配置。代码不依赖开发者机器的目录或缓存。

## 两种 YAML 的职责

| 输入 | 内容 | 是否选择仿真场景/任务目标 |
| --- | --- | --- |
| 模型 `evaluation.yaml`，`schema: rpl-infer/1` | 权重定位、归一化、指令、动作语义、执行预设 | 否；参考 case、帧数与 GT 路径只是复现元数据 |
| 生产 Run YAML，`schema: fastsim/2` | 场景、机器人、物体初态和源任务 | 是；语义评测源需要包含对应任务声明 |

一个模型入口可用于任意数量的生产场景。不能从入口的一项 case 推断存在二十份生产场景，也不能把只有场景、没有源任务的 YAML 当成完整通用评分源。

```text
生产 Run YAML → FastSim Core 原生资产绑定 → 模型 Run 的物理初态
       └────→ Mission 任务解析/规则 → 只读新 Run 物理状态评分

RPL 入口 → 合同解析 → 原生 PI0.5 网络服务
                              ↑ 当前真实观测
                  fastsim-model serve / SDK动作适配
                              ↓ 动作
                  Model Host / fastsim run 物理执行
                              ↓
              Mission指标 + Record + 页面/图片/视频
```

原生产任务图从模型 Run 中移除，避免专家控制器驱动机器人或引入不使用的专家规划资源；原始 YAML 保持原字节，用于任务拆解和目标解析。RPL 提供网络加载、归一化、动作语义及运动学，`fastsim run` 提供物理仿真。等待模型推理时由暂停 Host 冻结物理推进，收到动作后恢复执行；异常会正常清理本次服务。

## 模型与唯一执行合同

当前实现 G2、PI0.5、23维状态、24维有效动作及底盘保持，支持官方 `simple-ik-frozen-32` 和 `simple-ik-frozen-32-curobo-elbow-both-hold120`，按所选入口执行。`hold_left: false` 执行双臂模型动作，`hold_left: true` 保持左臂与左夹爪、执行右臂模型动作；该字段必须是 YAML 布尔值，真实观测及原始双臂预测仍保留。每次预测50行，执行前32行；动作30Hz、物理60Hz，每行执行两帧。模型内部补齐32维不代表32个有效动作。

- `mobile_dual_hybrid_body_velocity_rc_v3` 按官方模式选择实测参考，禁止 desired 重锚定。
- `mobile_dual_hybrid_body_velocity_rc_v3_1` 使用 desired 参考；重锚定及关节插值读取该模型自己的发布配置。

其他机器人、JOINT22 或不同动作语义会拒绝，不会被默认为上述合同。优先级沿用 RPL：选定 inference YAML → 入口 execution → defaults → case → 官方执行预设。SDK 直接消费 `generated-rpl/contract.json`；机器绑定不能重新定义执行行数、参考系、种子或归一化数据集。一个服务内的 case 必须有同质合同。

`simple-ik-frozen-32-curobo-elbow-both-hold120` 使用所选 RPL 仓库的双臂 ContinuousPoseIK、双肘上界和 HoldOnFailureIK；连续求解失败最多保持120次，第121次作为控制失败结算，恢复成功会重置连续计数。保持动作不代表 IK 达标，原求解误差门槛不变。合同固定执行模块的 SHA256，运行审计保存各臂求解证据和保持计数。驱动、CUDA 或未知求解异常保留为系统异常，不计为已确认的任务失败。

当已发布的机器人配置缺少 C4 所需的 `left_arm` 纯运动学 profile 时，接入层仅在运行派生目录补齐：活动关节和工具来自所选 RPL 的明确侧别定义，拓扑与速度上界由已校验 URDF 验证，加速度和 jerk 按源 `right_arm` 的明确关节顺序映射。已有 profile 不覆盖，原配置与 URDF 不改；所需 profile、URDF SHA、映射和派生文件 SHA 写入 `projection-audit.json`，该派生配置不标称为官方资产。

指定新的 inference 文件时，保留其原字节和 SHA；若希望沿用文件中的 `hold_left`，入口的 `execution`、`defaults` 与 case 不应带入旧的同名覆盖。`joint_interpolation` 从所选 inference 文件读取。原始 `chunk_steps: 8` 与 `execution_preset: simple-ik-frozen-32` 同时存在时，按照上述官方预设优先级实际执行32行，原值与有效值分别进入来源和合同，不能称为8行运行。作者场景路径不是评测源；当该路径在部署机不存在时，可显式绑定有来源的模型指令，并使用独立的生产 Run YAML 和经验证的模型 URDF，不读取作者机器的场景文件。

| 示例模型 | OSS checkpoint 目录 | 模型材料 |
| --- | --- | --- |
| Move Box 050000 | `s3://jdcloud-embody-data/users/wangchenshuo/checkpoints/movebox-20261022-desired-static-pi05-100k-3node-b96/050000/` | 官方 evaluation/inference/export；生产 YAML 另行选择 |
| Cosmetics 025000 | `s3://jdcloud-embody-data/users/qiaoning/models/cosmetics/pi05/v002-hybrid24/20261022-socket4-16gpu/checkpoints/025000/` | 原始训练权重、哈希内容凭据和官方 measured-reference candidate；保持左臂 |
| Fruit 025000 | `s3://jdcloud-embody-data/users/wangchenshuo/checkpoints/fruit-refresh-20261022-desired-pi05-100k-3node-b96-aug/025000/` | 官方 inference/export |
| Flip Box 060000 | `s3://jdcloud-embody-data/users/wangchenshuo/checkpoints/flipbox-refresh-20261021-desired-pi05-100k-3node-b96/060000/` | 官方 inference/export |

这些是明确示例选择，不是自动选最新权重的规则。各任务各建批次和输出目录，不合并成功率分母。生产 YAML 来源由调用者明确指定；模型入口中的 `sample` 不会替代它。

Mission 不自动下载整个 checkpoint。部署准备阶段只下载清单列出的必要文件并验证 SHA，再以 `rpl_runtime.checkpoint_directory` 绑定部署缓存。官方导出需 `export_manifest_sha256`；原始训练目录需显式引用 `fastsim-rpl-model-content/1` 凭据，权限标识为 `deployment_content_receipt`，不伪造官方导出清单。Cosmetics 025000 使用同次发布的 `inference-measured-reference-candidate.yaml` 原字节和 SHA，保留 `hold_left: true`、`rc_v3/measured`、`local/hybrid` 归一化及任务指令。该入口已经真实模型运行验证；不能改写为其他模型的 `rc_v3_1/desired`，也不能套到动作协议不同的 JOINT22 checkpoint。

发布入口可能保留作者的权重路径。可用 `rpl_inference.checkpoint_uri` 显式重定位，作用类似 RPL 的 `--checkpoint`；原定位、选择 URI、缓存及哈希均进入合同，不能绕过内容校验。相对模型引用按 **RPL 仓库根目录**解析，不按入口所在目录解析；随 Plugins 交付的引用使用 `repos/FastSim-Plugins/...`。

指令来自显式绑定、RPL 场景 prompt 或唯一训练任务元数据。示例模型索引保留实际指令及发布 URI/SHA，不按任务名称猜测。原 checkpoint 保持不变；独立的 serving view 只移除推理解析器不接受的训练分派字段及相同默认值的语言 tokenizer 选择字段，每项变换均记录，权重及归一化数值不变。

## 云端依赖和资产

按照 RPL `deps.lock.yaml` 安装固定仓库。模型使用独立 Python 3.10、Torch 2.10/cu128 与固定 OpenTau；仿真/SDK 使用 Python 3.12、Torch 2.11/cu128。Mission 安装 `evaluation-paused-model,evaluation-video,evaluation-oss,evaluation-dashboard` extras；另需要 FFmpeg 和可运行的 Chrome/Chromium。此链路选择独立的暂停 Model Host；使用 `evaluation-paused-model` 保持锁定的 Model Host 0.2.9，不使用会要求升级该插件的普通 `evaluation-model` extra。

PaliGemma tokenizer 与 FAST processor 由部署账号从固定的官方 Hugging Face 版本准备。RPL 的 `scripts/evaluation/prepare_pi05_hf.py` 在独立缓存下载10个小型依赖文件、记录 SHA 并离线验证 stock 加载，不下载基础模型网络权重。账号须自行获得 PaliGemma 授权并提供 `HF_TOKEN`，工具不接受许可或写入密钥；不依赖开发者旧 HF 缓存。

仿真资产由 **FastSim Core** 检查、绑定和加载。云端可以提供普通 `project` 与云节点从 OSS 获得的只读挂载/缓存根目录 `asset_library`，也可以选择已部署的资产服务。两种方式见四任务示例；云节点目录可从 OSS 重建，不是开发者机器目录。选择服务方式时提供：

```yaml
data_service: https://YOUR_DEPLOYED_FASTSIM_DATA_SERVICE
asset_library: YOUR_REGISTERED_LIBRARY_ID
```

服务方式的 URL/库 ID 不是 OSS bucket 或 prefix；认证使用部署侧 `FASTSIM_DATA_TOKEN`。Core 返回不可变快照和绑定项目，预编译与运行使用同一份绑定。每条收据为 `admission/native-binding.json`。Mission 不扫描 OSS 资产、不补齐 USD/纹理、不创建替代资产库，也不隐式上传结果。

库应登记 qiaoning 共享 `current/components/index.yaml` 和引用资产。当前索引不含三视角相机，须同时登记 `g2-official@1` 对应的三份官方相机声明，准确 URI/SHA 见示例 `g2-camera-components.json`。模型所需 URDF/IK 从示例 `g2-model-resources.json` 指定的官方 OSS/Git 来源准备到部署资源目录，再绑定路径和哈希。部署缓存可从远端重建，不能指向作者本机文件。

## 生成批次、运行和在线查看

示例生成器接收明确的源清单或目录、数量、种子及部署参数，先冻结 URI/SHA，再生成普通 `fastsim-evaluation-batch/1`。它不启动服务、不准备仿真资产、不调用运行时大模型，也不按评测结果重新抽样。准确参数及四任务模型选择见 `examples/cloud/four-tasks/README.zh-CN.md`。

生成后的批次包含 `rpl_inference`、`rpl_runtime`、Core 绑定、结果目录和每条 `source_yaml`。机器字段仅为部署者的仓库、解释器、验证缓存、URDF/IK、端口和环境变量。OSS访问使用部署身份的标准 AWS provider chain 或明确的凭据文件，不把凭据写入模型入口。

```bash
fastsim-mission-evaluate analyze /deployment/batches/cosmetics.yaml --output /deployment/preflight/cosmetics --compile-runtime
fastsim-mission-evaluate run /deployment/batches/cosmetics.yaml
```

`analyze` 与 `run` 共用解析和 Core 绑定。`analyze --compile-runtime` 可联网读取配置、调用资产服务并由 Core 下载依赖，但不启动模型或仿真；预编译通过不等于已验证 GPU 加载。`run` 自动启动本次独占的原生模型和真实 SDK 服务，结束/异常只清理本次创建的进程，拒绝接管已占端口。续跑使用原配置和 `--resume`，不能在原批次更换代码、模型或数据。

页面默认监听回环地址。云端通过 SSH 端口转发或部署侧反向代理访问；`serve-results RESULTS_ROOT --host HOST --port PORT` 可统一读取多个任务的独立历史/运行结果。客户端的 `127.0.0.1` 与云服务器不同。

## 评分与异常口径

- Move Box/Cosmetics：通用源 YAML 导航、抓取、放置。辅助姿态调整不独立计分。放置优先显式物体目标，缺失时使用源运动学和刚性抓取关系，报告标明 `derived` 和依据；原子数不写死。
- 抓取：物体位移触发5mm、过渡1秒后，相对位置变化≤5cm、相对转角变化≤30°，连续稳定0.75秒，得100分。公共批次显式使用 `position_tolerance_m: 0.05`、`rotation_tolerance_rad: 0.5235987755982988`。该评分容差不修改模型动作或IK门槛。
- 放置：`root_distance_and_surface_gap/3`先检查物体碰撞表面到指定承接面的间隙≤5mm，再按根位置误差≤5/≤8/≤10cm给100/80/60分；不增加姿态、松爪或稳定时长门。承接对象、几何或同刻证据缺失则未知，不只凭进入10cm范围提前完成。目标四元数仍用于坐标变换和溯源。详见同目录README的承接面配置。
- 放置确认抓取：同一Run中，同物体配对的放置成功，可将对应未通过或已失败的抓取补为成功、100分。`success_basis: placement_confirmation` 标明来源为放置，`confirmed_by_place_id` 与 `placement_confirmation` 保存实际配对和证据，`independent_grasp_metrics` 保留原独立检测状态及误差。匹配要求物体、机器人、末端、尝试及源任务一致，无匹配不补、歧义拒绝；不能称为独立测得稳定夹持。水果与翻箱专用评分不应用此补记。
- 导航：同一候选目标的二维位置≤0.15m、yaw≤0.20rad，稳定0.10s，达标100分，结束未达标0分。
- Flip Box：每箱90°±10°稳定0.75s得25分、180°±10°得50分；任意一箱达180°即整条成功并提前结束，另一箱保留当前贡献。纯yaw不算翻转。
- Fruit：四水果各按当前稳定盘内状态贡献25分，全部在盘内才成功，离盘会撤分。判定使用源碰撞几何和实时盘坐标，详见本目录主说明。

通用单条分数为全部原子平均，全部原子成功且无控制失败才整条成功。每条上限300秒仿真时间，推理等待不消耗物理预算。控制器失败保留已完成分数，未完成计0；系统、相机、模型输入或物理证据异常保留未知，不伪造成模型0分。统计实时列出有效/未知/待评分母，有未知时不发布覆盖全部计划样本的最终指标。

## Record、指标与导出位置

Record 接口未修改。Mission 使用现有事件发布和 Record 生命周期保存新 Run 的执行、评分事件与物理状态；它不把原 FSR 轨迹当作模型动作。Record 相机流若配置为空，FSR不内嵌RGB；页面及视频使用本 Run 的真实图像侧录，两者分别记录。

| 位置 | 内容 |
| --- | --- |
| `generated-rpl/contract.json` | 模型、SHA、指令、动作参考和有效执行参数 |
| `generated-rpl/processes.json`、`native.log`、`sdk.log` | 服务生命周期与推理诊断 |
| `manifest.json` | 输入、代码指纹、模型与导出配置 |
| `summary.json`、`episodes.csv` | 整条分数、成功率及分母 |
| `atomic-results.csv`、`atomic-summary.csv` | 逐原子指标/分数及累计均分/成功率 |
| `episode-NNN/admission/` | 原 YAML、拆解、目标依据、规格、Core收据 |
| `episode-NNN/evaluation-result.json`、`scoring-final.json` | 同 Run 物理评分和判定 |
| `episode-NNN/recordings/`及收据声明路径 | 新 Run 原生 Record FSR、索引、事件 |
| `episode-NNN/rgb/`、`rgb-timestamps.jsonl` | 真实三视角侧录及仿真时间 |
| `dashboard.html`、`dashboard.png`、`summary.png` | 在线同模板页面、完整页面图片、汇总图片 |
| `episode-NNN/evaluation.mp4`、`all-episodes.mp4` | 单条及整批视频 |
| `artifact-manifest.json` | 完成导出后的文件清单和SHA |

正常有效结算后自动导出图片/视频。系统异常时保留已有页面、真实图像、日志与未知判定，停止诊断；不能声称未生成的整批视频或最终指标已完成。已有效结算批次可用 `rebuild-exports BATCH_DIR` 恢复展示导出，不重新推理、不改评分。

显式上传结果：

```bash
fastsim-mission-evaluate upload-results /deployment/results/cosmetics-run001 --destination s3://YOUR_BUCKET/evaluations/cosmetics/run001/ --endpoint https://YOUR_S3_ENDPOINT
```

上传使用 boto3 provider chain 的部署身份，需具备目标前缀权限；它是主动发布动作，不由模型或资产服务隐式执行。
