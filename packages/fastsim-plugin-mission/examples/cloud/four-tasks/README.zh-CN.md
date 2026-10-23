# 四任务模型评测：可移植配置示例

这些文件通过 Mission 的统一 `rpl_inference` 入口运行真实模型推理。Mission 自动生成内部配置并管理原生 RPL 服务与真实 `fastsim-model serve`；仿真使用真实 `fastsim run`。模型定义、数据选择和部署机器资源分开提供，运行时不需要大模型解释 YAML，也不需要输入 FSR。

## 文件

- `models/index.json`：四个示例模型的入口、权重 URI、指令及可核查来源。
- `models/*.rpl.yaml`：每个模型的一份 RPL 入口；其推理参数沿用对应模型合同。
- `models/cosmetics-025000.rpl.yaml`、`*.content.json`：已在线运行的化妆品 hybrid24 `025000` 模型入口与三个原始模型文件 SHA。入口直接读取 OSS 发布的 measured-reference candidate，并校验固定 SHA；内容凭据是部署校验依据，不冒充作者 export manifest。
- `prepare_model.py`：按固定模型清单准备和验证原始 checkpoint，支持断点续传；不准备仿真资产、不启动服务。
- `generate_batch.py`：只读选择 OSS 生产 Run YAML，冻结 URI/ETag/SHA 和原字节，生成评测批次；不准备仿真资产，不启动服务。
- `g2-model-resources.json`、`g2-camera-components.json`：模型 URDF/IK 资源和三个相机组件的官方 OSS URI/SHA。
- `asset-index-sources.json`：current、refresh 两套生产命名空间索引的正式来源、SHA 及部署资产库中的逻辑路径。

RPL 入口中的相对引用以 `rpl_runtime.repository_root` 为基准。部署应使用 RPL 按版本锁同步的 `repos/FastSim-Plugins`，不是另一份未同步的插件目录。配置不引用开发机目录；命令中的路径由本次云端部署提供。

Cosmetics 默认使用 hybrid24 `025000`，保持已发布 `inference-measured-reference-candidate.yaml` 原字节与 SHA `377440deb8a935cbec28e13c38a5b84d9fa2ffdaf9265be48e4e451b0aabdf68`。其动作合同为 `rc_v3/measured`、`hold_left: true`、`local/hybrid` 归一化；公共入口不添加执行覆盖。Move Box、Fruit、Flip Box 使用各自模型的 `rc_v3_1/desired`，不得把该参考语义套给化妆品模型。任务指令是 `Organize the cosmetics.`。

四个入口均使用 `simple-ik-frozen-32`：每次预测50行、执行32行，动作30Hz、物理60Hz，每行动作推进2个物理tick。checkpoint 原始 `chunk_steps: 8` 保持不变，最终执行32行由该官方预设解析得到，以 `generated-rpl/contract.json` 为准。化妆品保留左臂保持，其他任务沿用自己的合同；不把参数统一成另一模型的值。

## 部署前准备

1. 按交付的 RPL 提交与 `deps.lock.yaml` 安装代码和仿真/模型环境；本次锁定与实测的 `fastsim-plugin-model` 是 0.2.9，在仿真环境安装 Mission 的 `evaluation-paused-model`、`evaluation-video`、`evaluation-oss`、`evaluation-dashboard` 可选依赖。安装完整 extra 为 `fastsim-plugin-mission[evaluation-paused-model,evaluation-video,evaluation-oss,evaluation-dashboard]`，来源使用版本锁中同一 Plugins 提交。模型环境使用 Python 3.10、PyTorch 2.10/CUDA 12.8；仿真/SDK 环境使用 Python 3.12、PyTorch 2.11/CUDA 12.8。视频需要 FFmpeg，结果 PNG 需要 Chromium/Chrome。
2. 运行下面的 `prepare_model.py`，将指定模型原始文件下载到工作缓存并逐项验证 SHA 和字节数。脚本先验证官方 `export-manifest.json` 自身的固定 SHA，再下载其文件列表；化妆品先验证入口引用的内容凭据，再下载其中三个原始文件，不生成伪造的 export manifest。不递归同步 checkpoint，不下载优化器等训练恢复载荷。
3. 从 `g2-model-resources.json` 的 OSS URI 下载并校验 URDF/IK 配置到部署机器的目录，绑定其 URDF 文件和 `configs` 目录。模型 tokenizer 使用部署机器自己的 Hugging Face 缓存及合法访问凭据。
4. 资产始终来自指定 OSS。云端机器可把已有 OSS 只读挂载/缓存目录作为 Core 本地资产库，并提供该机器正常的 FastSim project；也可使用已有 FastSim Data Service。二选一，不要求为评测另行部署服务。资产库应含生产 YAML 引用的场景、机器人、物体及传递资源，登记 current 与 refresh 两套完整生产索引，并登记 `g2-camera-components.json` 中三个相机声明。current 索引自身不含相机，也不覆盖 refresh 的独立组件命名空间。

FastSim 锁定版本原生支持 `fastsim run --project PROJECT --asset-library WORKER_ASSET_ROOT`，以及可选的 `--data-service URL --asset-library LIBRARY_ID`。前者的目录是**当前云端节点从 OSS 获得的挂载或缓存**，不引用开发者机器。后者由 Core 获取服务已发布的不可变快照。两者均由 Core 做绑定、资源完整性校验及加载，Mission 只做评测。

这里不提供资产挂载、扫描或下载器。部署准备方须先提供可读取的完整 OSS 目录及注册配置，或可用的已发布服务库；生成器不会自行创建它们。锁定 Core 没有 `fastsim assets prepare` 命令，也不直接签名读取 `s3://` 资源。独立 `fastsim-assets sync-s3` 仅刷新目录元数据，不能单独完成带 SHA 的快照发布，不应当作评测前的一键资产准备命令。未实际测试的云端挂载或服务不能仅凭生成批次成功就认为已可运行。

OSS 读取使用 boto3 的标准环境变量、profile 或云工作负载角色。密钥不写入示例、批次或报告。

## 准备模型与独立 Hugging Face 缓存

在已安装的 RPL 根目录运行。`RPL_ROOT`、`WORK_ROOT`、`SIM_PYTHON`、`MODEL_PYTHON` 均由本次部署提供；解释器应指向各自虚拟环境的 `bin/python`。以下准备以化妆品模型为例：

```bash
EXAMPLES="$RPL_ROOT/repos/FastSim-Plugins/packages/fastsim-plugin-mission/examples/cloud/four-tasks"
CHECKPOINT_CACHE="$WORK_ROOT/cache/checkpoints/cosmetics-025000"
SIM_BIN="$(dirname "$SIM_PYTHON")"

"$SIM_PYTHON" "$EXAMPLES/prepare_model.py" \
  --task cosmetics --checkpoint-cache "$CHECKPOINT_CACHE" \
  --receipt "$WORK_ROOT/audit/cosmetics-model.json"

"$MODEL_PYTHON" "$RPL_ROOT/scripts/evaluation/prepare_pi05_hf.py" \
  --rpl-repository "$RPL_ROOT" --python "$MODEL_PYTHON" \
  --hf-home "$WORK_ROOT/cache/huggingface" \
  --receipt "$WORK_ROOT/audit/pi05-hf.json"

export HF_HOME="$WORK_ROOT/cache/huggingface"
export HF_HUB_OFFLINE=1
export TRANSFORMERS_OFFLINE=1
```

模型准备的默认 OSS endpoint 为京东云内网 `https://s3-internal.cn-north-1.jdcloud-oss.com`，区域 `cn-north-1`；其他网络位置用 `--oss-endpoint`、`--oss-region` 显式指定，按需要提供 `--oss-profile`。参数与 YAML 生成器一致，访问身份由部署方准备。

HF 准备工具按已锁定 RPL 的官方资源版本下载 tokenizer/processor，并离线验证加载；不下载基础网络权重。部署账号须已取得 PaliGemma 访问授权，通过 `HF_TOKEN` 提供合法访问身份。工具不接受许可、不把令牌写入收据。若部署运行库需要明确目录，使用该工具的 `--probe-library-path` 指向部署机器的运行库。后续 `analyze`、`run` 必须继承上面相同的 `HF_HOME` 与离线变量，不能改用旧缓存。

已有 checkpoint 也会实际重新计算文件 SHA 后才复用。中断的 `.download.part` 可以按字节范围续传，完成 SHA 与大小校验后才原子改名为正式文件；不完整内容不会被当成模型。只核查缓存、不发起 OSS 请求：

```bash
"$SIM_PYTHON" "$EXAMPLES/prepare_model.py" \
  --task cosmetics --checkpoint-cache "$CHECKPOINT_CACHE" \
  --receipt "$WORK_ROOT/audit/cosmetics-model-recheck.json" --verify-only
```

准备收据位于 checkpoint 目录以外，保存固定模型 URI、权重来源、指令来源、逐文件 SHA/字节数和下载/缓存命中状态。官方模型目录包含原始 manifest 本身和它列出的全部文件，原始训练目录保留三个原文件。示例 RPL 入口与 Cosmetics 内容凭据由版本锁中的 Plugins 仓库提供。Cosmetics 原始 candidate inference 从入口所列 OSS URI 读取并校验 SHA，其中 `scene` 是发布者元数据，不作为实际仿真输入打开；实际场景始终由单独冻结的生产 Run YAML 决定。指令由 `models/index.json` 显式传入，不需要额外下载 FSR 或自行寻找训练任务指令。

## 化妆品抽取五条生产 YAML

接着运行。其余环境变量填写云端机器的部署位置；`CHECKPOINT_CACHE` 使用上一步已校验目录。

```bash
EXAMPLES="$RPL_ROOT/repos/FastSim-Plugins/packages/fastsim-plugin-mission/examples/cloud/four-tasks"

"$SIM_PYTHON" "$EXAMPLES/generate_batch.py" \
  --task cosmetics \
  --source-prefix s3://jdcloud-embody-data/assets/benchmark-assets/data/run_configs/production/qiaoning-station-native/20261001/cosmetics/ \
  --count 5 --seed 20261023 \
  --repository-root "$RPL_ROOT" \
  --model-python "$MODEL_PYTHON" --sdk-python "$SIM_PYTHON" \
  --checkpoint-cache "$CHECKPOINT_CACHE" \
  --urdf "$MODEL_URDF" --ik-config-directory "$MODEL_IK_CONFIGS" \
  --project "$FASTSIM_PROJECT" --asset-library "$FASTSIM_ASSET_ROOT" \
  --bundle-directory "$WORK_ROOT/configs/cosmetics-run001" \
  --output-directory "$WORK_ROOT/results/cosmetics-run001" \
  --results-root "$WORK_ROOT/results"

"$SIM_BIN/fastsim-mission-evaluate" analyze "$WORK_ROOT/configs/cosmetics-run001/batch.yaml" \
  --output "$WORK_ROOT/preflight/cosmetics-run001" --compile-runtime

"$SIM_BIN/fastsim-mission-evaluate" run "$WORK_ROOT/configs/cosmetics-run001/batch.yaml"
```

脚本先冻结抽样，再获取和解析所选文件；不会按得分或解析结果重新挑选。运行目录必须是新的，已有冻结清单绝不覆盖。`selection.json`、`sources.json` 和 `sources/` 保存输入证据。抽样 seed 和模型 seed 是不同参数；模型 seed 保留在 RPL 入口中。每条最多 300 秒仿真时间，推理等待不计作物理推进时间。

`FASTSIM_PROJECT` 是当前 worker 的 `fastsim-project/1` 配置，`FASTSIM_ASSET_ROOT` 是其 OSS 挂载/缓存根。两者必须已存在。若部署已有资产服务，把这两个参数替换为下列一行；`--project` 与 `--data-service` 不可同时使用：

```bash
  --data-service "$FASTSIM_DATA_SERVICE" --asset-library "$FASTSIM_ASSET_LIBRARY_ID"
```

服务模式的 URL/库 ID 是部署参数，不能填 OSS bucket URI；按需要通过 `FASTSIM_DATA_TOKEN` 提供服务令牌。本地 project 模式不需要这个令牌。

脚本还支持 `--source-list inputs.json` 替代 prefix，格式如下；也支持文本每行 `URI SHA256`。完整显式清单保留给定顺序，指定更小 count 时才按 seed 抽样。

```json
{
  "sources": [
    {"uri": "s3://bucket/approved-production-run.yaml", "sha256": "64位小写SHA256"}
  ]
}
```

## 其他三个任务

先为该任务选独立的 checkpoint 缓存，用 `prepare_model.py --task move_box`、`fruit` 或 `flip_box` 准备并验证，然后为 `generate_batch.py` 选择同一个任务、对应 checkpoint 缓存和经任务负责人确认的生产 Run YAML 清单或 prefix。模型入口及指令由 `models/index.json` 确定，生成器不覆盖它们的 preset、mode 或重锚定设置。

四个任务已有明确的生产输入范围。`models/index.json` 保存这些来源元数据，调用生成器时仍须显式传 `--source-prefix` 或 `--source-list`：

| `--task` | 模型步数 | 已授权生产 Run YAML prefix（均为 `s3://jdcloud-embody-data/` 下） |
| --- | --- | --- |
| `move_box` | 新 desired-static `050000` | `assets/benchmark-assets/data/run_configs/production/qiaoning-station-native/20261001/move_box/` |
| `fruit` | fruit-refresh `025000` | `users/wangchenshuo/scenes/fruit-refresh-20261021/production/` |
| `flip_box` | flipbox-refresh `060000` | `users/wangchenshuo/scenes/flipbox-refresh-20261021/production/` |
| `cosmetics` | hybrid24 `025000` | `assets/benchmark-assets/data/run_configs/production/qiaoning-station-native/20261001/cosmetics/` |

每个任务使用独立的 checkpoint 缓存、批配置目录和结果目录。模型发布的 `evaluation.yaml` 是 RPL 模型入口，不能代替生产 Run YAML；仅含场景的 YAML 也不能自动提供通用抓取/放置的任务目标。

导航、抓取、放置由 Mission 的通用生产 YAML 解析器确定数量与目标；放置优先读物体目标，缺失时按源机器人运动学及抓取关系推导并保存依据。水果、翻箱沿用当前 Mission 的任务物理规则。批次按任务分别统计。

## 当前通用评分标准（Mission 0.1.32）

抓取保持物体移动触发5mm、过渡1秒、相对位姿连续稳定0.75秒；默认相对位置变化容差为5cm，旋转变化容差为30°。生成器在 `scoring.grasp_overrides` 中显式写入 `position_tolerance_m: 0.05`、`rotation_tolerance_rad: 0.5235987755982988` 与 `stability_duration_s: 0.75`。这些是评分容差，不改变模型动作、机器人控制或IK门槛。

新编译的通用放置声明 `placement_policy: root_distance_only/2`，仅判断物体根位置到目标的三维距离≤10cm，不要求物体朝向、开爪或稳定等待。≤5cm得100分，超过5cm至8cm得80分，超过8cm至10cm得60分，超过10cm得0分。源四元数及夹爪声明仍可用于坐标变换、任务配对和来源解释，不参与当前放置达标。

同一物体配对的放置原子成功后，若对应抓取尚未通过或已失败，补记其成功、100分，报告以 `success_basis: placement_confirmation` 标明来源为放置，`confirmed_by_place_id` 指向达标放置，`placement_confirmation` 保存匹配身份、距离和时刻，`independent_grasp_metrics` 保留独立抓取的原始状态及误差。物体、机器人、末端、尝试及源任务必须匹配；缺少配对不补分、歧义拒绝。这不是独立测得的稳定抓取。单条总分仍为全部通用原子得分的平均；所有原子成功且没有控制执行失败或仿真超时才整条成功。水果四项在盘得分、翻箱角度及稳定时长继续沿用各自专用规则。旧规格没有新 `placement_policy` 时仍保留其旧位置/姿态及松爪/稳定规则。历史结果按其冻结规则读取，不覆盖或重新命名旧数据。

## Core project 与 OSS 目录结构

Core 的本地 `asset_library` 没有另一套资产格式：它是保存官方相对路径的目录。例如，OSS 的 `assets/benchmark-assets/data/task-specializations/.../current/components/index.yaml` 对应 worker 资产根下的 `task-specializations/.../current/components/index.yaml`。组件里的相对 USD、纹理、机器人引用继续按原目录关系解析，不能只挂载 `current/assets/` 后丢掉组件或其他传递目录。

原生 project 的职责是注册组件索引和允许访问的目录。以下是结构示意；这些索引及文件应由部署准备方从 OSS 提供，路径按其 worker 实际布局填写，不由本示例生成器创建：

```yaml
schema: fastsim-project/1
installed_packages: true
offline: true
cache_dir: .fastsim/cache
trusted_roots:
  - assets-library
registries:
  - name: qiaoning-current
    path: assets-library/task-specializations/qiaoning-station-native/current/components/index.yaml
  - name: qiaoning-refresh
    path: assets-library/task-specializations/qiaoning-station-native/20261021-four-task-refresh-v1/components/index.yaml
  - name: g2-official-cameras
    path: configs/g2-official-cameras.index.yaml
```

这个示意假设 project 存在于 worker 的 `.fastsim/project.yaml`，因此相对路径基准为 worker 根。前两个索引来自下列官方发布；第三个相机索引须登记 `g2-camera-components.json` 列出的三个官方相机 manifest 及其 SHA，并指向当前 worker 从 OSS 获得的真实文件。`installed_packages: true` 从同一环境已安装的包注册 Mission、暂停 Model Host、Record 与 SDK adapter。`offline: true` 禁止 Core 的 HTTPS 下载；OSS 文件系统挂载自己的读取行为由部署侧管理。这些都是 Core 的正常配置，不改变源生产 YAML 或评分规则。


两套完整生产索引的正式来源如下，详细文件身份见 `asset-index-sources.json`：

- current：`s3://jdcloud-embody-data/assets/benchmark-assets/data/task-specializations/qiaoning-station-native/current/components/index.yaml`，SHA `df1fb437f400f9709dcb97349016363c4b39a8e16105173534e50cc963085194`。
- refresh：正式内容对象 `s3://jdcloud-embody-data/assets/benchmark-assets/data/.objects/qiaoning-four-task-refresh-20261021-v4/c0c948a7d88deaf4cfa22a22842214ed6d9004fa364eb945cfaeee669b255ffd`，SHA `c0c948a7d88deaf4cfa22a22842214ed6d9004fa364eb945cfaeee669b255ffd`。其发布逻辑位置是 `task-specializations/qiaoning-station-native/20261021-four-task-refresh-v1/components/index.yaml`。

refresh 以内容寻址对象发布，索引中的 manifest 路径及 manifest 中的模型/纹理路径仍相对于上述逻辑目录。部署方应提供已发布并保持这些逻辑路径的完整资产库或 Core DataService 快照；project 登记的是该逻辑库中的两个索引。直接把 `.objects/<hash>` 当索引位置，或仅挂载未提供逻辑映射的 OSS `data/` 根，不满足这个目录合同。示例不依赖开发机的 `native-selected.index.yaml`，也不会重建、补齐或替换场景资产。

## 查看与保存结果

控制台打印本次实时页面地址。云端可以使用 SSH 端口转发，或由部署方代理页面。统一结果入口可运行：

```bash
"$SIM_BIN/fastsim-mission-evaluate" serve-results "$WORK_ROOT/results" --host 0.0.0.0 --port 8767
```

每批保存 `summary.json`、`episodes.csv`、`atomic-results.csv`、`atomic-summary.csv`、`dashboard.html`、`dashboard.png`、`summary.png`、`all-episodes.mp4` 和 `artifact-manifest.json`。每条保存物理指标、评分、原子任务状态、三视角视频/结果图及新产生的原生 Record 记录。`generated-rpl/contract.json` 给出真正生效的模型与动作合同，`processes.json` 记录托管服务生命周期。Record 代码无需修改。

只有明确指定目的地时才上传已完成结果：

```bash
"$SIM_BIN/fastsim-mission-evaluate" upload-results "$WORK_ROOT/results/cosmetics-run001" \
  --destination "$RESULTS_OSS_PREFIX" --endpoint "$OSS_ENDPOINT"
```

该上传接口使用 boto3 标准凭据链。评测运行结束后由 Mission 退出本次自建模型服务；结果页面仍可读取历史产物。
