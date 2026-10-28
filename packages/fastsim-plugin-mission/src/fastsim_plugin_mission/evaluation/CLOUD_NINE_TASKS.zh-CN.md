# 九任务模型评测云端部署与运行说明

本文面向云端部署和批量评测人员，说明如何使用公开仓库安装环境、接入自行选择的模型和生产 Run YAML、启动实时评测并读取完整结果。覆盖 move_box、flip_box、fruit、cosmetics、1a、1b、1c、1d、1e。模型权重与任务 YAML 由部署方选择并填入变量，本文不指定其存储地址。

Mission 0.1.45 负责读取任务语义、观察仿真状态和输出评分。RPL 负责模型的加载、动作解码与执行预设；Mission 管理实际的 fastsim-model serve 与 fastsim run 进程。FastSim Core 负责资产绑定、资源检查与仿真启动。Record 保留原生记录，Mission 在批次目录保存汇总、网页、图片、视频与可追溯配置。运行和任务解析均不调用大模型。

## 一 部署目录与输入

所有目录均由云端自己创建。下面的 EVAL_WORK_ROOT 必须是云端可写的绝对路径，不能指向其他机器的工作区。RPL_REV 使用本次交付指定的固定提交，其他仓库通过该提交的 deps.lock.yaml 对齐。

```bash
export EVAL_WORK_ROOT="云端可写的绝对工作目录"
export RPL_REV="交付指定的 RPL 完整提交 SHA"
export RPL_ROOT="$EVAL_WORK_ROOT/robot-policy-lab"
export BOOT_ENV="$EVAL_WORK_ROOT/envs/bootstrap"
export MODEL_ENV="$EVAL_WORK_ROOT/envs/model"
export SIM_ENV="$EVAL_WORK_ROOT/envs/sim"
export XDG_CACHE_HOME="$EVAL_WORK_ROOT/cache"
export FASTSIM_ASSETS_CACHE="$EVAL_WORK_ROOT/cache/fastsim-assets"
export HF_HOME="$EVAL_WORK_ROOT/cache/huggingface"
export MODEL_RESOURCES="$EVAL_WORK_ROOT/cache/model-resources"
export WORKER_CACHE="$EVAL_WORK_ROOT/cache/checkpoints"
export WORKER_INPUTS="$EVAL_WORK_ROOT/inputs"
export WORKER_AUDIT="$EVAL_WORK_ROOT/audit"
export RESULTS_ROOT="$EVAL_WORK_ROOT/results"
export OSS_ENDPOINT="云端使用的 OSS HTTPS endpoint"
export OSS_REGION="云端使用的 OSS region"
mkdir -p "$WORKER_AUDIT" "$WORKER_INPUTS" "$RESULTS_ROOT" \
  "$FASTSIM_ASSETS_CACHE" "$XDG_CACHE_HOME"
```

RESULTS_ROOT 应位于云端持久化或共享存储中，供作业结束后统一读取和展示。

部署方另行提供 CHECKPOINT_URI、模型入口或配套模型清单、SOURCE_LIST、任务对应的 Core 项目或资产服务绑定。SOURCE_LIST 是云端文件，每行放一条原始生产 Run YAML 的 OSS URI，可在同一行附其 SHA256；不同任务分别建立清单。不要将 RPL 推理入口 YAML 当作生产 Run YAML。

OSS 凭据使用云端工作负载角色、AWS 标准环境变量或挂载的凭据 profile。HF 访问凭据通过当前进程环境提供。配置文件、运行参数中的 URL 和环境配置不保存密钥。

## 二 安装公开仓库与运行环境

运行节点需具备兼容 CUDA 12.8 的 NVIDIA 驱动、CUDA 工具链、C++ 编译器与运行库、Python 3.10、Python 3.12、Git、FFmpeg 和 ffprobe，并具备相应的 Isaac 使用授权。模型与仿真分别使用独立环境。

```bash
git clone https://github.com/duudual/robot-policy-lab.git "$RPL_ROOT"
git -C "$RPL_ROOT" checkout --detach "$RPL_REV"
python3.10 -m venv "$BOOT_ENV"
"$BOOT_ENV/bin/python" -m pip install -e "$RPL_ROOT"
(cd "$RPL_ROOT" && "$BOOT_ENV/bin/rpl" repos sync \
  OpenTau FastSim-Model FastSim FastSim-Plugins \
  UniRoboSim UniRoboSim-isaaclab IsaacLab curobo)
bash "$RPL_ROOT/scripts/evaluation/install_cloud_env.sh" \
  --model-env "$MODEL_ENV" --sim-env "$SIM_ENV" \
  --model-python python3.10 --sim-python python3.12 \
  --audit-directory "$WORKER_AUDIT/install" --with-browser
export PATH="$SIM_ENV/bin:$PATH"
```

安装脚本读取锁定版本，安装普通 Mission 等插件包，并校验和应用仓库已公开的 OpenTau 与 IsaacLab 配套补丁。安装审计保存在 WORKER_AUDIT/install。1e 使用的流体后端提交已在依赖锁内固定，repos sync 可直接获取该公开提交。

## 三 准备模型公共依赖

PI0.5 使用固定版本的 tokenizer 和 processor。使用有相应访问权限的账户提供 HF_TOKEN 后执行以下命令。工具只准备这些公共推理资源，模型参数来自部署方选定的 checkpoint。

```bash
"$MODEL_ENV/bin/python" "$RPL_ROOT/scripts/evaluation/prepare_pi05_hf.py" \
  --rpl-repository "$RPL_ROOT" --python "$MODEL_ENV/bin/python" \
  --hf-home "$HF_HOME" --receipt "$WORKER_AUDIT/hf.json"
export HF_HOME
export HF_HUB_OFFLINE=1
export TRANSFORMERS_OFFLINE=1
"$SIM_ENV/bin/python" "$RPL_ROOT/scripts/evaluation/prepare_model_resources.py" \
  --directory "$MODEL_RESOURCES" \
  --receipt "$WORKER_AUDIT/model-resources.json" \
  --oss-endpoint "$OSS_ENDPOINT" --oss-region "$OSS_REGION"
```

model-resources.json 返回 urdf 和 ik_config_directory。将这两个返回值分别设为 MODEL_URDF 和 MODEL_IK_DIR。它们是模型计算所需的运动学文件；仿真场景资产仍由 Core 加载。

## 四 接入模型入口

每个模型需提供与其动作定义、归一化数据、机器人和执行预设一致的 RPL 入口。不得通过更换任务名称，把其他动作语义的权重套进已有入口。以下两类模型准备方式均使用公开文件和当前云端生成的缓存。

### 原始权重的配套入口

RPL 已发布翻箱、化妆品与搬箱三份 serving-inputs.json，包含入口、原始推理元数据、权重内容约束和来源哈希。分别使用对应模型的 CHECKPOINT_URI 执行，不要执行元数据中原作者的生产脚本。

```bash
# 翻箱模型对应的配套清单
export MODEL_INPUTS=configs/checkpoints/ceiling-flipbox-55000-c4/serving-inputs.json
"$SIM_ENV/bin/python" -m fastsim_plugin_mission.evaluation.model_prepare \
  --repository-root "$RPL_ROOT" --model-inputs "$MODEL_INPUTS" \
  --checkpoint-uri "$CHECKPOINT_URI" \
  --checkpoint-cache "$WORKER_CACHE/flip_box" \
  --output "$WORKER_INPUTS/flip_box/model" \
  --case test-layout000-appearance02-seed42 \
  --endpoint "$OSS_ENDPOINT" --region "$OSS_REGION"

# 化妆品模型对应的配套清单
export MODEL_INPUTS=configs/checkpoints/cosmetics-015000-measured/serving-inputs.json
"$SIM_ENV/bin/python" -m fastsim_plugin_mission.evaluation.model_prepare \
  --repository-root "$RPL_ROOT" --model-inputs "$MODEL_INPUTS" \
  --checkpoint-uri "$CHECKPOINT_URI" \
  --checkpoint-cache "$WORKER_CACHE/cosmetics" \
  --output "$WORKER_INPUTS/cosmetics/model" \
  --endpoint "$OSS_ENDPOINT" --region "$OSS_REGION"
```

搬箱原始权重的配套清单使用如下命令，保持对应的 C4 执行设置。清单记录权重与同系列发布元数据各自的来源，并逐项核验模型结构和归一化数据。

```bash
"$SIM_ENV/bin/python" -m fastsim_plugin_mission.evaluation.model_prepare \
  --repository-root "$RPL_ROOT" \
  --model-inputs configs/checkpoints/ceiling-movebox-055000-c4/serving-inputs.json \
  --checkpoint-uri "$CHECKPOINT_URI" \
  --checkpoint-cache "$WORKER_CACHE/move_box" \
  --output "$WORKER_INPUTS/move_box/model" --case movebox-seed42 \
  --endpoint "$OSS_ENDPOINT" --region "$OSS_REGION"
```

输出包含 selection.json、model.rpl.yaml、inference.yaml、model-content.json 和 prepare-receipt.json。selection.json 是后续批次生成的模型输入。原始元数据不改写；云端派生推理文件只剔除原作者的 scene 和 dataset 路径信息，保留动作、归一化和执行设置。翻箱保留 desired rc_v3.1 与 C4 hold120；化妆品保留作者发布的 measured rc_v3 和左臂保持设置。

这些清单校验指定模型内容。换用其他权重时，应选取发布方为该模型提供的配套清单，或使用下面的完整 export 接口。

### 其他完整模型导出

完整 RPL 导出需包含原始 export-manifest.json 和全部被其列出的模型、配置与元数据文件。使用云端对象存储客户端把自行选择的目录完整复制到 WORKER_CACHE 下，保持文件内容不变，并从模型发布方取得可信的 EXPORT_MANIFEST_SHA256。下方复制示例要求云端已安装和配置 AWS CLI，也可使用部署方已有的 OSS 客户端完成相同的目录复制。

```bash
aws --endpoint-url "$OSS_ENDPOINT" --region "$OSS_REGION" s3 cp \
  "${CHECKPOINT_URI%/}/" "$WORKER_CACHE/$TASK_FAMILY/" --recursive
```

后续使用 --rpl-entry 指定 RPL 仓库中的对应入口，--checkpoint-uri 指定此次选择的模型，--checkpoint-cache 指向本云端缓存，--export-manifest-sha256 固定导出清单。入口有多组不同 seed 或执行设置时，用 --case 选择一组；工具在云端派生单组入口并保留原入口哈希。

采用标准 hybrid 动作定义且需要 C4 执行预设的完整导出，可使用仓库中的通用入口。动作基准、频率和归一化仍从选定 export 读取，不借用其他模型的原作者本机配置。

```bash
export RPL_ENTRY=configs/infer/mission-pi05-hybrid-c4-hold120.yaml
export RPL_CASE=mission-seed42
```

## 五 绑定云端仿真资产

任务 YAML 使用的组件索引、机器人、物体、场景和相机组件应来自同一份生产资产发布。Core 的项目注册表负责解释组件引用，资产库负责解释 asset URI；OSS 上存在文件并不等于任意项目已经注册了这些组件。

Core 原生绑定有两种方式，选择其一即可。资产与索引由云端部署侧按生产发布准备，Mission 不下载、检查或修复仿真资产。

| 方式 | 批次生成参数 | 云端提供的内容 |
| --- | --- | --- |
| 已部署 Core 资产服务 | --data-service 和 --asset-library | HTTP 服务地址及其已注册库 ID |
| Core 项目与云端资产目录 | --project 和 --asset-library | 本云端项目文件及其完整 OSS 挂载或 Core 缓存目录 |

资产服务方式的 asset-library 是库 ID；目录方式的 asset-library 是云端目录，不能直接填一个 s3 URI。目录方式应保留生产项目、组件清单与资产的相对结构。四定台公共资产注册可使用 RPL 的 configure_worker_project.py；1a–1e 保留各自生产包的资产组件注册表，并加入对应三相机组件。云端评测项目启用 installed_packages 并从本次锁定安装读取运行插件；生产包附带的旧 production-runtime 注册表不加入评测项目，避免覆盖当前运行插件。

四定台可在云端已有完整逻辑资产库上生成注册配置，命令如下。此工具只写 Core 项目与相机索引，不复制或下载场景资产。

```bash
"$SIM_ENV/bin/python" "$RPL_ROOT/scripts/evaluation/configure_worker_project.py" \
  --asset-root "$CORE_LIBRARY_ROOT" --project "$CORE_PROJECT" \
  --receipt "$WORKER_AUDIT/core-project.json" --validate
```

1a–1e 的生产包使用原项目注册其场景资产。把 PRODUCTION_PROJECT 设为云端生产包自带的项目文件，CORE_LIBRARY_ROOT 设为该任务资产库，CAMERA_LIBRARY_ROOT 设为包含公开三相机组件的公共库，再生成评测项目。此模式只派生配置索引，保留资产及 manifest 原文件，运行组件从本次安装获取。

```bash
"$SIM_ENV/bin/python" "$RPL_ROOT/scripts/evaluation/configure_worker_project.py" \
  --source-project "$PRODUCTION_PROJECT" \
  --asset-root "$CORE_LIBRARY_ROOT" --camera-library "$CAMERA_LIBRARY_ROOT" \
  --project "$CORE_PROJECT" \
  --receipt "$WORKER_AUDIT/source-core-project.json" --validate
export SOURCE_RESOURCE_BASE="$("$SIM_ENV/bin/python" -c \
  'import json,sys;print(json.load(open(sys.argv[1]))["source_root"])' \
  "$WORKER_AUDIT/source-core-project.json")"
```

生产 YAML 中存在 assets/planning 等相对运动学资源引用时，批次生成追加 --source-resource-base "$SOURCE_RESOURCE_BASE"。该目录是当前云端生产包的逻辑根，供只读任务目标解析；源 YAML 可独立缓存在 batch-inputs/sources 中，无需把资产复制到 YAML 缓存旁。asset URI 和资源 SHA 校验仍走 Core。已使用完整 asset URI 的生产配置无需此参数。

CORE_PROJECT 使用云端工作目录下的 .fastsim/project.yaml 形式。使用统一 G2 入口时，Core 注册表必须包含 sensor://fastsim-demo/g2-official-head-rgb@1.0.0、对应的 left-hand-rgb 和 right-hand-rgb 三个组件。相机声明和标定来自发布的组件与 RPL 绑定，不能用其他机器的临时相机文件替代。

## 六 按任务选择评测配置

```bash
export CLOUD_EXAMPLES="$RPL_ROOT/repos/FastSim-Plugins/packages/fastsim-plugin-mission/examples/cloud/nine-tasks"
```

| 任务 | 评测任务来源 | 附加配置 |
| --- | --- | --- |
| move_box | 源 YAML 的导航 抓取 放置语义 | 按源机器人选择目标组 |
| cosmetics | 源 YAML 动态解析任务数量与目标 | 按源机器人选择目标组 |
| flip_box | 源场景中声明的翻转物体 | 使用匹配的翻箱模型入口 |
| fruit | 源场景中声明的水果与容器 | 使用匹配的水果模型入口 |
| 1a 1c 1d | 源 YAML 的导航 抓取 放置语义 | pick-place-joint-groups.yaml |
| 1b | 源 YAML 的抓取与放置语义 | 1b-runtime.yaml |
| 1e | 源 YAML 任务加显式接咖啡语义 | 1e-runtime.yaml 与 1e-semantics.yaml |

这些模板定义接口绑定，不固定抓取或放置的数量。源任务图中的规划、位姿调整、关节调整和辅助开爪等待不单独作为评测任务。放置优先读取作者给出的物体目标；目标缺失时按原机器人运动学和抓取关系推导，并保存依据。1b 使用已选定的位置放置口径，其余 place 保留相应的目标表面距离规则。

G2 标准双臂组件可使用默认 left_curobo 和 right_curobo。生产机器人分别声明 arm 与 gripper 组时，使用模板的 joint_target_bindings。源机器人仅声明 OP3e 夹爪基座而未声明 flange link 时，模板的 camera_mount_bindings 使用经固定关节变换核对的等价腕相机外参，保持相机物理位置和标定；head 及相机内参保持原配置。Mission 会通过实际选中的 Core manifest 验证关节顺序和单位，再拆分同一组动作下发，不替换源机器人。

1e 模板还显式排除生产期的 scene_tick_observer 调试插件；仅在派生模型 Run 中排除，原始 YAML 和实际排除项的哈希保留在 admission。模型、Record 与环境机制插件不在排除范围内。

1e 模板中的按钮、杯子、流体、出液口及源动作节点必须与选定生产 YAML 一致。换用不同组件命名的生产发布时，更新这些显式绑定。接咖啡作为补充语义加入，源 YAML 的抓取和放置仍由通用解析器生成；杯内区域从实际杯子碰撞几何读取，无需拷贝本机预计算数据。

启动 1e 时，把对应生产包的流体环境参数导出到启动评测的父进程，保证实际 fastsim run 能继承。当前流体生产版本使用如下配置，仅在 1e 的独立启动会话中设置。

```bash
export UNIROBOSIM_ISAACLAB_FLUID_RENDER_MODE=isosurface
export UNIROBOSIM_ISAACLAB_FLUID_MAX_VELOCITY=2
export UNIROBOSIM_ISAACLAB_FLUID_MAX_DEPENETRATION_VELOCITY=1
export UNIROBOSIM_ISAACLAB_FLUID_DAMPING=10
export UNIROBOSIM_ISAACLAB_FLUID_COHESION=0
export UNIROBOSIM_ISAACLAB_FLUID_ADHESION=0
export UNIROBOSIM_ISAACLAB_FLUID_FRICTION=0.2
export UNIROBOSIM_ISAACLAB_FLUID_CFL=1
```

## 七 冻结批量输入

每个任务分别准备批次，保存为独立输出目录。以下示例使用已完成 model_prepare 的 selection.json 和 Core 资产服务。TASK_FAMILY、SOURCE_LIST、PREPARED_MODEL、CORE_DATA_SERVICE、CORE_LIBRARY_ID、MODEL_URDF、MODEL_IK_DIR 均由云端填写。COUNT 是本次抽取数量，不影响评分规则。

```bash
"$SIM_ENV/bin/python" -m fastsim_plugin_mission.evaluation.cloud_batch \
  --task "$TASK_FAMILY" --prepared-model "$PREPARED_MODEL" \
  --source-list "$SOURCE_LIST" --count "$COUNT" --seed 42 \
  --repository-root "$RPL_ROOT" \
  --model-python "$MODEL_ENV/bin/python" \
  --sdk-python "$SIM_ENV/bin/python" \
  --urdf "$MODEL_URDF" --ik-config-directory "$MODEL_IK_DIR" \
  --data-service "$CORE_DATA_SERVICE" --asset-library "$CORE_LIBRARY_ID" \
  --bundle-directory "$WORKER_INPUTS/$TASK_FAMILY/batch-inputs" \
  --output-directory "$RESULTS_ROOT/$TASK_FAMILY/batch-001" \
  --results-root "$RESULTS_ROOT" --max-sim-seconds 300 \
  --native-port 50375 --sdk-port 9075 --dashboard-port 8766 \
  --oss-endpoint "$OSS_ENDPOINT" --oss-region "$OSS_REGION"
```

目录绑定方式把 --data-service 参数替换为 --project "$CORE_PROJECT"，--asset-library 改为 "$CORE_LIBRARY_ROOT"。完整 export 模型把 --prepared-model 一项替换为以下参数。

```bash
--rpl-entry "$RPL_ENTRY" --checkpoint-uri "$CHECKPOINT_URI" \
--checkpoint-cache "$WORKER_CACHE/$TASK_FAMILY" \
--export-manifest-sha256 "$EXPORT_MANIFEST_SHA256" \
--case "$RPL_CASE"
```

1a、1c、1d 追加 --runtime-settings "$CLOUD_EXAMPLES/pick-place-joint-groups.yaml"；1b 追加 --runtime-settings "$CLOUD_EXAMPLES/1b-runtime.yaml"；1e 同时追加 --runtime-settings "$CLOUD_EXAMPLES/1e-runtime.yaml" 和 --evaluation-yaml "$CLOUD_EXAMPLES/1e-semantics.yaml"。其他机器人使用其实际兼容的目标组配置。

也可用 --source-prefix "$SOURCE_PREFIX" 替换 --source-list，从云端手动指定的生产目录抽样；目录必须以斜线结束，并提供 --count。工具先固定所选 URI 和 ETag，再读取原始 YAML、核验大小和 SHA256。生成的 selection.json、sources.json 与 batch.yaml 保留此次输入，不能用新的抽样覆盖原目录。

## 八 启动在线评测与批量队列

```bash
export BATCH_CONFIG="$WORKER_INPUTS/$TASK_FAMILY/batch-inputs/batch.yaml"
"$SIM_ENV/bin/python" -m fastsim_plugin_mission.evaluation.batch_cli \
  analyze "$BATCH_CONFIG" \
  --output "$WORKER_AUDIT/$TASK_FAMILY" --compile-runtime
"$SIM_ENV/bin/python" -m fastsim_plugin_mission.evaluation.batch_cli \
  run "$BATCH_CONFIG" --port 8766
```

analyze 使用正式代码检查任务拆解、模型契约和最终运行依赖，不启动模型或仿真。run 自动启动本批次的 RPL 原生推理服务和真实 fastsim-model serve，随后以真实 fastsim run 执行生产场景并接入只读 Mission 观察器；任务结束后清理本批次启动的模型服务。读取观测后暂停物理推进，收到动作后恢复并执行对应动作。异常和超时按现有生命周期收尾。

当前 PI0.5 hybrid 入口的动作采样为 30 Hz，物理与关节控制为 60 Hz，每个模型动作对应两个物理步。按 RPL 执行预设进行 chunk 推理，网络调用频率与动作采样频率不同。三相机正常采样为 30 Hz，网页和视频按批次的采集频率展示。

九个任务分别生成 batch.yaml 后，按需要的顺序串行执行。每个进程使用独立输出目录；同一组服务端口可在前一批结束后复用。并发执行时需分别配置 GPU、服务端口、网页端口、输出目录和环境变量。断点继续使用原配置与原输出目录执行 run --resume。

## 九 实时页面与统一结果入口

运行中的批次页面位于运行节点的 8766 端口，实时展示三相机、当前子任务状态、已完成条目的汇总和各条明细。另开终端建立统一结果入口，读取同一 RESULTS_ROOT。

```bash
"$SIM_ENV/bin/python" -m fastsim_plugin_mission.evaluation.batch_cli \
  serve-results "$RESULTS_ROOT" --host 127.0.0.1 --port 8767
```

在操作电脑转发云端端口，即可用浏览器查看。下面的 CLOUD_USER 和 CLOUD_HOST 是实际云端登录信息。

```bash
ssh -L 8766:127.0.0.1:8766 -L 8767:127.0.0.1:8767 \
  "$CLOUD_USER@$CLOUD_HOST"
```

浏览器打开 http://127.0.0.1:8766/ 查看当前批次，打开 http://127.0.0.1:8767/ 查看统一索引。云端部署现有网关时，可将这两个本机服务映射到部署方管理的地址。

## 十 结果文件与 Record

所有结果以生成配置的 output_directory 为准。每个批次独立保存，result-index.json 位于 RESULTS_ROOT。下表只说明文件用途，不包含任何本机测试结果。

| 位置 | 内容 |
| --- | --- |
| summary.json | 批次汇总和逐原子任务统计 |
| dashboard.html 与 dashboard.png | 批次结果网页和最终整页图片 |
| all-episodes.mp4 | 批次评测视频 |
| episodes.csv atomic-results.csv atomic-summary.csv | 逐条数据 原子明细及原子统计导出 |
| episode-001 等目录 | 每条的评分 状态 相机 图片 视频和运行日志 |
| episode-001/admission | 原始 YAML 来源及哈希 拆解结果 配置与运行绑定 |
| episode-001/evaluation-result.json | 正式逐条结算结果 |
| episode-001/record-evaluation-audit.json | 原生 Record 与 Mission 结果的关联核对 |
| generated-rpl | 实际模型契约 服务配置及生命周期日志 |
| artifact-manifest.json | 最终产物清单 字节数与 SHA256 |

以生成后的目录实际文件名和网页中的导出链接为准。Record 本身保存生命周期事件、执行控制和配置选择的原生流，Mission 将实时评测事实写入既有事件通道。Record 接口未修改。网页截图、CSV、MP4、批次汇总和最终结算属于 Mission 产物；不能把一个 FSR 文件当作整套交付结果。

原子任务已完成的证据会保留；控制器执行失败和任务超时按执行失败规则结算；系统或证据异常保留为未知并记录原因。恢复历史页面不需要重新启动模型，可运行 serve-results。恢复已结算数据的显示导出可使用 rebuild-exports，不会重新推理。

## 十一 发布结果到云端存储

批次完成后，可把完整批次目录上传到部署方指定的结果目录。该操作显式执行，Record 和评测 run 不会自动把所有文件推到 OSS。

```bash
"$SIM_ENV/bin/python" -m fastsim_plugin_mission.evaluation.batch_cli \
  upload-results "$RESULTS_ROOT/$TASK_FAMILY/batch-001" \
  --destination "$RESULT_DESTINATION" --endpoint "$OSS_ENDPOINT"
```

工具上传文件并核对远端大小和 SHA256 元数据，最后发布 artifact-manifest.json，并在本云端保留 upload-receipt.json。统一入口的根 result-index.json 位于批次外；需要提供统一在线门户时，应在云端持续保存 RESULTS_ROOT 并运行 serve-results，或由部署方另行发布根索引。OSS 文件上传本身不启动网页服务。

## 十二 保持部署一致

固定 RPL 提交及其依赖锁，保留完整模型清单、所选 case、原始 YAML 哈希、Core 资产快照、模型运动学文件、任务绑定与随机种子，并使用相同的运行配置。原始输入与评分规则保留在代码和审计中，避免用其他机器临时生成的配置替代。

安装与运行只依赖公开仓库、部署方授权访问的对象存储及当前云端生成的缓存。硬件、驱动和仿真数值差异可能影响轨迹；配置和评测方法通过上述锁定与记录保持一致。
