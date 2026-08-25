# FastSim HTTP Server

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-plugin-server` 是公开 `FastSimApplication` API 的可选 HTTP 传输层。
一个服务进程只持有一个不可变 FastSim Run，并通过 `fastsim-http/1` 暴露生命周期、
运行检查、控制、规划读取、相机帧和粒子流体状态。

HTTP 传输与 FastSim Core 分离。不开启该服务时，不会引入 HTTP、序列化、网络或
逐物理帧开销。服务本身不实现仿真逻辑，也不直接导入任何仿真器后端。

## 从当前仓库安装

请使用 FastSim 所在的同一个 Python 环境：

```bash
python -m pip install ./packages/fastsim-plugin-server
fastsim-server --help
```

包版本 `0.3.0` 扩充的是兼容增加的 HTTP v1 接口；这不表示该包已经发布到 PyPI。

## 启动一个 Run

```bash
fastsim-server run.yaml
```

默认地址为 `http://127.0.0.1:8000`。进程固定使用一个 Uvicorn worker 和一个
FastSim 应用事件循环，不提供 reload 和多 worker，避免多个进程同时占用同一个
仿真 Run。

场景、坐标系和规划几何信息默认不发布，需要显式开启：

```bash
fastsim-server run.yaml --planning-reads
```

常用启动参数：

| 参数 | 含义 |
| --- | --- |
| `--lock run.lock.yaml` | 使用已经解析并冻结的 Run lock |
| `--authority exclusive\|operator\|background\|read_only` | 选择一种由 Core 定义的控制权限 |
| `--planning-reads` | 要求 FastSim 发布场景、坐标系和几何服务 |
| `--timeout SECONDS` | 设置 FastSim 超时，并在未覆盖时推导 HTTP 控制/查询超时 |
| `--application-open-timeout SECONDS` | 限制 FastSim 应用的延迟启动；默认继承 `--timeout`，否则为 `120` 秒 |
| `--control-timeout SECONDS` | 单独设置 HTTP 控制 operation 超时 |
| `--query-timeout SECONDS` | 单独设置所有公开读取的超时 |
| `--body-read-timeout SECONDS` | 限制接收单个请求体的时间；默认 `10` 秒 |
| `--max-in-flight-requests N` | 限制并发 HTTP 请求数；默认 `256`，最大 `10000` |
| `--max-buffered-body-bytes N` | 限制所有客户端累计缓冲的请求体；默认 `32 MiB` |
| `--max-binary-requests N` | 限制相机、流体和几何二进制并发；默认 `4` |
| `--host` / `--port` | 设置监听地址；默认 `127.0.0.1:8000` |
| `--browser-origin ORIGIN` | 允许一个独立 Web Client 的精确源；可重复指定；默认关闭 |

第一个负责启动 Run 的生命周期或控制请求会延迟打开 FastSim；只读数据接口绝不会
触发启动。即使 FastSim 本身未显式指定 `--timeout`，这一步仍有独立硬截止时间。启动器同时会给
FastSim facade 传入一个有限且不大于应用打开期限的 timeout，使 Core 内部清理与
HTTP 外层取消边界一致。超时会返回 `504 application_open_timeout`，健康检查和
operation 历史仍可访问，后续请求也可以重新尝试启动。实际截止时间会出现在
discovery 和 capabilities 文档中。

启动后先查看接口发现：

```bash
curl -sS http://127.0.0.1:8000/api/v1 | jq
```

- OpenAPI：`GET /api/v1/openapi.json`
- 交互式接口文档：`GET /api/v1/docs`
- 静态能力声明：`GET /api/v1/capabilities`

## 请求模型

生命周期和控制写入都是异步操作。提交成功返回 `202 Accepted`、operation ID 和
`Location` 响应头。调用方应轮询 operation，直到 `state` 变为 `succeeded`、
`failed` 或 `cancelled`。

```bash
BASE=http://127.0.0.1:8000

START_ID=$(curl -sS -X POST "$BASE/api/v1/run/start" | jq -r .operation_id)
curl -sS "$BASE/api/v1/operations/$START_ID" | jq
```

物理控制接口必须带 `Idempotency-Key`。同一个 key 和同一请求会返回原 operation；
同一个 key 配合不同请求会返回 `409 Conflict`。生命周期接口也支持该请求头，但
保持可选。

```bash
CONTROL_ID=$(curl -sS -X POST "$BASE/api/v1/control/joint-paths" \
  -H 'Content-Type: application/json' \
  -H 'Idempotency-Key: droid-arm-demo-001' \
  -d '{
    "actor": "robots.droid",
    "group": "arm",
    "path": [[0.0, -0.4], [0.2, -0.2]],
    "dt": 0.0166666667,
    "preempt": false,
    "timeout_s": 30.0
  }' | jq -r .operation_id)

curl -sS "$BASE/api/v1/operations/$CONTROL_ID" | jq
```

已经接纳的任务属于 Run，不属于某一条 TCP 连接。客户端断开不会取消仿真任务。
需要取消时调用 `DELETE /api/v1/operations/{operation_id}`。

## 完整接口表

### 发现与健康检查

| 方法与路径 | 返回内容 |
| --- | --- |
| `GET /health/live` | HTTP 进程是否存活；绝不会因此打开仿真器 |
| `GET /health/ready` | HTTP 是否接收新任务及 `application_opened`；不会因此打开仿真器 |
| `GET /api/v1` | API 版本、链接、硬限制和二进制媒体类型 |
| `GET /api/v1/capabilities` | 结合 authority 与启动参数的能力声明 |
| `GET /api/v1/openapi.json` | 受鉴权保护的 OpenAPI 文档 |
| `GET /api/v1/docs` | 受鉴权保护的交互式接口文档 |

### Run 与 Scenario

| 方法与路径 | 返回内容 |
| --- | --- |
| `GET /api/v1/run` | 无副作用的 Run 元数据；仅在稳定 Run 中补充 provider 身份信息 |
| `GET /api/v1/run/snapshot` | 公开 FastSim 应用快照 |
| `POST /api/v1/run/prepare` | 准备 Run |
| `POST /api/v1/run/start` | 启动仿真 |
| `POST /api/v1/run/pause` | 暂停仿真 |
| `POST /api/v1/run/resume` | 恢复仿真 |
| `POST /api/v1/run/step` | 前进指定且有上限的物理步数 |
| `POST /api/v1/run/reset` | 重置 Run |
| `POST /api/v1/run/stop` | 停止 runtime 和插件任务 |
| `POST /api/v1/run/close` | 终止 Run 并释放应用资源 |
| `GET /api/v1/scenario` | Scenario 摘要、digest 和可用分区 |
| `GET /api/v1/scenario/source` | 冻结后的 Scenario 源配置 |
| `GET /api/v1/scenario/scene` | 冻结后的 scene 分区 |
| `GET /api/v1/scenario/behavior` | 可选 behavior 分区；不存在时返回 `404` |
| `GET /api/v1/scenario/evaluation` | 可选 evaluation 分区；不存在时返回 `404` |

`run/close` 会先取消并排空正在执行的控制 operation，再执行 FastSim 插件和应用
清理。随后 readiness 变为 false，生命周期变为 `closed`。HTTP operation 注册表
继续保留，客户端仍可查询 close operation。使用同一个幂等 key 重复 close 会返回
原 operation；Run 已关闭后再结束服务进程也不会重复清理或报错。

同一时刻只接纳一个生命周期转换。转换期间的新 lifecycle/control 请求立即返回
`409 lifecycle_transition_in_progress`。每一种生命周期转换都会先关闭新的数据面
读取入口，并在有界时间内等待已接纳的读取退出，再操作仿真器。`reset`、`stop`、
`close` 还会取消并彻底排空控制 operation，包括底层 release；活动控制期间仍可
使用 `pause`、`resume` 和 `step`。

原始数据面读取仅在生命周期稳定处于 `prepared`、`running` 或 `paused` 时准入。
应用快照、插件状态与事件、状态/控制查询、相机/流体帧和规划读取，在冷启动、状态
转换、`stopped`、`closed` 或 `failed` 时统一快速返回
`503 data_plane_unavailable`。被拒绝的读取不会隐式打开 FastSim，也不会排入其
`ApplicationEventLoop`。健康检查、operation 历史、`/api/v1/run` 元数据、能力声明
和不可变 Scenario 接口在上述状态与转换期间仍保持可读。

使用 `manage_application=False` 嵌入 Python 时，调用方持有已经进入的应用，因此
稳定的 `open` 状态允许数据面读取，但不会被伪装成 `running`；转换、排空、终态和
失败态门禁仍然有效。

### 插件、状态与控制

| 方法与路径 | 返回内容 |
| --- | --- |
| `GET /api/v1/plugins/status` | 有上限的公开插件宿主快照 |
| `GET /api/v1/plugins/{instance}/status` | 指定插件实例的公开状态和有上限的宿主上下文 |
| `GET /api/v1/plugins/events` | 插件事件分页；支持 sequence、instance、topic 筛选 |
| `GET /api/v1/state` | 同一时刻的一致 World/Observation 状态 |
| `GET /api/v1/control/targets` | 查询 actor、group、axis、command space 和 controller |
| `GET /api/v1/control/state` | 当前公开控制状态；可设置 `timeout_s` |
| `POST /api/v1/control/joint-paths` | 提交关节位置轨迹 |
| `POST /api/v1/control/tracks` | 提交通用物理 Track，支持多资源 chunk |
| `GET /api/v1/operations` | operation 分页列表，可按 `state`、`kind` 筛选 |
| `GET /api/v1/operations/{operation_id}` | 查询状态、进度和终态结果 |
| `DELETE /api/v1/operations/{operation_id}` | 对可取消操作发起取消请求 |

### 场景、坐标系与几何

以下接口依赖对应的 FastSim 公开服务。需要规划信息时，应使用
`--planning-reads` 启动。

| 方法与路径 | 返回内容 |
| --- | --- |
| `GET /api/v1/scene/catalog` | 可筛选的静态实体、link 和 articulation 目录 |
| `GET /api/v1/scene/state` | 可筛选的动态场景状态 |
| `GET /api/v1/frames/catalog` | 可筛选的坐标系目录 |
| `GET /api/v1/frames/transform?source=...&target=...` | 一次公开坐标变换 |
| `GET /api/v1/geometry/capabilities` | 几何表示类型和服务限制 |
| `GET /api/v1/geometry/catalog` | 可筛选的不可变几何目录；JSON 不内嵌大块数据 |
| `GET /api/v1/geometry/transforms` | 可筛选的动态几何位姿 |
| `GET /api/v1/geometry/resources/{geometry_id}` | 完整或指定范围的不可变几何二进制 |

目录接口支持 `offset` 和 `limit`；坐标变换还可指定不可变 `generation`。

筛选字段使用重复 query 参数，并取各条件的交集：

```bash
curl -G "$BASE/api/v1/scene/state" \
  --data-urlencode 'entity_id=robots.droid' \
  --data-urlencode 'entity_id=objects.cube' \
  --data-urlencode 'enabled=true'

curl -G "$BASE/api/v1/geometry/catalog" \
  --data-urlencode 'purpose=collision' \
  --data-urlencode 'motion_class=static' \
  --data-urlencode 'representation=triangle_mesh'
```

geometry ID 可以包含 `/`，resource 路由会捕获完整 ID。无论读取成功还是失败，
服务都会关闭 FastSim 的作用域 resource lease，并且绝不返回 provider locator、
lease token 或本地文件路径。优先使用标准单段 `Range: bytes=...` 请求头，也可使用
兼容的 `offset` 和 `length` 参数读取最大 64 MiB；两种方式不能混用：

```bash
curl -sS "$BASE/api/v1/geometry/resources/robots.droid/base/collision?offset=0&length=65536" \
  -o geometry.bin

curl -sS -H 'Range: bytes=0-65535' \
  "$BASE/api/v1/geometry/resources/robots.droid/base/collision" -o geometry.bin
```

### 相机与粒子流体

| 方法与路径 | 媒体类型 | 数据布局 |
| --- | --- | --- |
| `GET /api/v1/cameras/{entity_id}/rgb` | `application/vnd.fastsim.rgb24` | 行优先紧凑 `uint8` RGB24 |
| `GET /api/v1/cameras/{entity_id}/png` | `image/png` | 无损、适合浏览器直接显示的 RGB PNG |
| `GET /api/v1/fluids/{entity_id}/particles` | `application/vnd.fastsim.particle-fluid-f64` | 小端 float64 位置 `[N,3]`，随后为速度 `[N,3]` |

Run ID、实体 ID、generation、仿真 tick/time、shape、dtype 和 encoding 通过
`X-FastSim-*` 响应头返回。
PNG 只在请求时编码，并在线程池中完成，不阻塞 ASGI 事件循环。原始 RGB 路径不做
图像编码。

```bash
curl -sS "$BASE/api/v1/cameras/sensors.front/png?timeout_s=5" -o front.png
curl -sS "$BASE/api/v1/fluids/fluids.water/particles?timeout_s=5" -o water.f64
```

## 远程监听安全

默认只监听 loopback。监听非本机地址时，必须同时启用 TLS，并使用一个长度为
32～4096 的 RFC 6750 `b64token`。token 主体只接受 ASCII 字母、数字和 `-._~+/`，
可选的 `=` padding 只能位于末尾；Unicode 和控制字符会被拒绝。token 文件必须是仅当前用户可读的普通文件；
TLS 私钥也必须是非符号链接的普通文件，权限为 `0600` 或更严格：

```bash
chmod 600 ./fastsim-server.token
chmod 600 ./server.key

fastsim-server run.yaml --planning-reads \
  --host 192.0.2.10 \
  --browser-origin https://console.example \
  --token-file ./fastsim-server.token \
  --tls-cert-file ./server.crt \
  --tls-key-file ./server.key
```

每次请求都要发送 `Authorization: Bearer ...`。健康检查、OpenAPI 和交互式文档也
经过相同鉴权。token 不能以内联参数、cookie 或 Run 配置的方式提供。

默认关闭浏览器跨域访问。独立托管的静态 Web Client 需要显式配置一个或多个精确
来源：

```bash
fastsim-server run.yaml \
  --browser-origin http://127.0.0.1:4173 \
  --browser-origin https://console.example
```

每个值只能包含 `http` 或 `https`、主机和可选端口。通配符、`null`、userinfo、路径、
query 和 fragment 都会被拒绝；省略默认端口和显式写出默认端口语义相同。非 loopback
前端必须使用 HTTPS，整个 allowlist 最多 64 项。浏览器用
`Authorization: Bearer ...` 传 token，并使用 `credentials: "omit"`；服务不会启用
cookie credentials。

合法的 `OPTIONS` 预检会在 bearer 鉴权、请求体接收和 FastAPI/应用分发之前完成。
预检只接受真实 API 路由的方法，以及有上限的 `Accept`、`Authorization`、
`Content-Type`、`Idempotency-Key`、`Range` 和 `X-Request-Id` 请求头。实际浏览器请求
仍要经过 bearer 鉴权和全部常规 API 限制。允许的响应会暴露 `Location`、
`Retry-After`、range 元数据、`X-Request-Id` 和完整的可移植 `X-FastSim-*` 元数据，
并且永远不会返回 `Access-Control-Allow-Credentials`。

Origin、Host 和 Fetch Metadata 会在延迟打开应用或相机编码前校验。同源浏览器无需
allowlist，但必须提供唯一可信 Host 和唯一 Site/Mode，不能携带 cookie；API fetch 可用
`cors`/`same-origin`，GET 页面导航可用 `navigate`，Site 必须为 `same-origin`（或
`none`）。独立部署且已允许的前端
必须报告 `same-site` 或 `cross-site`，并使用 CORS fetch mode。重复安全头、Fetch
Metadata 与 Origin 不一致、跨站资源探测缺少 Origin、Host 不匹配都会被拒绝。不发送
Origin 和浏览器 Fetch Metadata 的 SDK、命令行客户端保持兼容。

浏览器访问的 API authority 必须与明确配置的 `--host`/`--port` 一致。`0.0.0.0` 等
通配监听地址不会被当作可信浏览器公开地址；当前版本也不会根据反向代理请求头推断
公开 Origin。

## 数据边界与错误

- 请求体默认最大 4 MiB，并在 FastAPI 解析前检查；GET 和 DELETE 禁止携带请求体。
- 请求体接收、公开查询、geometry lease 操作和控制分别有独立 deadline；查询超时
  返回 `504 query_timeout`。
- FastSim 延迟启动默认独立限制为 120 秒；超时会取消打开尝试，并返回
  `504 application_open_timeout`。
- 累计请求体缓冲和二进制响应并发各自有硬上限；饱和时立即返回 `429`。
- 可移植 JSON 总大小最大 16 MiB，单个 UTF-8 字符串最大 1 MiB。
- 每个筛选字段最多 256 个值。
- operation 每页最多 200 条；保留历史有容量上限并会过期。
- 几何范围读取和粒子流体 payload 最大 64 MiB。
- 全局 HTTP 并发有硬上限；饱和时返回 `429` 和
  `request_capacity_exhausted`。

所有错误均使用 `fastsim-http-error/1`，包含稳定错误码、有界消息、retryable 标记
和 request ID。后端 traceback、失败原文、路径、插件私有配置、binding 与 provider
诊断不会返回。HTTP 只允许查询单个插件状态，不单独启停插件；插件生命周期仍由
FastSimApplication 统一管理，以保证依赖顺序和清理过程确定。

## 嵌入 Python 应用

```python
import fastsim
from fastsim_plugin_server import ServerSettings, create_http_app

simulation = fastsim.app("run.yaml", planning_reads=True)
http_application = create_http_app(
    simulation,
    settings=ServerSettings(
        planning_reads_enabled=True,
        application_open_timeout_s=120.0,
        browser_origins=("http://127.0.0.1:4173",),
    ),
)
```

HTTP 层不提供配置上传、任意 Python 执行、后端原生句柄、pick/place 等语义动作，
也不提供无上限的持续订阅。这些能力应由 Run 配置、FastSim 插件或独立可信控制面
负责。
