# FastSim HTTP Server

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-plugin-server` 是 `FastSimApplication` 的可选 HTTP 接口。它持有一个
不可变 FastSim Run，通过 `fastsim-http/1` 暴露生命周期、状态、控制、相机、
场景和坐标系查询。

该包与 FastSim 核心分离。只安装 FastSim 不会引入 Web 框架、网络线程、请求
编解码或逐物理帧开销。

## 安装

```bash
pip install fastsim-plugin-server
```

公开应用接口要求 FastSim `0.1.0a3` 或更高版本。

## 本机启动

```bash
fastsim-server run.yaml
```

默认监听 `127.0.0.1:8000`。服务固定使用单进程和一个 FastSim 应用事件循环，
不支持 reload 和多 worker，避免多个进程争用同一仿真器。

服务默认使用 FastSim 有限枚举中的 `exclusive` authority。编译后的 Run 有需要时，
可通过 `--authority` 选择 `operator`、`background` 或 `read_only`。HTTP 请求不能
自定义优先级，也不能在运行中切换 authority。

监听非 loopback 地址时，必须启用 HTTPS，并将至少 32 字符的 bearer token 写入
仅当前用户可读的文件。token 不允许作为命令行值或出现在 Run YAML 中。

```bash
fastsim-server run.yaml \
  --host 192.0.2.10 \
  --token-file ./fastsim-server.token \
  --tls-cert-file ./server.crt \
  --tls-key-file ./server.key
```

控制提交是异步的。`POST /api/v1/control/joint-paths` 返回 `202 Accepted`；调用方
使用 operation ID 查询状态，或通过
`DELETE /api/v1/operations/{operation_id}` 显式取消。HTTP 客户端断开连接不会
取消已经接纳的仿真操作。

物理控制请求必须提供 `Idempotency-Key`。同一个 key 配合同一请求体会返回原
operation；同一个 key 配合不同请求体会返回 `409 Conflict`。生命周期接口中
该请求头仍然可选。

`GET /api/v1` 提供接口发现，`/api/v1/openapi.json` 提供 OpenAPI，
`/api/v1/docs` 提供交互式接口文档。它们和控制接口经过同一鉴权网关。

`GET /health/live` 只表示 HTTP 进程存活，绝不会因此打开仿真器。
只有受服务管理的 `FastSimApplication.__aenter__()` 成功后，
`GET /health/ready` 才返回 `200`；首次应用请求之前、打开失败后以及停止过程中均
返回 `503`。

可移植 JSON 响应限制单个字符串最多 1 MiB UTF-8 字节，完整编码响应最多
16 MiB。超限时返回稳定的 `payload_too_large` 错误，不会发送截断正文。

## 第一次调用

下面使用 `jq` 保存 operation ID。提交控制前，应轮询 start operation，直到状态
变为 `succeeded`。

```bash
BASE=http://127.0.0.1:8000

START_ID=$(curl -sS -X POST "$BASE/api/v1/run/start" | jq -r .operation_id)
curl -sS "$BASE/api/v1/operations/$START_ID" | jq

CONTROL_ID=$(curl -sS -X POST "$BASE/api/v1/control/joint-paths" \
  -H 'Content-Type: application/json' \
  -H 'Idempotency-Key: droid-arm-demo-001' \
  -d '{
    "actor": "robots.droid",
    "group": "arm",
    "path": [[0.0, -0.4], [0.2, -0.2]],
    "dt": 0.0166666667,
    "preempt": false
  }' | jq -r .operation_id)

curl -sS "$BASE/api/v1/operations/$CONTROL_ID" | jq
curl -sS -X DELETE "$BASE/api/v1/operations/$CONTROL_ID" | jq
```

| 接口 | 用途 |
| --- | --- |
| `GET /health/{live,ready}` | 无副作用的存活与就绪探针 |
| `GET /api/v1` | 接口发现与二进制格式说明 |
| `GET /api/v1/run` | Run 标识与生命周期状态 |
| `POST /api/v1/run/{prepare,start,pause,resume,step,reset,stop}` | 异步生命周期操作 |
| `GET /api/v1/control/targets` | 可移植执行器目标目录 |
| `GET /api/v1/state` | 最新一致提交的可移植状态 |
| `POST /api/v1/control/joint-paths` | 提交物理关节轨迹 |
| `POST /api/v1/control/tracks` | 提交一个或多个通用物理 Track |
| `GET/DELETE /api/v1/operations/{operation_id}` | 查询或取消操作 |
| `GET /api/v1/cameras/{entity_id}/rgb` | RGB24 紧凑二进制相机帧 |
| `GET /api/v1/scene/{catalog,state}` | 可选场景查询 |
| `GET /api/v1/frames/{catalog,transform}` | 可选坐标系查询 |

## Python 嵌入

```python
import fastsim
from fastsim_plugin_server import create_http_app

simulation = fastsim.app("run.yaml")
http_application = create_http_app(simulation)
```

服务不会暴露仿真器原生对象、任意 Python 调用、配置上传，也不提供 pick、place
等语义动作。
