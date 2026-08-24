# FastSim HTTP Server

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-plugin-server` is the optional HTTP interface for
`FastSimApplication`. It owns one immutable FastSim Run and exposes the same
portable lifecycle, state, control, camera, scene, and frame operations over
`fastsim-http/1`.

The package is deliberately separate from FastSim core. Installing FastSim
alone adds no HTTP framework, network thread, request codec, or per-tick work.

## Install

```bash
pip install fastsim-plugin-server
```

FastSim `0.1.0a3` or newer is required for the public application facade.

## Run locally

```bash
fastsim-server run.yaml
```

The default listener is `127.0.0.1:8000`. The server uses one process and one
FastSim application loop; reload mode and multiple workers are intentionally
unsupported.

The server uses FastSim's finite `exclusive` authority mode by default. Select
`operator`, `background`, or `read_only` with `--authority` when the compiled
Run requires it. HTTP requests cannot invent priorities or switch authority.

To bind beyond loopback, enable HTTPS and place a bearer token of at least 32
characters in a file readable only by the current user. The token is not
accepted as a command-line value or in Run YAML.

```bash
fastsim-server run.yaml \
  --host 192.0.2.10 \
  --token-file ./fastsim-server.token \
  --tls-cert-file ./server.crt \
  --tls-key-file ./server.key
```

Control submissions are asynchronous. `POST /api/v1/control/joint-paths`
returns `202 Accepted`; poll the returned operation ID, or explicitly cancel it
with `DELETE /api/v1/operations/{operation_id}`. Closing an HTTP connection
does not cancel accepted simulation work.

`Idempotency-Key` is required for physical control submissions. Supplying the
same key and the same body returns the original operation; reusing a key with a
different body returns `409 Conflict`. Lifecycle routes keep the header
optional.

The discovery document is available at `GET /api/v1`, OpenAPI at
`/api/v1/openapi.json`, and the interactive API reference at `/api/v1/docs`.
All three pass through the same authentication gateway as the control routes.

`GET /health/live` only reports that the HTTP process is alive and never opens
the simulator. `GET /health/ready` returns `200` only after the managed
`FastSimApplication.__aenter__()` has succeeded; before the first application
request, after an open failure, and while stopping it returns `503`.

Portable JSON responses enforce a 1 MiB UTF-8 limit per string and a 16 MiB
limit for the complete encoded response. Oversized values fail with the stable
`payload_too_large` error instead of being partially returned.

## First request

The example uses `jq` to retain operation IDs. Poll the start operation until
its state is `succeeded` before submitting control.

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

| Route | Purpose |
| --- | --- |
| `GET /health/{live,ready}` | Non-mutating liveness and readiness probes |
| `GET /api/v1` | API discovery and binary formats |
| `GET /api/v1/run` | Run identity and lifecycle state |
| `POST /api/v1/run/{prepare,start,pause,resume,step,reset,stop}` | Asynchronous lifecycle operation |
| `GET /api/v1/control/targets` | Portable actuator target catalog |
| `GET /api/v1/state` | Latest committed portable state |
| `POST /api/v1/control/joint-paths` | Submit a physical joint path |
| `POST /api/v1/control/tracks` | Submit one or more generic physical tracks |
| `GET/DELETE /api/v1/operations/{operation_id}` | Poll or cancel work |
| `GET /api/v1/cameras/{entity_id}/rgb` | Packed RGB24 camera frame |
| `GET /api/v1/scene/{catalog,state}` | Optional portable scene reads |
| `GET /api/v1/frames/{catalog,transform}` | Optional portable frame reads |

## Python embedding

Applications can inject any object implementing the public
`FastSimApplication` contract:

```python
import fastsim
from fastsim_plugin_server import create_http_app

simulation = fastsim.app("run.yaml")
http_application = create_http_app(simulation)
```

This package does not expose backend-native objects, arbitrary Python calls,
configuration upload, or semantic actions such as pick and place.
