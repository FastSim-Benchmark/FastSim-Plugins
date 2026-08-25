# FastSim HTTP Server

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-plugin-server` is the optional HTTP transport for the public
`FastSimApplication` API. One server process owns one immutable FastSim Run and
exposes lifecycle, inspection, control, planning reads, camera frames, and
particle-fluid state through `fastsim-http/1`.

The transport is kept outside FastSim core. A FastSim installation that does
not start this package pays no HTTP, serialization, network, or per-physics-tick
cost. The server does not implement simulation behavior and never imports a
simulator backend directly.

## Install from this repository

Use the same Python environment as FastSim:

```bash
python -m pip install ./packages/fastsim-plugin-server
fastsim-server --help
```

Package version `0.2.0` extends the additive HTTP v1 surface; it does not imply
that a package has been published to PyPI.

## Start one Run

```bash
fastsim-server run.yaml
```

The default listener is `http://127.0.0.1:8000`. The process uses one Uvicorn
worker and one FastSim application loop. Reload and multiple workers are not
available because two processes must never claim the same simulator Run.

Planning scene, frame, and geometry publication is opt-in:

```bash
fastsim-server run.yaml --planning-reads
```

Useful launch options:

| Option | Meaning |
| --- | --- |
| `--lock run.lock.yaml` | Use an immutable resolved Run lock |
| `--authority exclusive\|operator\|background\|read_only` | Select one Core-owned control authority |
| `--planning-reads` | Ask FastSim to publish scene, frame, and geometry services |
| `--timeout SECONDS` | Set the FastSim deadline and derive HTTP control/query deadlines unless overridden |
| `--application-open-timeout SECONDS` | Bound lazy FastSim application startup; defaults to `--timeout` or `120` seconds |
| `--control-timeout SECONDS` | Override the HTTP control-operation deadline |
| `--query-timeout SECONDS` | Override the deadline applied to every public read |
| `--body-read-timeout SECONDS` | Bound receipt of one request body; default `10` |
| `--max-in-flight-requests N` | Bound concurrent HTTP requests; default `256`, maximum `10000` |
| `--max-buffered-body-bytes N` | Bound request bodies buffered across all clients; default `32 MiB` |
| `--max-binary-requests N` | Bound concurrent camera, fluid, and geometry responses; default `4` |
| `--host` / `--port` | Select the listener; default `127.0.0.1:8000` |

The first application-backed request opens FastSim lazily. This step always has
an independent hard deadline, even when FastSim itself was created with
no explicit `--timeout`. The launcher also passes a finite timeout no greater
than the application-open deadline into the FastSim facade, so Core cleanup and
the outer HTTP cancellation boundary agree. Expiry returns
`504 application_open_timeout`, leaves health and operation history available,
and allows a later request to retry startup. The effective deadline is
published by discovery and the capabilities document.

Check discovery and the generated API reference after launch:

```bash
curl -sS http://127.0.0.1:8000/api/v1 | jq
```

- OpenAPI: `GET /api/v1/openapi.json`
- Interactive reference: `GET /api/v1/docs`
- Static capability declaration: `GET /api/v1/capabilities`

## Request model

Lifecycle and control writes are asynchronous. A successful submission returns
`202 Accepted`, an operation ID, and a `Location` header. Poll the operation
until `state` is `succeeded`, `failed`, or `cancelled`.

```bash
BASE=http://127.0.0.1:8000

START_ID=$(curl -sS -X POST "$BASE/api/v1/run/start" | jq -r .operation_id)
curl -sS "$BASE/api/v1/operations/$START_ID" | jq
```

Physical control routes require `Idempotency-Key`. Replaying the same key with
the same request returns the original operation; reusing it with a different
request returns `409 Conflict`. Lifecycle routes accept the same header but keep
it optional.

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

Accepted work is owned by the Run, not by the TCP connection. Disconnecting a
client does not cancel it. Use
`DELETE /api/v1/operations/{operation_id}` for cancellable work.

## Endpoint matrix

### Discovery and health

| Method and path | Result |
| --- | --- |
| `GET /health/live` | HTTP process liveness; never opens the simulator |
| `GET /health/ready` | HTTP admission readiness plus `application_opened`; does not open the simulator |
| `GET /api/v1` | API version, links, hard limits, and binary media types |
| `GET /api/v1/capabilities` | Authority-aware and launch-aware feature declaration |
| `GET /api/v1/openapi.json` | Authenticated OpenAPI document |
| `GET /api/v1/docs` | Authenticated interactive API reference |

### Run and Scenario

| Method and path | Result |
| --- | --- |
| `GET /api/v1/run` | Run identity, readiness, and transport lifecycle state |
| `GET /api/v1/run/snapshot` | Public FastSim application snapshot |
| `POST /api/v1/run/prepare` | Prepare the Run |
| `POST /api/v1/run/start` | Start simulation |
| `POST /api/v1/run/pause` | Pause simulation |
| `POST /api/v1/run/resume` | Resume simulation |
| `POST /api/v1/run/step` | Advance a bounded number of steps |
| `POST /api/v1/run/reset` | Reset the Run |
| `POST /api/v1/run/stop` | Stop runtime and plugin work |
| `POST /api/v1/run/close` | Terminally close the Run and release application resources |
| `GET /api/v1/scenario` | Scenario digest and available-section summary |
| `GET /api/v1/scenario/source` | Frozen authored/resolved Scenario source |
| `GET /api/v1/scenario/scene` | Frozen scene section |
| `GET /api/v1/scenario/behavior` | Optional behavior section; `404` when absent |
| `GET /api/v1/scenario/evaluation` | Optional evaluation section; `404` when absent |

`run/close` first cancels and drains active control operations, then performs
FastSim plugin and application cleanup. Readiness becomes false and lifecycle
state becomes `closed`. The HTTP operation registry remains available so the
caller can poll the close operation. Repeating a close request with the same
idempotency key returns the original operation. Process shutdown remains safe
after a Run has already been closed.

Only one lifecycle transition is admitted at a time. New lifecycle and control
submissions receive `409 lifecycle_transition_in_progress` while it runs.
`reset`, `stop`, and `close` cancel and fully drain active control, including
the underlying operation release, close admission for new application reads,
and wait boundedly for admitted state/camera/scene/geometry reads before
touching the simulator. Health and operation-history reads remain available
throughout that barrier. `pause`, `resume`, and `step` remain usable while
control is active.

### Plugins, state, and control

| Method and path | Result |
| --- | --- |
| `GET /api/v1/plugins/status` | Bounded public plugin-host snapshot |
| `GET /api/v1/plugins/{instance}/status` | Exact public status for one plugin instance plus bounded host context |
| `GET /api/v1/plugins/events` | Plugin event page; supports sequence, instance, and topic filters |
| `GET /api/v1/state` | Coherent public World/Observation envelope |
| `GET /api/v1/control/targets` | Discover actors, groups, axes, command spaces, and controllers |
| `GET /api/v1/control/state` | Current public control state; optional `timeout_s` |
| `POST /api/v1/control/joint-paths` | Submit a joint-position path |
| `POST /api/v1/control/tracks` | Submit generic physical tracks, including multi-resource chunks |
| `GET /api/v1/operations` | Paginated operation list; filters: `state`, `kind` |
| `GET /api/v1/operations/{operation_id}` | Operation state, progress, and terminal result |
| `DELETE /api/v1/operations/{operation_id}` | Request cancellation where supported |

### Scene, frames, and geometry

These routes need the corresponding public FastSim service. Launch with
`--planning-reads` when the Run needs planning data.

| Method and path | Result |
| --- | --- |
| `GET /api/v1/scene/catalog` | Filtered static entity/link/articulation catalog |
| `GET /api/v1/scene/state` | Filtered dynamic scene state |
| `GET /api/v1/frames/catalog` | Filtered frame catalog |
| `GET /api/v1/frames/transform?source=...&target=...` | One public frame transform |
| `GET /api/v1/geometry/capabilities` | Geometry representations and service limits |
| `GET /api/v1/geometry/catalog` | Filtered immutable geometry catalog; no large bytes in JSON |
| `GET /api/v1/geometry/transforms` | Filtered dynamic geometry transforms |
| `GET /api/v1/geometry/resources/{geometry_id}` | Complete or bounded immutable resource byte range |

Catalog routes accept `offset` and `limit`. Frame transforms also accept an
optional immutable `generation` constraint.

Filters use repeated query parameters and form an intersection. For example:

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

Geometry IDs may contain `/`. The resource route captures the complete ID. The
server closes the scoped FastSim resource lease after every successful or failed
read and never returns provider locators, lease tokens, or local file paths.
Use the standard single `Range: bytes=...` header, or the compatible `offset`
and `length` query parameters, for a range of at most 64 MiB. The two forms
cannot be combined:

```bash
curl -sS "$BASE/api/v1/geometry/resources/robots.droid/base/collision?offset=0&length=65536" \
  -o geometry.bin

curl -sS -H 'Range: bytes=0-65535' \
  "$BASE/api/v1/geometry/resources/robots.droid/base/collision" -o geometry.bin
```

### Cameras and particle fluids

| Method and path | Media type | Layout |
| --- | --- | --- |
| `GET /api/v1/cameras/{entity_id}/rgb` | `application/vnd.fastsim.rgb24` | Packed row-major `uint8` RGB24 |
| `GET /api/v1/cameras/{entity_id}/png` | `image/png` | Lossless browser-friendly RGB PNG |
| `GET /api/v1/fluids/{entity_id}/particles` | `application/vnd.fastsim.particle-fluid-f64` | Little-endian float64 positions `[N,3]`, then velocities `[N,3]` |

Run ID, entity ID, frame generation, simulation tick/time, shape, dtype, and
encoding are returned in `X-FastSim-*` headers. PNG compression runs only when requested and outside the
ASGI event loop. Raw RGB performs no image encoding.

```bash
curl -sS "$BASE/api/v1/cameras/sensors.front/png?timeout_s=5" -o front.png
curl -sS "$BASE/api/v1/fluids/fluids.water/particles?timeout_s=5" -o water.f64
```

## Remote listener security

Loopback is the default. A non-loopback bind requires both TLS and a bearer
token of 32 to 4096 non-whitespace characters stored in a regular file readable
only by its owner. The TLS private key must also be a non-symlink regular file
with mode `0600` (or stricter):

```bash
chmod 600 ./fastsim-server.token
chmod 600 ./server.key

fastsim-server run.yaml --planning-reads \
  --host 192.0.2.10 \
  --token-file ./fastsim-server.token \
  --tls-cert-file ./server.crt \
  --tls-key-file ./server.key
```

Send `Authorization: Bearer ...` on every request. Authentication also protects
health, OpenAPI, and interactive documentation. Tokens are not accepted inline
on the command line or from Run configuration.

Unsafe browser requests are accepted only when `Origin` exactly matches the
validated request origin and Fetch Metadata reports `same-origin` or `none`.
Cross-origin forms, mismatched `Host`, duplicate origin headers, and browser
requests missing `Origin` are rejected before their body is read or any
simulation mutation is admitted. SDK and command-line clients that send neither
`Origin` nor Fetch Metadata remain compatible. For browser control, bind an
explicit host; a wildcard bind is intentionally not treated as a trusted
origin.

## Bounds and errors

- Request bodies: at most 4 MiB by default and checked before FastAPI parsing;
  GET and DELETE bodies are rejected.
- Body receipt, public queries, geometry lease operations, and control all have
  independent deadlines. Query deadline expiry returns `504 query_timeout`.
- Lazy FastSim startup is independently bounded to 120 seconds by default;
  expiry returns `504 application_open_timeout` and cancels the open attempt.
- Aggregate buffered request bytes and binary response concurrency have
  independent hard limits; saturation returns `429` without waiting.
- Portable JSON: at most 16 MiB total and 1 MiB per UTF-8 string.
- Query filters: at most 256 values per field.
- Operation pages: at most 200 records; retained history is bounded and expires.
- Geometry byte reads and particle-fluid payloads: at most 64 MiB.
- Concurrent HTTP requests: bounded globally; saturation returns `429` with
  `request_capacity_exhausted`.

Errors use `fastsim-http-error/1` with a stable code, bounded message, retryable
flag, and request ID. Backend tracebacks, failure messages, paths, private plugin
configuration, bindings, and provider diagnostics are not returned. Individual
plugins are inspected but not started or stopped independently: their lifecycle
remains coupled to the owning FastSim application so dependency ordering and
cleanup stay deterministic.

## Python embedding

```python
import fastsim
from fastsim_plugin_server import ServerSettings, create_http_app

simulation = fastsim.app("run.yaml", planning_reads=True)
http_application = create_http_app(
    simulation,
    settings=ServerSettings(
        planning_reads_enabled=True,
        application_open_timeout_s=120.0,
    ),
)
```

The HTTP layer deliberately excludes configuration upload, arbitrary Python
execution, backend-native handles, semantic actions such as pick/place, and
unbounded streaming subscriptions. Those responsibilities belong to Run
configuration, FastSim plugins, or a separate trusted control plane.
