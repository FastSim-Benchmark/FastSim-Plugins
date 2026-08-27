# 变更记录

[English](CHANGELOG.md) | [简体中文](CHANGELOG.zh-CN.md)

## 0.7.5 - 2026-08-27

- 将 FastSim Core 精确依赖从 `fastsim==0.1.0a14` 升级到
  `fastsim==0.1.0a15`，Server 运行时行为不变。

## 0.7.4 - 2026-08-27

- 将 FastSim Core 精确依赖从 `fastsim==0.1.0a13` 升级到
  `fastsim==0.1.0a14`，Server 运行时行为不变。

## 0.7.3 - 2026-08-27

- 增加可重复指定的 `--trusted-host HOST`，使用通配监听地址时，可以安全地
  显式声明浏览器访问的 API Host。
- 通配监听仍然拒绝未显式信任的 `Host`，并保留 Origin、Fetch Metadata、
  Bearer Token 和 TLS 的全部安全校验。
- HTTP 与实时 WebSocket 连接使用同一套 trusted-host 规则。

## 0.7.2 - 2026-08-27

- 将 FastSim Core 精确依赖从 `fastsim==0.1.0a12` 升级到
  `fastsim==0.1.0a13`。
- 保持 WebSocket 兼容范围为 `websockets>=12,<17`。
- `fastsim-http/1` 协议与运行时行为相比 `0.7.1` 保持不变。

## 0.7.1 - 2026-08-27

- 将 WebSocket 支持范围扩展为 `websockets>=12,<17`。
