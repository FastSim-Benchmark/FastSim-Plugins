# FastSim Recording Format

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-recording-format` 是单文件容器 `fastsim-recording/1` 的无依赖实现。
它不依赖 FastSim SDK 和任何仿真器 Adapter，因此可以在轻量离线环境中检查和
读取录制文件。它提供的 typed reader 只负责离线读取数据，不会启动仿真器，也不
执行轨迹回放。

Writer 把规范化记录追加到可 seek 的二进制端口。finalize 会写入规范化索引、
完整性清单、completion footer 和定长 trailer。Reader 只有在验证完整容器后才
暴露记录，并支持按 stream、generation、tick 或仿真时间离线定位。

发行版 `0.2.3` 默认写入 FSR binary `1.1`，在线 profile 为
`fast-frame-sha256`。每个 frame 只用一次 SHA-256 覆盖 prefix、规范化 metadata 和
payload；index、footer、序列覆盖、stream 摘要、定长 trailer 与原子输出事务仍然
fail-closed，从录制热路径中移除了两次重复的完整 payload 扫描。显式指定
`integrity="strong"` 可在停机后离线生成与既有发行版逐字节兼容的 binary `1.0`
`strong-sha256-inventory` 文件。Reader 同时读取两种版本，并继续通过
`FSRReader.file_sha256` 暴露封存后的精确整文件摘要。

`0.2.3` 不改变 FSR 1.0/1.1 二进制布局和 canonical index 字节；writer 将 inventory
entry 增量写入 side spool，reader 逐 entry 解析索引。小文件与 `0.2.2` 字节完全一致，
新 reader 可读取历史 FSR v1。旧 reader 仍可读取未超过其旧版“整索引 JSON node”限制的
新文件；超大新索引需要 `0.2.3` reader。

```python
from io import BytesIO

from fastsim_recording_format import FSRReader, FSRWriter

port = BytesIO()
writer = FSRWriter(port)
writer.write_manifest({"run_id": "example"})
writer.define_schema("joint-state/1", {"type": "object"})
writer.define_stream("robot.joints", "joint-state/1", required=True)
writer.write_record(
    "robot.joints",
    record_sequence=1,
    source_sequence=1,
    generation=0,
    tick=0,
    sim_time_s=0.0,
    attributes={"dtype": "float32"},
    payload=b"binary sample",
)
writer.finalize(completion={"status": "succeeded"}, last_record_sequence=1)

reader = FSRReader(port)
record = reader.seek("robot.joints", generation=0, tick=0, mode="exact")
assert record is not None
assert reader.read_payload(record) == b"binary sample"
print(reader.file_sha256)
```

## Typed 离线读取

`FSRTypedReader` 在不依赖仿真器的情况下解码官方 Recorder 写入的 portable JSON、
raw RGB24 和 little-endian float64。安装可选 `images` extra 后，它也会校验并把 JPEG/PNG
RGB payload 解码为相同的 `RGBFrame` 类型。它借用一个已经完成完整验证的 `FSRReader`：
构造过程不会再次读取文件、不会创建第二个 Reader，也不会接管调用方二进制端口的
所有权。

```python
from fastsim_recording_format import FSRReader, FSRTypedReader

reader = FSRReader(port)  # 完整容器和完整性校验只执行一次
typed = FSRTypedReader.from_validated_reader(reader)

record = typed.seek("robot.joints", generation=0, tick=0, mode="exact")
assert record is not None and record.decoded == b"binary sample"

# 也可以直接解码已验证的 RecordRef，适合构建有界缓存。
reference = reader.records("robot.joints")[0]
decoded = typed.read(reference)
```

公开 typed API 还包括 `DecodedRecord`、`StreamKind`、`classify_stream`、
`decode_payload` 和 `FSRCodecError`。JSON 解码会拒绝重复 key 和非有限数，并执行
节点数与深度限制。RGB24 和 float64 payload 必须与声明的 shape、dtype、layout、
color space 和有限值约束一致。未知 codec 会 fail-closed；`raw` 不透明 payload
保持为 bytes，但声称是 RGB 或 calibration 的流必须显式声明受支持的 codec。

该包不会解压文件、跟随容器内路径或遍历目录。Artifact 选择、路径策略和输出事务
属于 FastSim Core 与 Record/Replay 插件。

## 规范化 metadata profile

FSR v1 固定使用 `fastsim-fsr-cjson/1`。该 profile 与 FastSim Core 的
simulation-contract-digest 规范化器相互独立。它使用 UTF-8，不使用 BOM 或空白；
mapping key 按 Unicode code point 排序；数组保留原始顺序；非 ASCII 文本不转义；
字符串使用 JSON 强制转义；整数使用十进制 token；浮点数必须有限，并使用
Python 3.11/3.12 `json` 的最短 round-trip 形式。因此 `1.0` 和 `-0.0` 的书写
差异会保留，`1e-07` 这类指数补位也属于 FSR v1 规范。非 Python 实现必须逐字节
复现包内发布的 golden vector。如需更换数值 profile，必须发布新的 FSR 格式版本，
不能静默改变 v1 字节。

## 安装与验证

支持 Python 3.11 和 3.12。基础包不依赖 FastSim、UniRoboSim、仿真器 SDK、NumPy 或图像
库。需要解码压缩 RGB 时安装图像 extra：

```bash
python -m pip install "fastsim-recording-format[images]==0.2.3"
```

未安装该 extra 时，容器校验及 raw/JSON/数值读取仍可使用；只有 typed JPEG/PNG 解码会以
带明确安装提示的 `FSRCodecError` 失败。

在本仓库中验证：

```bash
python -m pytest packages/fastsim-recording-format/tests -q
python -m ruff check \
  packages/fastsim-recording-format/src \
  packages/fastsim-recording-format/tests
cd packages/fastsim-recording-format
python -m mypy --config-file pyproject.toml src/fastsim_recording_format
python -m build
```

## 许可证与作者

作者：Hofee <lexhofee@gmail.com>

仓库许可证确定前，本包暂用 `LicenseRef-Pending`。
