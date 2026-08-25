# FastSim Recording Format

[English](README.md) | [简体中文](README.zh-CN.md)

`fastsim-recording-format` 是单文件容器 `fastsim-recording/1` 的无依赖实现。
它不依赖 FastSim SDK 和任何仿真器 Adapter，因此可以在轻量离线环境中检查和
回放录制文件。

Writer 把规范化记录追加到可 seek 的二进制端口。finalize 会写入规范化索引、
SHA-256 清单、completion footer 和定长 trailer。Reader 只有在验证完整容器后才
暴露记录，并支持按 stream、generation、tick 或仿真时间离线定位。

发行版 `0.1.1` 新增了 typed Python 消费者需要的 PEP 561 标记。它没有改变
`fastsim-recording/1` 字节、`fastsim-fsr-cjson/1` 规范化 profile 或 FSR v1
兼容性。Python 发行包版本与录制文件格式版本是两个有意区分的身份。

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
```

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

支持 Python 3.11 和 3.12。运行时不依赖 FastSim、UniRoboSim、仿真器 SDK 或 NumPy。

```bash
python -m pip install "fastsim-recording-format==0.1.1"
```

在本仓库中验证：

```bash
python -m pytest packages/fastsim-recording-format/tests -q
python -m ruff check \
  packages/fastsim-recording-format/src \
  packages/fastsim-recording-format/tests
cd packages/fastsim-recording-format
python -m mypy --config-file pyproject.toml
python -m build
```

## 许可证与作者

作者：Hofee <lexhofee@gmail.com>

仓库许可证确定前，本包暂用 `LicenseRef-Pending`。
