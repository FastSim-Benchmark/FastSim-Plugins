# ruff: noqa: RUF001
"""Overlay an already computed Action evaluation onto recorded RGB cameras.

Video frames never participate in stage recognition or scoring.
"""

from __future__ import annotations

import argparse
import io
import json
from bisect import bisect_right
from pathlib import Path

import cv2
import numpy as np
from fastsim_plugin_replay import ReplayReader
from PIL import Image, ImageDraw, ImageFont


def export_action_video(recording: Path, report_path: Path, output: Path, *, stride: int = 1):
    if stride < 1:
        raise ValueError("stride must be positive")
    report = json.loads(Path(report_path).read_text(encoding="utf-8"))
    events = sorted((e for e in report["events"] if e["event"] == "completed"), key=lambda e: e["t"])
    event_times = [float(e["t"]) for e in events]
    series = report.get("series", ())
    series_times = [float(item["t"]) for item in series]
    duration = max(series_times[-1] if series_times else 0.0, event_times[-1] if event_times else 0.0, 1.0)
    font_path = Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    font = ImageFont.truetype(str(font_path), 26) if font_path.is_file() else ImageFont.load_default()
    small = ImageFont.truetype(str(font_path), 19) if font_path.is_file() else ImageFont.load_default()
    output = Path(output)
    output.parent.mkdir(parents=True, exist_ok=True)
    count = 0
    summary_frames = 0
    last_canvas = None
    with ReplayReader.open(recording, max_bytes=1024**3) as reader:
        cameras = tuple(
            sorted(
                stream.stream_id
                for stream in reader.streams
                if stream.stream_id.startswith("cameras.") and stream.stream_id.endswith(".rgb")
            )
        )
        if not cameras:
            raise ValueError("recording has no RGB camera streams")
        cols = min(3, len(cameras))
        rows = (len(cameras) + cols - 1) // cols
        width = max(1280, cols * 640)
        height = 110 + rows * 360 + 300
        writer = cv2.VideoWriter(str(output), cv2.VideoWriter_fourcc(*"mp4v"), 15, (width, height))
        if not writer.isOpened():
            raise RuntimeError("cannot open video writer")
        previous = None
        try:
            streams = [reader.iter_records(camera) for camera in cameras]
            for index, records in enumerate(zip(*streams, strict=True)):
                time_s = float(records[0].ref.sim_time_s)
                if any(abs(float(item.ref.sim_time_s) - time_s) > 1e-6 for item in records):
                    raise ValueError("RGB cameras have different timestamps; cannot silently misalign frames")
                if previous is not None and time_s <= previous:
                    raise ValueError("RGB timestamps are not increasing")
                previous = time_s
                if index % stride:
                    continue
                canvas = Image.new("RGB", (width, height), "#101723")
                draw = ImageDraw.Draw(canvas)
                draw.rectangle((0, 0, width, 110), fill="#17273a")
                done_count = bisect_right(event_times, time_s)
                scored = [event["score"] for event in events[:done_count] if event.get("score") is not None]
                mean = sum(scored) / len(scored) if scored else None
                sample_index = bisect_right(series_times, time_s) - 1
                active = series[sample_index].get("active", []) if sample_index >= 0 else []
                title = "、".join(active[:3]) if active else "等待动作状态"
                draw.text((24, 12), f"当前阶段：{title}", font=font, fill="white")
                draw.text(
                    (24, 58),
                    f"仿真 {time_s:.2f}s  |  已完成 {done_count}/{report['coverage']['eligible']} 个动作"
                    f"  |  已评分均分 {'--' if mean is None else f'{mean:.1f}'}",
                    font=small,
                    fill="#c7d8e8",
                )
                for camera_index, (camera, record) in enumerate(zip(cameras, records, strict=True)):
                    col, row = camera_index % cols, camera_index // cols
                    x, y = col * 640, 110 + row * 360
                    image = Image.open(io.BytesIO(record.payload)).convert("RGB").resize((640, 360))
                    canvas.paste(image, (x, y))
                    draw.rectangle((x, y, x + 640, y + 32), fill="#07111f")
                    draw.text((x + 10, y + 3), camera, font=small, fill="white")
                top = 120 + rows * 360
                draw.text((24, top), "阶段识别与得分", font=font, fill="white")
                recent = events[max(0, done_count - 5) : done_count]
                for j, event in enumerate(recent):
                    draw.text(
                        (24, top + 42 + j * 31),
                        f"{event['t']:.2f}s  {event['node_id']}  {event['score']} 分",
                        font=small,
                        fill="#90f2d2",
                    )
                left, right = 620, width - 30
                graph_top, graph_bottom = top + 30, height - 38
                draw.rectangle((left, graph_top, right, graph_bottom), outline="#4e6478", width=2)
                cursor = left + (right - left) * min(time_s, duration) / duration
                prev_x, prev_y = left, graph_bottom
                for k, event in enumerate(events[:done_count], 1):
                    x = left + (right - left) * min(event["t"], duration) / duration
                    y = graph_bottom - (graph_bottom - graph_top) * k / max(1, report["coverage"]["eligible"])
                    draw.line((prev_x, prev_y, x, prev_y), fill="#57d6ff", width=4)
                    draw.line((x, prev_y, x, y), fill="#57d6ff", width=4)
                    prev_x, prev_y = x, y
                draw.line((prev_x, prev_y, cursor, prev_y), fill="#57d6ff", width=4)
                draw.line((cursor, graph_top, cursor, graph_bottom), fill="#fbbf24", width=2)
                draw.text((left, graph_bottom + 5), "0s", font=small, fill="#c7d8e8")
                draw.text((right - 85, graph_bottom + 5), f"{duration:.0f}s", font=small, fill="#c7d8e8")
                writer.write(cv2.cvtColor(np.asarray(canvas), cv2.COLOR_RGB2BGR))
                last_canvas = canvas
                count += 1
            if last_canvas is not None:
                final = last_canvas.copy()
                final_draw = ImageDraw.Draw(final)
                final_draw.rectangle((0, 0, width, 110), fill="#173c39")
                total = report.get("total_score")
                result = f"{total:.1f} 分" if isinstance(total, (float, int)) else "未形成完整总分"
                final_draw.text((24, 12), f"最终评测：{result}", font=font, fill="white")
                final_draw.text(
                    (24, 58),
                    f"覆盖 {report['coverage']['scored']}/{report['coverage']['eligible']}  "
                    "|  摄像头末帧保持，结论来自评测报告",
                    font=small,
                    fill="#c7f5df",
                )
                encoded = cv2.cvtColor(np.asarray(final), cv2.COLOR_RGB2BGR)
                for _ in range(30):
                    writer.write(encoded)
                    summary_frames += 1
        finally:
            writer.release()
    if count == 0:
        output.unlink(missing_ok=True)
        raise ValueError("no RGB frames encoded")
    return {
        "output": str(output),
        "rgb_frames": count,
        "summary_frames": summary_frames,
        "cameras": cameras,
        "last_rgb_time_s": previous,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("recording", type=Path)
    parser.add_argument("report", type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--stride", type=int, default=1)
    args = parser.parse_args()
    print(
        json.dumps(
            export_action_video(args.recording, args.report, args.output, stride=args.stride), ensure_ascii=False
        )
    )


if __name__ == "__main__":
    main()
