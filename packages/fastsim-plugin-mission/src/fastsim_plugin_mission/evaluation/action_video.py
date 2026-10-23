# ruff: noqa: RUF001
"""Overlay an already computed Action evaluation onto recorded RGB cameras.

Video frames never participate in stage recognition or scoring.
"""

from __future__ import annotations

import argparse
import io
import json
import math
from bisect import bisect_right
from pathlib import Path

import cv2
import numpy as np
from fastsim_plugin_replay import ReplayReader
from PIL import Image, ImageDraw, ImageFont


def _remove_embedded_grasp_panel(image: Image.Image) -> Image.Image:
    """Erase the old third-person-only HUD before composing the fwx overlay."""
    frame = cv2.cvtColor(np.asarray(image), cv2.COLOR_RGB2BGR)
    height, width = frame.shape[:2]
    if width < 360 or height < 130:
        return image
    roi = frame[:, 25:340].astype(np.int16)
    panel_color = np.array([23, 14, 6], dtype=np.int16)  # BGR fill used by the embedded HUD.
    matching_rows = np.flatnonzero((np.linalg.norm(roi - panel_color, axis=2) < 18).mean(axis=1) > 0.65)
    if not len(matching_rows):
        return image
    panel_top = max(0, int(matching_rows.min()) - 3)
    panel_bottom = min(height - 1, int(matching_rows.max()) + 4)
    patch_bottom = min(height, panel_bottom + 8)
    mask = np.zeros((patch_bottom, 370), dtype=np.uint8)
    cv2.rectangle(mask, (16, panel_top), (351, panel_bottom), 255, -1)
    patch = frame[:patch_bottom, :370]
    cleaned = frame.copy()
    cleaned[:patch_bottom, :370] = cv2.inpaint(patch, mask, 5, cv2.INPAINT_TELEA)
    return Image.fromarray(cv2.cvtColor(cleaned, cv2.COLOR_BGR2RGB))


def _grasp_values(sample: dict | None) -> dict:
    if not sample:
        return {}
    observations = sample.get("state_observations", {})
    for observation in observations.values():
        value = observation.get("value", {})
        if "displacement_m" in value:
            return value
    return {}


def _draw_grasp_status(draw, *, x: int, y: int, font, info_font, sample: dict | None, criteria: dict):
    values = _grasp_values(sample)
    state = values.get("state", "waiting_for_motion")
    phase = {
        "waiting_for_motion": "待抓取",
        "grace": "抓取接触",
        "verifying": "抓取稳定性检测",
        "passed": "抓取稳定性检测",
        "failed": "抓取稳定性检测",
    }.get(state, "待抓取")
    displacement_mm = float(values.get("displacement_m") or 0.0) * 1000
    motion_time = values.get("motion_time_s")
    elapsed = 0.0 if motion_time is None else max(0.0, float(sample["t"]) - float(motion_time))
    tau_s = float(criteria.get("tau_s", 1.0))
    elapsed = min(elapsed, tau_s)
    relative_position = values.get("relative_position_error_m")
    relative_rotation = values.get("relative_rotation_error_rad")
    relative_mm = "--" if relative_position is None else f"{float(relative_position) * 1000:.2f}"
    rotation_deg = "--" if relative_rotation is None else f"{math.degrees(float(relative_rotation)):.2f}"
    stable_elapsed = float(values.get("verify_elapsed_s") or 0.0)
    motion_threshold_mm = float(criteria.get("motion_position_threshold_mm", 5.0))
    relative_threshold_mm = float(criteria.get("relative_position_tolerance_mm", 10.0))
    rotation_threshold_deg = float(criteria.get("rotation_tolerance_deg", 5.0))
    stability_duration_s = float(criteria.get("stability_duration_s", 0.75))

    standard, indicator, detail = {
        "待抓取": (
            "抓取对象移动",
            f"物体位置偏移 {displacement_mm:.2f}/{motion_threshold_mm:.2f} mm",
            None,
        ),
        "抓取接触": (
            "等待抓取对象稳定",
            f"过渡时间 {elapsed:.2f}/{tau_s:.2f} s",
            None,
        ),
        "抓取稳定性检测": (
            "抓取对象相对夹爪位姿不变",
            f"稳定检测 {stable_elapsed:.2f}/{stability_duration_s:.2f} s",
            f"物体相对夹爪位移 {relative_mm}/{relative_threshold_mm:.2f} mm；转角 "
            f"{rotation_deg}/{rotation_threshold_deg:g}°",
        ),
    }[phase]
    draw.text((x, y), f"任务阶段：{phase}", font=font, fill="#ffd34d")
    draw.text((x, y + 36), f"阶段标准：{standard}", font=font, fill="white")
    draw.text((x, y + 72), f"检测指标：{indicator}", font=font, fill="white")
    if detail:
        draw.text((x, y + 108), detail, font=font, fill="white")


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
    info_font = ImageFont.truetype(str(font_path), 14) if font_path.is_file() else ImageFont.load_default()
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
        header_height = 150
        footer_height = 300
        height = header_height + rows * 360 + footer_height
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
                draw.rectangle((0, 0, width, header_height), fill="#17273a")
                done_count = bisect_right(event_times, time_s)
                sample_index = bisect_right(series_times, time_s) - 1
                active = series[sample_index].get("active", []) if sample_index >= 0 else []
                title = "、".join(active[:3]) if active else "等待动作状态"
                draw.text((24, 10), "已完成任务得分", font=small, fill="#c7d8e8")
                completed_lines = [
                    f"{event['node_id'].replace('_', ' ')}：{event['score']}分"
                    for event in events[:done_count]
                    if event.get("score") is not None
                ]
                max_left_width = width - 460
                # Keep the score list inside the left header column when many stages exist.
                rows_text = []
                current = ""
                for word in completed_lines:
                    candidate = f"{current}；{word}" if current else word
                    if current and draw.textbbox((0, 0), candidate, font=small)[2] > max_left_width:
                        rows_text.append(current)
                        current = word
                    else:
                        current = candidate
                if current:
                    rows_text.append(current)
                for row_index, line in enumerate(rows_text[:4]):
                    draw.text((24, 42 + row_index * 24), line, font=small, fill="white")
                total = report.get("total_score")
                result = f"{total:.0f}分" if isinstance(total, (float, int)) else "--分"
                right_title = f"最终评测：{result}"
                right_progress = f"任务进程：{done_count}/{report['coverage']['eligible']}"
                right_x = width - 24 - draw.textbbox((0, 0), right_title, font=font)[2]
                draw.text((right_x, 10), right_title, font=font, fill="white")
                right_x = width - 24 - draw.textbbox((0, 0), right_progress, font=small)[2]
                draw.text((right_x, 54), right_progress, font=small, fill="#c7d8e8")
                for camera_index, (camera, record) in enumerate(zip(cameras, records, strict=True)):
                    col, row = camera_index % cols, camera_index // cols
                    x, y = col * 640, header_height + row * 360
                    image = Image.open(io.BytesIO(record.payload)).convert("RGB")
                    if camera == "cameras.third_person.rgb":
                        image = _remove_embedded_grasp_panel(image)
                    image = image.resize((640, 360))
                    canvas.paste(image, (x, y))
                    draw.rectangle((x, y, x + 640, y + 32), fill="#07111f")
                    draw.text((x + 10, y + 3), camera, font=small, fill="white")
                footer_top = header_height + rows * 360
                all_done = done_count >= report["coverage"]["eligible"] and report["coverage"]["eligible"] > 0
                footer_title = "全部完成" if all_done else f"当前任务：{title.replace('_', ' ')}"
                draw.text((24, footer_top + 14), footer_title, font=font, fill="white")
                if not all_done:
                    _draw_grasp_status(
                        draw,
                        x=24,
                        y=footer_top + 54,
                        font=small,
                        info_font=info_font,
                        sample=series[sample_index] if sample_index >= 0 else None,
                        criteria=report.get("grasp_criteria", {}),
                    )
                # Keep fwx's original stage-progress timeline, positioned in the lower-right panel.
                left, right = 620, width - 30
                graph_top, graph_bottom = footer_top + 30, height - 38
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
                final_draw.rectangle((0, 0, width, header_height), fill="#173c39")
                total = report.get("total_score")
                result = f"{total:.1f} 分" if isinstance(total, (float, int)) else "未形成完整总分"
                final_draw.text((24, 10), "已完成任务得分", font=small, fill="#c7f5df")
                completed_lines = [
                    f"{event['node_id'].replace('_', ' ')}：{event['score']}分"
                    for event in events if event.get("score") is not None
                ]
                for row_index, line in enumerate(completed_lines[:4]):
                    final_draw.text((24, 42 + row_index * 24), line, font=small, fill="white")
                final_title = f"最终评测：{result}"
                final_progress = f"任务进程：{report['coverage']['eligible']}/{report['coverage']['eligible']}"
                right_x = width - 24 - final_draw.textbbox((0, 0), final_title, font=font)[2]
                final_draw.text((right_x, 10), final_title, font=font, fill="white")
                right_x = width - 24 - final_draw.textbbox((0, 0), final_progress, font=small)[2]
                final_draw.text((right_x, 54), final_progress, font=small, fill="#c7f5df")
                footer_top = header_height + rows * 360
                final_draw.text((24, footer_top + 14), "全部完成", font=font, fill="white")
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
