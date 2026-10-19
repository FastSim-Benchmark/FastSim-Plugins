# ruff: noqa: RUF001  # Chinese overlay labels intentionally use Chinese punctuation.
#!/usr/bin/env python3
"""Three recorded RGB streams aligned to five state-derived boundary points."""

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

CAMERAS = ("camera", "camera_wide", "camera_coffee")
VIEW_NAMES = ("机器人上方", "厨房广角", "咖啡机视角")
STAGES = (
    ("pick_mug", "拿杯过程"),
    ("carry_to_machine", "携杯导航过程"),
    ("place_on_tray", "放置过程"),
    ("approach_button", "接近按钮过程"),
    ("press_button", "按钮按动过程"),
)
BOUNDARIES = ("拿杯结束", "进入咖啡机区域", "杯子放置完成", "按钮开始", "按钮结束（回弹）")
SCORE_LABELS = (("pick", "拿杯"), ("navigation", "导航"), ("placement", "放置"), ("button", "按钮及回弹"))
SIZE = (1920, 1020)


def load_stage_times(path):
    run = json.loads(Path(path).read_text())["runs"][0]
    events = run["events"]
    output = []
    previous = 0.0
    for stage, name in STAGES:
        event = next((e for e in events if e["event"] == "completed" and e["stage"] == stage), None)
        end = None if event is None else float(event["evidence"]["sim_time_s"])
        output.append((stage, name, previous, end))
        if end is not None:
            previous = end
    return output


def stage_at(time_s, stages):
    for index, (stage, name, _start, end) in enumerate(stages):
        if end is None or time_s < end:
            return index, stage, name
    return len(stages), "completed", "五个状态点已识别 · 后续画面继续回放"


def outcome_for_frame(outcome, time_s, stages, *, is_last_rgb):
    """Do not reveal a terminal result before its source could have existed.

    Success is anchored to the final physical boundary. Failure and incomplete
    outcomes have no simulation timestamp in the Run result, so they appear on
    the final recorded RGB frame only. That frame is the latest visual evidence
    available; no model-failure time is inferred from the trajectory.
    """
    if outcome is None:
        return None
    if outcome["status"] == "success":
        final_boundary = stages[-1][3]
        return outcome if final_boundary is not None and time_s >= final_boundary else None
    return outcome if is_last_rgb else None


def draw_frame(images, time_s, stages, font, small, speed, duration, sample, score_state=None, outcome=None):
    canvas = Image.new("RGB", SIZE, "#101723")
    d = ImageDraw.Draw(canvas)
    _, _, name = stage_at(time_s, stages)
    d.rectangle((0, 0, 1920, 112), fill="#17273a")
    d.text((26, 14), f"动作区间：{name}", font=font, fill="white")
    d.text(
        (26, 67), f"仿真时间 {time_s:06.2f}s  ·  {speed}×  ·  相邻物体状态点之间为动作过程", font=small, fill="#c3d4e6"
    )
    if outcome is None:
        d.rounded_rectangle((1270, 8, 1894, 104), radius=10, fill="#293b50")
        d.text((1286, 14), "评测进行中", font=small, fill="white")
    else:
        status = outcome["status"]
        labels = {"success": "成功", "failed": "失败", "incomplete": "未完成"}
        failure = outcome.get("failure", {})
        code = str(failure.get("code", ""))
        fill = "#166534" if status == "success" else "#8a3030"
        d.rounded_rectangle((1270, 8, 1894, 104), radius=10, fill=fill)
        d.text((1286, 14), f"最终评测：{labels[status]}", font=small, fill="white")
        d.text((1286, 53), code[:43], font=small, fill="white")
    for col, (im, title) in enumerate(zip(images, VIEW_NAMES, strict=True)):
        canvas.paste(im, (640 * col, 112))
        d.rectangle((640 * col, 112, 640 * (col + 1), 146), fill="#080e16")
        d.text((640 * col + 12, 114), title, font=small, fill="white")
    for i, ((_, _, _, end), label) in enumerate(zip(stages, BOUNDARIES, strict=True)):
        x = 24 + i * 377
        done = end is not None and time_s >= end
        d.rounded_rectangle((x, 488, x + 360, 557), radius=10, fill="#34d399" if done else "#293b50")
        color = "#0b2330" if done else "#dbe6f3"
        d.text((x + 12, 493), f"{i + 1}. {label}", font=small, fill=color)
        d.text((x + 12, 524), f"{end:.3f}s  已检测" if done else "尚未检测", font=small, fill=color)
    score_state = score_state or {}
    scores = score_state.get("scores", {})
    finalized = set(score_state.get("finalized", ()))
    for i, (key, label) in enumerate(SCORE_LABELS):
        x = 24 + i * 377
        value = scores.get(key)
        d.rounded_rectangle((x, 574, x + 360, 658), radius=10, fill="#253c4d" if value is None else "#226452")
        d.text((x + 12, 580), f"{label}  {'--' if value is None else str(value)} 分", font=small, fill="white")
        status = "待评分" if value is None else ("已结算" if key in finalized else "分数随状态更新")
        d.text((x + 12, 617), status, font=small, fill="#bed6e2")
    average = score_state.get("current_average")
    x = 24 + 4 * 377
    d.rounded_rectangle((x, 574, x + 360, 658), radius=10, fill="#7b5b26" if average is not None else "#253c4d")
    total_label = (
        "已观测均分" if outcome is not None and outcome["status"] != "success"
        else ("总分" if len(finalized) == 4 else "当前均分")
    )
    d.text((x + 12, 580), f"{total_label}  {'--' if average is None else f'{average:.1f}'}", font=small, fill="white")
    d.text((x + 12, 617), f"已结算 {len(finalized)}/4 项", font=small, fill="#f6e8c5")
    left, right, top, bottom = 210, 1880, 714, 925

    def px(t):
        return left + t / duration * (right - left)

    def py(n):
        return bottom - n * (bottom - top) / 5

    for i in range(6):
        d.line((left, py(i), right, py(i)), fill="#2c3e51")
        d.text((24, py(i) - 15), f"已检测 {i} 个点", font=small, fill="#b6c9dd")
    last = 0.0
    completed_count = 0
    for _, _, _, end in stages:
        if end is None or end > time_s:
            break
        d.line((px(last), py(completed_count), px(end), py(completed_count)), fill="#57d6ff", width=5)
        d.line((px(end), py(completed_count), px(end), py(completed_count + 1)), fill="#57d6ff", width=4)
        last = end
        completed_count += 1
    if time_s > last:
        d.line((px(last), py(completed_count), px(min(duration, time_s)), py(completed_count)), fill="#57d6ff", width=5)
    for t in range(0, int(duration) + 1, 10):
        d.text((px(t) - 14, bottom + 6), str(t), font=small, fill="#b6c9dd")
    cursor = px(min(time_s, duration))
    d.line((cursor, top - 12, cursor, bottom + 4), fill="#fbbf24", width=3)
    d.text((max(left, min(cursor - 40, right - 100)), top - 36), f"{time_s:.2f}s", font=small, fill="#fbbf24")
    obs = sample.get("state_observations", {})

    def number(key, scale=1):
        value = obs.get(key, {}).get("value")
        return "未知" if value is None else f"{value * scale:.2f}"

    pos = obs.get("mug_at_machine", {}).get("value")
    local = "未知" if pos is None else ", ".join(f"{v:.3f}" for v in pos)
    d.text(
        (26, 973),
        f"杯子上移 {number('mug_lifted', 1000)} mm  |  杯子相对咖啡机 ({local}) m",
        font=small,
        fill="#c3d4e6",
    )
    d.text(
        (1100, 973),
        f"按钮位移 {number('button_started', 1000)} mm  |  回退 {number('button_rebounding', 1000)} mm",
        font=small,
        fill="#c3d4e6",
    )
    return canvas


def main():
    p = argparse.ArgumentParser()
    p.add_argument("recording", type=Path)
    p.add_argument("progress", type=Path)
    p.add_argument("--output", type=Path, required=True)
    p.add_argument("--stride", type=int, default=1)
    p.add_argument("--font", type=Path, help="CJK TrueType/OpenType font for Chinese overlays")
    a = p.parse_args()
    if a.stride < 1:
        raise ValueError("stride must be positive")
    stages = load_stage_times(a.progress)
    progress = json.loads(a.progress.read_text())
    run = progress["runs"][0]
    outcome = progress.get("outcome", run.get("outcome"))
    series = run["series"]
    times = [s["t"] for s in series]
    duration = max(times[-1] if times else 0.0, 1.0)
    score_events = run.get("task_scores", {}).get("events", [])
    score_times = [e["sim_time_s"] for e in score_events]
    font_path = a.font or Path("/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc")
    if not font_path.is_file():
        raise FileNotFoundError(f"CJK overlay font is unavailable: {font_path}; pass --font PATH")
    font = ImageFont.truetype(str(font_path), 34)
    small = ImageFont.truetype(str(font_path), 22)
    a.output.parent.mkdir(parents=True, exist_ok=True)
    writer = cv2.VideoWriter(str(a.output), cv2.VideoWriter_fourcc(*"mp4v"), 15, SIZE)
    if not writer.isOpened():
        raise RuntimeError("Cannot open video writer")
    count = 0
    previous = None

    def write_frame(index, records, time_s, *, is_last_rgb):
        nonlocal count
        if index % a.stride and not is_last_rgb:
            return
        images = [
            Image.open(io.BytesIO(record.payload)).convert("RGB").resize(
                (640, 360), Image.Resampling.LANCZOS
            )
            for record in records
        ]
        k = bisect_right(times, time_s) - 1
        sample = series[k] if k >= 0 else {}
        score_index = bisect_right(score_times, time_s) - 1
        score_state = score_events[score_index] if score_index >= 0 else None
        frame_outcome = outcome_for_frame(outcome, time_s, stages, is_last_rgb=is_last_rgb)
        canvas = draw_frame(
            images, time_s, stages, font, small, a.stride, duration, sample, score_state, frame_outcome
        )
        writer.write(cv2.cvtColor(np.asarray(canvas), cv2.COLOR_RGB2BGR))
        count += 1
        if count % 300 == 0:
            print(f"encoded {count} frames at {time_s:.2f}s", flush=True)

    try:
        with ReplayReader.open(a.recording, max_bytes=1024**3) as reader:
            streams = [reader.iter_records(f"cameras.{c}.rgb") for c in CAMERAS]
            # One-record lookahead finds the true final synchronized RGB frame
            # without rereading a large FSR recording.
            pending = None
            for i, records in enumerate(zip(*streams, strict=True)):
                t = float(records[0].ref.sim_time_s)
                if any(abs(float(r.ref.sim_time_s) - t) > 1e-6 for r in records):
                    raise ValueError("Camera timestamps differ")
                if previous is not None and abs(t - previous - 1 / 15) > 1e-5:
                    raise ValueError("Nonuniform camera cadence")
                previous = t
                if pending is not None:
                    write_frame(*pending, is_last_rgb=False)
                pending = (i, records, t)
            if pending is not None:
                write_frame(*pending, is_last_rgb=True)
    finally:
        writer.release()
    if count == 0:
        a.output.unlink(missing_ok=True)
        raise ValueError("recording contains no synchronized RGB frames")
    print(
        json.dumps(
            {"output": str(a.output), "frames": count, "last_rgb_time": previous, "boundaries": stages},
            ensure_ascii=False,
        ),
        flush=True,
    )


if __name__ == "__main__":
    main()
