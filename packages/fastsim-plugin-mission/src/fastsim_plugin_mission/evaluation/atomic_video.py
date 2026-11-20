"""Audited multi-camera video of the actual model-controlled execution window."""

# Chinese UI captions intentionally use Chinese punctuation.
# ruff: noqa: RUF001

import bisect
import hashlib
import json
import math
import subprocess
from itertools import pairwise
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont, ImageOps

from .artifacts import sha256
from .artifacts import write_json as atomic_json
from .completion_policy import ANY_FLIP_SUCCESS, FRUIT_CURRENT_SUCCESS
from .video_sampling import capture_gap_audit


def fruit_policy_caption(final):
    """Describe the same source-derived equal shares used by scoring."""
    contract = final.get("fruit_score_contract") or {}
    count = contract.get("fruit_count", len(final["actions"]))
    points = contract.get("points_per_fruit", 100.0 / count)
    label = f"{points:g}" if float(points).is_integer() else f"{points:.1f}"
    return (f"水果：源{count}个，每个当前在盘内得{label}分；内缘裕量2mm、支撑间隙-5至+10mm、连续0.75秒；"
            f"掉出撤分，{count}个同时达标才成功。")


def export(run, scoring, output, *, cameras=None, physics_hz=60, fps=15, capture_hz=30, max_capture_gap_s=0.25):
    run, scoring, output = map(Path, (run, scoring, output))
    result = json.loads((run / "run-result.json").read_text())
    final = json.loads((scoring / "scoring-final.json").read_text())
    points = [json.loads(line) for line in (scoring / "scoring-timeline.jsonl").read_text().splitlines()]
    times = [p["sim_time_s"] for p in points]
    if not times or any(b < a for a, b in pairwise(times)):
        raise ValueError("Missing or unordered scoring timeline")
    records = [json.loads(line) for line in (run / "rgb-timestamps.jsonl").read_text().splitlines()]
    cameras = tuple(cameras or dict.fromkeys(r["camera"] for r in records))
    if not cameras:
        raise ValueError("No configured camera captures; disable video or configure cameras")
    streams = {c: sorted((r for r in records if r["camera"] == c), key=lambda r: r["tick"]) for c in cameras}
    ticks = {c: [r["tick"] for r in rows] for c, rows in streams.items()}
    if any(not t or len(t) != len(set(t)) for t in ticks.values()):
        raise ValueError("Missing or duplicated RGB timestamps")
    first = min(t[0] for t in ticks.values())
    last = max(t[-1] for t in ticks.values())
    if any(t[0] != first or t[-1] != last for t in ticks.values()):
        raise ValueError("Different camera capture windows")
    sampling = capture_gap_audit(ticks, physics_hz=physics_hz, capture_hz=capture_hz, max_gap_s=max_capture_gap_s)
    gaps = sampling["max_capture_gap_ticks"]
    if (
        first > math.ceil(physics_hz / capture_hz)
        or abs(last / physics_hz - result["sim_duration_s"]) > math.ceil(physics_hz / capture_hz) / physics_hz + 1e-6
    ):
        raise ValueError("Video does not cover the actual execution window")
    count = math.ceil((last - first + 1) / physics_hz * fps)
    batchpath = scoring / "batch-summary-after-episode.json"
    batch = json.loads(batchpath.read_text()) if batchpath.exists() else {}
    atom_ids = tuple(final["actions"])
    deadline = final.get("evaluation_deadline_s")
    time_limit_caption = f"本条仿真限时 {deadline:g} 秒。" if deadline is not None else "以本条仿真限时结算。"
    hud_rows = math.ceil(len(atom_ids) / 2)
    columns = min(3, len(cameras))
    camera_rows = math.ceil(len(cameras) / columns)
    hud_y = 125 + 400 * camera_rows
    height = hud_y + hud_rows * 62 + 130
    height += height % 2
    output.parent.mkdir(parents=True, exist_ok=True)
    raw = output.with_name(output.stem + ".raw.mp4")
    writer = cv2.VideoWriter(str(raw), cv2.VideoWriter_fourcc(*"mp4v"), fps, (1920, height))
    if not writer.isOpened():
        raise RuntimeError("Cannot create video")
    fontpath = next(
        (
            p
            for p in (
                "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
                "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            )
            if Path(p).is_file()
        ),
        None,
    )
    if fontpath is None:
        raise RuntimeError("Install a TrueType font for video captions")
    font = ImageFont.truetype(fontpath, 26)
    small = ImageFont.truetype(fontpath, 22)
    states = {"pending": "进行中", "completed": "达标", "failed": "未达标", "unknown": "证据不足"}
    cache = {}
    try:
        for i in range(count):
            tick = last if i == count - 1 else first + i * physics_hz / fps
            t = tick / physics_hz
            index = bisect.bisect_right(times, t) - 1
            point = final if i == count - 1 else points[index] if index >= 0 else {}
            canvas = Image.new("RGB", (1920, height), "#101826")
            draw = ImageDraw.Draw(canvas)
            mode = "FSR轨迹假推理" if result.get("evaluation_mode") == "fsr_mock_inference" else "模型在线评测"
            draw.text((20, 12), f"{result['sample_id']}   仿真 {t:.2f} s   {mode}", font=font, fill="white")
            draw.text(
                (20, 52), "Mission Evaluation · YAML原子任务 / "
                + ("水果当前状态计分，出盘撤分"
                   if final.get("success_policy") == FRUIT_CURRENT_SUCCESS else "完成结果锁存")
                + " / 真实观测视频", font=small, fill="#a8d8ff"
            )
            for j, c in enumerate(cameras):
                k = max(0, bisect.bisect_right(ticks[c], tick) - 1)
                path = streams[c][k]["path"]
                if cache.get(c, (None, None))[0] != path:
                    actual = Path(path) if Path(path).exists() else run / "rgb" / c / Path(path).name
                    with Image.open(actual) as image:
                        cache[c] = (path, ImageOps.pad(image.convert("RGB"), (1920 // columns, 400), color="#101826"))
                canvas.paste(cache[c][1], ((j % columns) * (1920 // columns), 100 + (j // columns) * 400))
                draw.text(
                    ((j % columns) * (1920 // columns) + 12, 105 + (j // columns) * 400), c, font=small, fill="#ffcf75"
                )
                age_ticks = tick - ticks[c][k]
                if age_ticks + 1e-9 >= physics_hz / capture_hz:
                    draw.text(
                        ((j % columns) * (1920 // columns) + 12, 135 + (j // columns) * 400),
                        f"采样缺帧，保持上一画面 {age_ticks / physics_hz:.2f} s",
                        font=small,
                        fill="#ffcf75",
                    )
            for j, key in enumerate(atom_ids):
                a = point.get("actions", {}).get(key, {})
                decimals = 1 if a.get("kind") == "containment" and not float(a.get("max_score", 0)).is_integer() else 0
                score = "待定" if a.get("score") is None else f"{a['score']:.{decimals}f}"
                color = (
                    "#83d9b5"
                    if a.get("status") == "completed"
                    else "#ffc68c"
                    if a.get("status") == "failed"
                    else "#a8c9ef"
                )
                x = 20 + (j % 2) * 960
                y = hud_y + (j // 2) * 62
                draw.text(
                    (x, y),
                    a.get("label", key) + ": " + states.get(a.get("status"), "等待证据") + "   " + score + " 分",
                    font=font,
                    fill=color,
                )
                if a.get("kind") == "containment":
                    m = a.get("metrics", {})
                    gap = m.get("support_gap_m")
                    text = ("当前在盘内" if m.get("inside") is True else "当前未在盘内"
                            if m.get("inside") is False else "等待物理证据")
                    if m.get("support_mode") == "stacked_fruit":
                        chain = "→".join(v.removeprefix("objects.") for v in m.get("support_path", ()))
                        contact_gap = (m.get("support_contact") or {}).get("gap_m")
                        text += f"；叠放 {chain}"
                        if contact_gap is not None:
                            text += f" 接触间隙 {contact_gap*1000:.1f}mm"
                    else:
                        text += "；支撑间隙 —" if gap is None else f"；盘面间隙 {gap*1000:.1f} mm"
                    text += f"；连续 {m.get('stable_s', 0):.2f} / 0.75 s"
                    draw.text((x, y + 31), text, font=small, fill="white")
                elif a.get("kind") == "flip":
                    m = a.get("metrics", {})
                    angle = m.get("angle_deg")
                    angle_text = "—" if angle is None else f"{angle:.1f}°"
                    text = (f"相对翻转 {angle_text}；90°稳定 {m.get('stable_90_s', 0):.2f}s；"
                            f"180°稳定 {m.get('stable_180_s', 0):.2f}s")
                    draw.text((x, y + 31), text, font=small, fill="white")
                elif a.get("kind") == "coffee":
                    m = a.get("current_metrics") or a.get("metrics", {})
                    peak = m.get("peak_displacement_m")
                    particle_count = m.get("contained_particles")
                    if particle_count is None:
                        particle_count = m.get("last_observed_contained_particles")
                    text = "按钮 —" if peak is None else f"按钮 {peak * 1000:.3f} mm"
                    text += "；杯内粒子 " + ("—" if particle_count is None else str(particle_count))
                    text += "；液量已稳定" if m.get("completion_ready") else "；等待液量停止增长"
                    draw.text((x, y + 31), text, font=small, fill="white")
                elif a.get("kind") == "insertion":
                    m = a.get("metrics", {})
                    depth, radial = m.get("depth_m"), m.get("radial_error_m")
                    text = "插入深度 " + ("未知" if depth is None else f"{depth * 1000:.2f} mm")
                    text += "；横向偏差 " + ("未知" if radial is None else f"{radial * 1000:.2f} mm")
                    text += "；已松爪" if m.get("released") else "；待松爪"
                    text += f"；稳定 {m.get('stable_s', 0.):.2f} s"
                    draw.text((x, y + 31), text, font=small, fill="white")
                elif a.get("kind") == "place":
                    m = a.get("metrics", {})
                    v = m.get("position", {}).get("value")
                    err = "—" if v is None else f"{v * 100:.2f} cm"
                    if a.get('placement_policy') == 'container_released_stable/1':
                        container = m.get('container_containment') or {}
                        fraction = container.get('inside_fraction')
                        shown = '未知' if fraction is None else f'{fraction * 100:.1f}%'
                        release = m.get('release_stability') or {}
                        text = f'容器内部覆盖 {shown}；稳定 {release.get("stable_s", 0):.2f}/0.75 s；' + ('已松爪' if release.get('released') else '未松爪')
                    elif a.get("placement_policy") == "position_only/2":
                        tolerance = a.get("rule", {}).get("position_tolerance_m", 0.10)
                        text = f"物体根位置3D误差 {err} / {tolerance * 100:g} cm；仅位置判定"
                    elif a.get("placement_policy") == "root_distance_and_surface_gap/3" or "surface_proximity" in m:
                        surface = m.get("surface_proximity", {})
                        gap = surface.get("gap_m")
                        shown = "未知" if gap is None else f"{gap * 1000:.3f} mm"
                        threshold = surface.get("threshold_m", .005)
                        label = "落稳位置" if a.get("placement_policy") == "support_settled_position/4" else "位置"
                        text = f"{label} {err}；表面间隙 {shown} / {threshold * 1000:g} mm（几何）"
                    elif a.get("placement_policy") == "root_distance_only/2":
                        tolerance = a.get("rule", {}).get("position_tolerance_m", 0.10)
                        text = f"物体根位置3D误差 {err} / {tolerance * 100:g} cm"
                    else:
                        text = ("位置误差 " + err + "；"
                                + ("已松爪" if m.get("released", {}).get("passed") is True else "未确认松爪"))
                    draw.text(
                        (x, y + 31),
                        text,
                        font=small,
                        fill="white",
                    )
                elif a.get("kind") == "grasp" and a.get("success_basis") == "placement_confirmation":
                    draw.text(
                        (x, y + 31),
                        f"由 {a['confirmed_by_place_id']} 放置成功确认：抓取100分",
                        font=small,
                        fill="white",
                    )
                elif a.get("kind") == "navigation":
                    m = a.get("metrics", {})
                    rule = a.get("rule", {})
                    heading_required = rule.get("heading_required", True)
                    distance = m.get("distance_m")
                    yaw = m.get("yaw_error_rad" if heading_required else "diagnostic_yaw_error_rad")
                    text = "位置误差 —" if distance is None else f"位置误差 {distance * 100:.2f} cm"
                    if rule.get("position_tolerance_m") is not None:
                        text += f" / {rule['position_tolerance_m'] * 100:g} cm"
                    text += "；朝向误差 —" if yaw is None else f"；朝向误差 {math.degrees(yaw):.2f}°"
                    if not heading_required:
                        text += "（仅诊断）"
                    draw.text((x, y + 31), text, font=small, fill="white")
            if i == count - 1:
                score = final["total_score"]
                label = "未知" if score is None else f"{score:.2f}"
                status = (
                    "证据不足"
                    if final["success"] is None
                    else "仿真超时失败"
                    if final.get("time_limit_exceeded")
                    else "成功"
                    if final["success"]
                    else "未成功"
                )
                text = f"本条已结束 · 最终总分 {label} · {status}"
            else:
                value = point.get("provisional_score")
                label = "待定" if value is None else f"{value:.2f}"
                text = f"过程得分 {label}（非最终）；成功率在完整评完这一条后更新。"
            if i == count - 1 and batch:
                rate = batch.get("success_rate")
                rate_label = "未知" if rate is None else f"{rate * 100:.1f}%"
                text += f"  ·  批次 {batch['completed_count']}/{batch['planned_count']}  ·  总成功率 {rate_label}"
            draw.text((20, height - 101), text, font=font, fill="white")
            draw.text(
                (20, height - 49),
                (fruit_policy_caption(final)
                 if final.get("success_policy") == FRUIT_CURRENT_SUCCESS else
                 f"翻箱：源{len(final['actions'])}箱，最高{final.get('max_score', 100):.0f}分；"
                 "每箱90°稳定0.75秒得25分、180°得50分，容差±10°；贡献相加，"
                 + ("任一箱180°即成功，50分也可成功。" if final.get("success_policy") == ANY_FLIP_SUCCESS
                    else "按历史规则全部源箱体180°才成功。")
                 if final.get("score_aggregation") == "sum"
                 else "每个原子任务按 YAML 指标评分；本条总分为原子分的平均，全部达标才成功。" + time_limit_caption),
                font=small,
                fill="#adbed2",
            )
            writer.write(cv2.cvtColor(np.asarray(canvas), cv2.COLOR_RGB2BGR))
    finally:
        writer.release()
    subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-y",
            "-i",
            str(raw),
            "-c:v",
            "libx264",
            "-preset",
            "fast",
            "-crf",
            "20",
            "-pix_fmt",
            "yuv420p",
            "-movflags",
            "+faststart",
            str(output),
        ],
        check=True,
    )
    subprocess.run(
        ["ffmpeg", "-v", "error", "-i", str(output), "-f", "null", "-"], check=True, stdout=subprocess.DEVNULL
    )
    probe = json.loads(
        subprocess.check_output(
            [
                "ffprobe",
                "-v",
                "error",
                "-show_entries",
                "stream=nb_frames,duration,codec_name",
                "-of",
                "json",
                str(output),
            ]
        )
    )["streams"][0]
    if int(probe["nb_frames"]) != count or abs(float(probe["duration"]) - count / fps) > 1 / fps:
        raise ValueError("Encoded video frame or duration mismatch")
    raw.unlink()
    audit = dict(
        output=str(output),
        sha256=hashlib.sha256(output.read_bytes()).hexdigest(),
        frames=count,
        fps=fps,
        simulation_duration_s=result["sim_duration_s"],
        encoded_duration_s=float(probe["duration"]),
        first_tick=first,
        last_tick=last,
        capture_count={c: len(t) for c, t in ticks.items()},
        max_capture_gap_ticks=gaps,
        sampling=sampling,
        playback_speed=1.0,
        decoded_without_errors=True,
        scoring_report=str(scoring / "scoring-final.json"),
        total_score=final["total_score"],
        success=final["success"],
        contract=final["scoring_contract"],
    )
    atomic_json(output.with_suffix(".json"), audit)
    return audit


def combine(output, videos):
    output = Path(output)
    listing = output / "concat.txt"
    if not videos:
        raise ValueError("No episode videos")
    listing.write_text("".join("file '" + str(v.resolve()).replace("'", "'\\''") + "'\n" for v in videos))
    target = output / "all-episodes.mp4"
    formats = []
    for video in videos:
        info = json.loads(
            subprocess.check_output(
                [
                    "ffprobe",
                    "-v",
                    "error",
                    "-select_streams",
                    "v:0",
                    "-show_entries",
                    "stream=width,height,r_frame_rate",
                    "-of",
                    "json",
                    str(video),
                ]
            )
        )["streams"][0]
        formats.append((info["width"], info["height"], info["r_frame_rate"]))
    encoding = (
        ["-c", "copy"]
        if len(set(formats)) == 1
        else [
            "-vf",
            f"scale=1920:{max(f[1] for f in formats)}:force_original_aspect_ratio=decrease,"
            f"pad=1920:{max(f[1] for f in formats)}:(ow-iw)/2:(oh-ih)/2",
            "-c:v",
            "libx264",
            "-preset",
            "fast",
            "-pix_fmt",
            "yuv420p",
        ]
    )
    subprocess.run(
        [
            "ffmpeg",
            "-v",
            "error",
            "-y",
            "-f",
            "concat",
            "-safe",
            "0",
            "-i",
            str(listing),
            *encoding,
            "-movflags",
            "+faststart",
            str(target),
        ],
        check=True,
    )
    subprocess.run(
        ["ffmpeg", "-v", "error", "-i", str(target), "-f", "null", "-"], check=True, stdout=subprocess.DEVNULL
    )
    atomic_json(
        output / "video-delivery.json",
        dict(
            combined=str(target), sha256=sha256(target), episodes=[str(v) for v in videos], decoded_without_errors=True
        ),
    )
    return target
