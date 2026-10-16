"""Human-readable and image delivery from the same canonical summary."""

# Chinese UI captions intentionally use Chinese punctuation.
# ruff: noqa: RUF001

import math
from contextlib import suppress
from pathlib import Path

from .artifacts import atomic_bytes


def number(value):
    return "—" if value is None else f"{value:.2f}"


def percent(value):
    return "—" if value is None else f"{value * 100:.1f}%"


def export_report(output, summary, manifest):
    output = Path(output)
    lines = [
        "# Mission FSR轨迹假推理评测结果" if manifest.get("evaluation_mode") == "fsr_mock_inference"
        else "# Mission 模型评测结果",
        "",
        f"已结束 {summary['completed_count']}/{summary['planned_count']}；"
        f"平均分 {number(summary['mean_score'])}；成功率 {percent(summary['success_rate'])}。",
        f"成功 {summary['success_count']}；失败 {summary['failure_count']}；"
        f"仿真超时 {summary.get('time_limit_failure_count', 0)}；证据异常 {summary['invalid_count']}。",
        "",
        "任务数量及指标来自YAML。单条仿真最多300秒，达到上限仍未完成则失败。已完成原子任务锁存得分；"
        "控制器失败或仿真超时时保留已完成项，未完成项结算失败，无得分项计0。系统/证据故障不伪造为模型0分。",
        "",
        "| 原子任务 | 平均分 | 成功率 | 成功/已结算 | 未知/待评 |",
        "| --- | --- | --- | --- | --- |",
    ]
    for a in summary["atomic_tasks"].values():
        lines.append(
            f"| {a['label']} | {number(a['mean_score'])} | {percent(a['success_rate'])} | "
            f"{a['success_count']}/{a['valid_completed_count']} | {a['unknown_count']}/{a['pending_count']} |"
        )
    lines += ["", "| 序号 | 原子分数 | 总分 | 整条结论 |", "| --- | --- | --- | --- |"]
    for r in summary["episodes"]:
        conclusion = (
            "未知"
            if r["success"] is None
            else "超时失败（300秒仿真）"
            if r.get("time_limit_exceeded")
            else "成功"
            if r["success"]
            else "执行失败"
            if r.get("controller_failure")
            else "未成功"
        )
        scores = " / ".join(number(a["score"]) for a in r["actions"].values())
        lines.append(f"| {r['episode_id']} | {scores} | {number(r['total_score'])} | {conclusion} |")
    groups = summary.get("reference_comparison", {}).get("groups", {})
    if groups:
        lines += ["", "| 数据组 | 已结算/计划 | 平均分 | 成功率 | 与参考标签吻合率 |",
                  "| --- | --- | --- | --- | --- |"]
        for name, item in groups.items():
            lines.append(f"| {name} | {item['completed_count']}/{item['planned_count']} | "
                         f"{number(item['mean_score'])} | {percent(item['success_rate'])} | "
                         f"{percent(item['reference_agreement'])} |")
        lines += ["", "参考标签仅用于结果对照，不参与评分和成功判定。"]
    lines += [
        "",
        "- [总统计](summary.json)",
        "- [每条每个原子任务](atomic-results.csv)",
        "- [每个原子任务统计](atomic-summary.csv)",
        "- [每条总分](episodes.csv)",
        "- [完整页面结果图片](dashboard.png)",
        "- [离线结果页面](dashboard.html)",
        "- [汇总图片](summary.png)",
    ]
    if (output / "video-delivery.json").exists():
        lines += ["- [整批视频](all-episodes.mp4)"]
    atomic_bytes(output / "report.md", ("\n".join(lines) + "\n").encode())
    with suppress(ImportError):
        export_image(output, summary, manifest)


def export_image(output, summary, manifest):
    from PIL import Image, ImageDraw, ImageFont, ImageOps

    candidates = [
        "/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
    ]
    fontpath = next((p for p in candidates if Path(p).exists()), None)
    font = ImageFont.truetype(fontpath, 24) if fontpath else ImageFont.load_default()
    small = ImageFont.truetype(fontpath, 19) if fontpath else font
    cams = manifest.get("cameras", {})
    camera_rows = math.ceil(len(cams) / 3)
    height = 210 + 300 * camera_rows + 55 * len(summary["atomic_tasks"]) + 38 * len(summary["episodes"])
    image = Image.new("RGB", (1400, height), "#101826")
    draw = ImageDraw.Draw(image)
    draw.text((24, 18), "Mission 模型在线评测 · 原子任务", font=font, fill="white")
    draw.text(
        (24, 68),
        f"{summary['completed_count']} / {summary['planned_count']}   平均分 {number(summary['mean_score'])}   "
        f"成功率 {percent(summary['success_rate'])}   "
        f"{summary['success_count']} 成功 / {summary['failure_count']} 失败",
        font=font,
        fill="#a8d8ff",
    )
    rows = summary["episodes"]
    last = rows[-1] if rows else None
    if last and cams:
        folder = Path(last["scoring_directory"])
        for j, name in enumerate(cams):
            frames = sorted((folder / "rgb" / name).glob("*.jpg"))
            if frames:
                with Image.open(frames[-1]) as frame:
                    image.paste(
                        ImageOps.pad(frame.convert("RGB"), (440, 250)), (24 + (j % 3) * 456, 130 + (j // 3) * 300)
                    )
            draw.text((24 + (j % 3) * 456, 395 + (j // 3) * 300), name, font=small, fill="white")
    y = 140 + 300 * camera_rows
    for a in summary["atomic_tasks"].values():
        draw.text(
            (24, y),
            f"{a['label']}   平均分 {number(a['mean_score'])}   成功率 {percent(a['success_rate'])}   "
            f"{a['success_count']}/{a['valid_completed_count']}",
            font=font,
            fill="#83d9b5",
        )
        y += 55
    for r in rows:
        text = (
            f"{r['episode_id']:02d}   "
            + " / ".join(number(a["score"]) for a in r["actions"].values())
            + f"   总分 {number(r['total_score'])}   "
            + (
                "未知"
                if r["success"] is None
                else "超时失败"
                if r.get("time_limit_exceeded")
                else "成功"
                if r["success"]
                else "失败"
            )
        )
        draw.text((24, y), text, font=small, fill="white")
        y += 38
    import io

    stream = io.BytesIO()
    image.save(stream, format="PNG")
    atomic_bytes(Path(output) / "summary.png", stream.getvalue())
