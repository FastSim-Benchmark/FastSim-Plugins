"""Human-readable and image delivery from the same canonical summary."""

# Chinese UI captions intentionally use Chinese punctuation.
# ruff: noqa: RUF001

import math
from contextlib import suppress
from pathlib import Path

from .artifacts import atomic_bytes
from .completion_policy import ANY_FLIP_SUCCESS, FRUIT_CURRENT_SUCCESS


def number(value, decimals=2):
    return "—" if value is None else f"{value:.{decimals}f}"


def contribution(value, atom):
    return number(value, 1 if atom.get("kind") == "containment" else 2)


def percent(value):
    return "—" if value is None else f"{value * 100:.1f}%"


def export_report(output, summary, manifest):
    output = Path(output)
    fruit = set(summary.get("success_policy_by_sample", {}).values()) == {FRUIT_CURRENT_SUCCESS}
    fruit_counts = set(summary.get("fruit_count_by_sample", {}).values())
    if not fruit_counts and fruit:
        fruit_counts = {len(spec["atoms"]) for spec in manifest.get("specs", {}).values()}
    fruit_count = next(iter(fruit_counts)) if len(fruit_counts) == 1 else None
    fruit_rule = (f"水果专用规则：{fruit_count}个源水果当前全部在盘内才成功，每个{100/fruit_count:.1f}分，总分100。"
                  if fruit_count else "水果专用规则：源YAML的全部水果当前在盘内才成功，每个100/N分，总分100。")
    stack_support = any(a.get("rule", {}).get("support_policy") == "plate_connected_collision_surfaces/1"
                        for spec in manifest.get("specs", {}).values() for a in spec.get("atoms", ()))
    lines = [
        "# Mission FSR轨迹假推理评测结果" if manifest.get("evaluation_mode") == "fsr_mock_inference"
        else "# Mission 模型评测结果",
        "",
        f"已结束 {summary['completed_count']}/{summary['planned_count']}；"
        f"平均分 {number(summary['mean_score'])}；成功率 {percent(summary['success_rate'])}。",
        f"成功 {summary['success_count']}；失败 {summary['failure_count']}；"
        f"仿真超时 {summary.get('time_limit_failure_count', 0)}；证据异常 {summary['invalid_count']}。",
        "",
        "任务数量及指标来自YAML。单条仿真最多300秒，达到上限仍未完成则失败。"
        + ("水果按最后有效物理状态计分，掉出盘子撤销该项得分；控制器失败保留当前仍在盘内的有效得分。"
           if fruit else "已完成原子任务锁存得分；控制器失败或超时时保留已完成项，其余结算失败，无分计0。")
        + "系统/证据故障不伪造为模型0分。",
        (fruit_rule
         + "基于实时盘坐标及源真实碰撞几何：整个水果投影在内缘内且保留2毫米裕量，"
         + ("直接盘面支撑进入为-5至+10毫米、保持为-10至+12毫米；"
            "允许当前碰撞表面相接且向上连通盘子的水果叠放，果间间隙-10至+3毫米。"
            "支撑路径与接触位置写入原子metrics；属于几何证据，不代表测得接触力。"
            if stack_support else "对实际盘面支撑间隙为-5至+10毫米，")
         + "连续满足0.75秒。掉出立即撤分，不锁存历史到达；"
         "全部源水果同时达标即正常提前结束。单项显示四舍五入不参与总分计算，全部达标精确100分。"
         "源USD、碰撞近似方式和几何SHA记录在每条admission/evaluation-spec.yaml。"
         if fruit else
         "翻箱专用规则：每箱相对本次仿真初始姿态翻转90°±10°稳定0.75秒得25分，180°±10°稳定0.75秒得50分；"
         "源YAML中实际箱体贡献相加：单箱最高50分、双箱最高100分；"
         + ("任意一箱180°达标即整条成功并提前结束，因此50分也可成功。"
            if set(summary.get("success_policy_by_sample", {}).values()) == {ANY_FLIP_SUCCESS}
            else "依该批次源配置，历史规则要求全部源箱体180°达标才成功。")
         + "纯平面转向不计翻转，角度不按行程累加。"
         if fruit or set(summary.get("score_aggregation_by_sample", {}).values()) == {"sum"}
         else "单条按源YAML声明的原子任务评分；通用任务总分为全部原子分数平均。"),
        "",
        "| 原子任务 | 平均分 | 成功率 | 成功/已结算 | 未知/待评 |",
        "| --- | --- | --- | --- | --- |",
    ]
    for a in summary["atomic_tasks"].values():
        lines.append(
            f"| {a['label']} | {contribution(a['mean_score'], a)} / {contribution(a.get('max_score', 100), a)} | "
            f"{percent(a['success_rate'])} | "
            f"{a['success_count']}/{a['valid_completed_count']} | {a['unknown_count']}/{a['pending_count']} |"
        )
    lines += ["", "| 序号 | 源原子数 | 原子分数 | 总分 / 上限 | 整条结论 |", "| --- | --- | --- | --- | --- |"]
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
        separator = " + " if r.get("score_aggregation") == "sum" else " / "
        scores = separator.join(contribution(a["score"], a) for a in r["actions"].values())
        lines.append(f"| {r['episode_id']} | {r['atomic_task_count']} | {scores} | "
                     f"{number(r['total_score'])} / {number(r.get('max_score', 100))} | {conclusion} |")
    position_rows = [(row, action) for row in summary["episodes"] for action in row["actions"].values()
                     if action.get("kind") == "place" and action.get("placement_policy") == "position_only/2"]
    if position_rows:
        lines += ["", "## 仅位置放置实测指标", "",
                  "| 样本 | 放置任务 | 物体根位置三维误差 | 分数 |",
                  "| --- | --- | --- | --- |"]
        for row, action in position_rows:
            position = action.get("metrics", {}).get("position", {}).get("value")
            lines.append(f"| {row['episode_id']} | {action['label']} | "
                         f"{number(None if position is None else position * 100)} cm | {number(action['score'])} |")
    surface_rows = [(row, action) for row in summary["episodes"] for action in row["actions"].values()
                    if action.get("kind") == "place" and action.get("placement_policy") != "position_only/2" and (
                        action.get("placement_policy") == "root_distance_and_surface_gap/3"
                        or "surface_proximity" in action.get("metrics", {}))]
    if surface_rows:
        lines += ["", "## 放置表面与位置实测指标", "",
                  "| 样本 | 放置任务 | 承接对象 | 目标位置误差 | 表面间隙 / 阈值 | 几何判定 |",
                  "| --- | --- | --- | --- | --- | --- |"]
        for row, action in surface_rows:
            metrics = action.get("metrics", {})
            surface = metrics.get("surface_proximity", {})
            position, gap = metrics.get("position", {}).get("value"), surface.get("gap_m")
            threshold = surface.get("threshold_m", .005)
            error = "未知" if surface.get("validity") != "valid" else (
                "已贴近" if surface.get("passed") else "未贴近")
            if surface.get("reason"):
                error += "：" + str(surface["reason"]).replace("|", "\\|").replace("\n", " ")
            lines.append(f"| {row['episode_id']} | {action['label']} | {surface.get('support_entity_id') or '未知'} | "
                         f"{number(None if position is None else position * 100)} cm | "
                         f"{number(None if gap is None else gap * 1000, 3)} mm / "
                         f"{number(threshold * 1000, 3)} mm | {error} |")
    if any(atom.get("kind") == "coffee" for spec in manifest.get("specs", {}).values() for atom in spec["atoms"]):
        lines += ["", "接咖啡：真实按钮关节沿配置方向位移达到阈值即成功、100分，不要求回弹。"
                  "过程自然结束另须观测到杯内液体实际增长、当前非零，随后连续1秒不再增长。"
                  "杯内量以源杯碰撞内腔中的实测粒子数表示，不冒充毫升。"
                  "按钮评分和流体结束条件独立，证据及配置保存在scoring-final.json与原生Record。"]
    goals = [
        (sample_id, atom) for sample_id, spec in manifest.get("specs", {}).items()
        for atom in spec["atoms"] if atom.get("goal_provenance")
    ]
    if goals:
        if any(atom.get("placement_policy") == "position_only/2" for _, atom in goals):
            lines += ["", "显式配置 position_only/2 的放置仅按物体根位置到目标的三维距离评分："
                      "≤5cm/≤8cm/≤10cm分别为100/80/60分，超过10cm为0分。"
                      "不读取承接面几何，不要求表面间隙、姿态、松爪或稳定时长；"
                      "该位置判定不会反向补判抓取。其他放置仍保留其原有承接面判据。"]
        if any(atom.get("placement_policy") == "root_distance_and_surface_gap/3" for _, atom in goals):
            lines += ["", "通用放置先判断物体碰撞表面到指定目标承接面的几何间隙≤5mm，"
                      "再按物体根位置三维误差≤5cm/≤8cm/≤10cm给100/80/60分；不额外要求姿态、松爪或稳定时长。"
                      "承接面由源目标对象/明确评测绑定及目标位置确定并固定，不随实际物体切换到最近表面。"
                      "未贴近承接面不得提前锁分或确认对应抓取；承接对象、碰撞几何或同刻证据缺失时显示未知。"
                      "这是几何贴近判断，不是物理接触力测量。"]
        if any(atom.get("placement_policy") == "root_distance_only/2" for _, atom in goals):
            lines += ["", "通用放置只判物体根位置到目标的三维距离≤10cm；不检查朝向、松爪或稳定时长。"
                      "≤5cm/≤8cm/≤10cm分别为100/80/60分，超过10cm为0分。"
                      "对应放置成功时，同源匹配的抓取补记成功、100分，并保留独立抓取诊断。"
                      "翻箱和水果入盘按各自专用物理规则评测。"]
        if any(atom.get("placement_policy") == "support_settled_position/4" for _, atom in goals):
            lines += ["", "推导释放目标使用 support_settled_position/4：固定源目标下方的指定承接面，"
                      "以水平根位置误差与该承接面间隙的欧氏组合距离按5/8/10cm给100/80/60分。"
                      "不把专家释放时的悬空高度当作落稳根位置；仍要求表面间隙≤5mm、实测松爪后稳定0.75秒，姿态不参与。"
                      "原始释放目标三维距离和新的距离分量均保留在settled_goal_evidence中。"]
        if any(atom.get("position_only") is True and atom.get("placement_policy") not in {
                   "root_distance_only/2", "root_distance_and_surface_gap/3", "support_settled_position/4", "position_only/2"}
               for _, atom in goals):
            lines += ["", "历史冻结规则：放置按位置误差评分，不检查物体姿态，仍需实测稳定松爪。"]
        lines += ["", "放置目标优先采用源 YAML 显式物体目标；缺少时按源机器人运动学和固定抓取关系推导。"
                  "推导采用刚性抓取假设，不把模型实际执行结果反写为目标。"
                  "完整来源节点、Motion 索引和模型 SHA 保存在每条 admission/evaluation-spec.yaml 中。",
                  "", "| 样本 | 放置任务 | 目标来源 |", "| --- | --- | --- |"]
        for sample_id, atom in goals:
            source = "运动学推导（derived）" if atom["goal_provenance"]["derived"] else "源YAML显式物体目标"
            lines.append(f"| {sample_id} | {atom['label']} | {source} |")
    confirmations = [
        (row, action) for row in summary["episodes"] for action in row["actions"].values()
        if action.get("success_basis") == "placement_confirmation"
    ]
    if confirmations:
        lines += ["", "抓取补判依据：下列抓取由同源、同物体的对应放置成功确认，计成功及100分；"
                  "不代表独立抓取稳定性指标通过。完整配对与原独立诊断见逐原子CSV及scoring-final.json。",
                  "", "| 样本 | 抓取 | 确认放置 | 得分 |", "| --- | --- | --- | --- |"]
        for row, action in confirmations:
            lines.append(f"| {row['sample_id']} | {action['label']} | "
                         f"{action['confirmed_by_place_id']} | {number(action['score'])} |")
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
            f"{a['label']}   平均分 {contribution(a['mean_score'], a)}   成功率 {percent(a['success_rate'])}   "
            f"{a['success_count']}/{a['valid_completed_count']}",
            font=font,
            fill="#83d9b5",
        )
        y += 55
    for r in rows:
        text = (
            f"{r['episode_id']:02d}   "
            + " / ".join(contribution(a["score"], a) for a in r["actions"].values())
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
