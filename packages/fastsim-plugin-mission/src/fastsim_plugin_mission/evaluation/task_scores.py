# ruff: noqa: RUF001  # Chinese report text intentionally uses Chinese punctuation.
"""Small, state-derived 1e task scores attached to Mission stage observations.

The scorer consumes the same snapshot and completion events as StageTracker. A
recorded trajectory can validate the rules, but does not supply event times or
scores. Missing physical evidence stays unknown rather than becoming zero.
"""

from __future__ import annotations

import math

from .config import _fields, _mapping, _number
from .state_observations import StateObservations

TASKS = ("pick", "navigation", "placement", "button")
TASK_LABELS = {"pick": "拿杯", "navigation": "携杯导航", "placement": "放置", "button": "按按钮及回弹"}


def _tiers(value, tiers, *, descending):
    if value is None:
        return None
    for threshold, score in tiers:
        if (value >= threshold) if descending else (value <= threshold):
            return score
    return 0


def _validate_tiers(value, path, *, descending):
    if not isinstance(value, list) or not value:
        raise ValueError(f"{path}: expected nonempty threshold/score list")
    tiers = []
    for row in value:
        if not isinstance(row, list) or len(row) != 2:
            raise ValueError(f"{path}: each tier is [threshold_m, score]")
        threshold = _number(row[0], path, nonnegative=True)
        score = _number(row[1], path, nonnegative=True)
        if int(score) != score or score > 100:
            raise ValueError(f"{path}: scores must be integer 0..100")
        tiers.append((threshold, int(score)))
    thresholds = [x for x, _ in tiers]
    scores = [x for _, x in tiers]
    if len(set(thresholds)) != len(thresholds) or thresholds != sorted(thresholds, reverse=descending):
        raise ValueError(f"{path}: thresholds must be strictly ordered")
    if scores != sorted(scores, reverse=True):
        raise ValueError(f"{path}: scores must descend")
    return tuple(tiers)


class TaskScoreTracker:
    def __init__(self, stage_tracker, document):
        cfg = _mapping(document, "task_scoring")
        _fields(cfg, {"pick", "navigation", "placement", "button"}, set(), "task_scoring")
        self.stages = stage_tracker
        pick = _mapping(cfg["pick"], "task_scoring.pick")
        place = _mapping(cfg["placement"], "task_scoring.placement")
        _fields(pick, {"height_tiers_m", "end_horizontal_m"}, set(), "task_scoring.pick")
        _fields(place, {"target_local_m", "distance_tiers_m"}, set(), "task_scoring.placement")
        if cfg["navigation"] != {"boundary": "carry_to_machine"}:
            raise ValueError("navigation score requires the carry_to_machine boundary")
        if cfg["button"] != {"start_boundary": "approach_button", "end_boundary": "press_button"}:
            raise ValueError("button score requires displacement start and rebound end boundaries")
        for key in ("pick_mug", "carry_to_machine", "place_on_tray", "approach_button", "press_button"):
            if key not in stage_tracker.state:
                raise ValueError(f"task scoring requires stage {key}")
        self.pick_tiers = _validate_tiers(pick["height_tiers_m"], "pick.height_tiers_m", descending=True)
        self.place_tiers = _validate_tiers(place["distance_tiers_m"], "placement.distance_tiers_m", descending=False)
        self.end_horizontal_m = _number(pick["end_horizontal_m"], "pick.end_horizontal_m", nonnegative=True)
        target = place["target_local_m"]
        if not isinstance(target, list) or len(target) != 3:
            raise ValueError("placement.target_local_m must have three coordinates")
        self.place_target = tuple(_number(v, "placement.target_local_m") for v in target)
        self.scores: dict[str, int | None] = {}
        self.finalized: set[str] = set()
        self.events: list[dict] = []
        self.pick_origin_xy = None
        self.pick_peak_m = None
        self.placement_distance_m = None
        self.last_stamp = None
        self.last_observations = {}

    @property
    def current_average(self):
        scored = [v for v in self.scores.values() if v is not None]
        return sum(scored) / len(scored) if scored else None

    def _emit(self, task, score, stamp, evidence, *, final):
        changed = task not in self.scores or self.scores[task] != score or (final and task not in self.finalized)
        self.scores[task] = score
        if final:
            self.finalized.add(task)
        if not changed:
            return None
        event = {
            "task": task,
            "score": score,
            "final": final,
            "sim_tick": stamp.sim_tick,
            "sim_time_s": stamp.sim_time_s,
            "evidence": evidence,
            "scores": {key: self.scores.get(key) for key in TASKS},
            "finalized": sorted(self.finalized),
            "current_average": self.current_average,
            "scored_count": sum(key in self.scores and self.scores[key] is not None for key in TASKS),
        }
        self.events.append(event)
        return event

    def update(self, snapshot, stage_events):
        stamp = snapshot.evidence
        self.last_stamp = stamp
        obs = self.stages.observations.details
        self.last_observations = obs
        emitted = []
        mug = StateObservations.pose(snapshot, "objects.mug")
        if mug is not None and self.pick_origin_xy is None:
            self.pick_origin_xy = mug.xyz_m[:2]
        moved = (
            mug is not None
            and self.pick_origin_xy is not None
            and math.dist(mug.xyz_m[:2], self.pick_origin_xy) >= self.end_horizontal_m
        )
        lift = obs.get("mug_lifted", {}).get("value")
        if "pick" not in self.finalized and lift is not None and not moved:
            self.pick_peak_m = max(self.pick_peak_m or 0.0, lift)
        if self.stages.state["pick_mug"] == "completed" and "pick" not in self.finalized:
            score = _tiers(self.pick_peak_m, self.pick_tiers, descending=True)
            event = self._emit("pick", score, stamp, {"max_lift_m": self.pick_peak_m}, final=bool(moved))
            if event is not None:
                emitted.append(event)
        ends = {e["stage"] for e in stage_events if e["event"] == "completed"}
        if "carry_to_machine" in ends:
            event = self._emit("navigation", 100, stamp, {"entered_machine_region": True}, final=True)
            if event is not None:
                emitted.append(event)
            if "pick" in self.scores and "pick" not in self.finalized:
                event = self._emit("pick", self.scores["pick"], stamp, {"max_lift_m": self.pick_peak_m}, final=True)
                if event is not None:
                    emitted.append(event)
        local = obs.get("mug_at_machine", {}).get("value")
        if local is not None:
            self.placement_distance_m = math.dist(local, self.place_target)
        if "place_on_tray" in ends:
            score = _tiers(self.placement_distance_m, self.place_tiers, descending=False)
            event = self._emit(
                "placement",
                score,
                stamp,
                {
                    "distance_m": self.placement_distance_m,
                    "target_local_m": list(self.place_target),
                    "released_on_tray": True,
                },
                final=True,
            )
            if event is not None:
                emitted.append(event)
        if "approach_button" in ends:
            displacement = obs.get("button_started", {}).get("value")
            event = self._emit(
                "button", 100, stamp, {"button_displacement_m": displacement, "button_rebound_m": 0.0}, final=False
            )
            if event is not None:
                emitted.append(event)
        if "press_button" in ends:
            displacement = obs.get("button_started", {}).get("value")
            rebound = obs.get("button_rebounding", {}).get("value")
            start_seen = self.stages.state["approach_button"] == "completed"
            score = 100 if start_seen and displacement is not None and displacement > 0 else None
            event = self._emit(
                "button", score, stamp, {"button_displacement_m": displacement, "button_rebound_m": rebound}, final=True
            )
            if event is not None:
                emitted.append(event)
        return emitted

    def finish(self):
        if self.last_stamp is None:
            return []
        emitted = []
        terminal_position_known = self.last_observations.get("mug_at_machine", {}).get("value") is not None
        defaults = {
            "pick": (_tiers(self.pick_peak_m, self.pick_tiers, descending=True), {"max_lift_m": self.pick_peak_m}),
            "navigation": (
                0 if self.last_observations.get("mug_at_machine", {}).get("value") is not None else None,
                {"entered_machine_region": False},
            ),
            "placement": (
                _tiers(
                    self.placement_distance_m if terminal_position_known else None, self.place_tiers, descending=False
                ),
                {
                    "distance_m": self.placement_distance_m if terminal_position_known else None,
                    "target_local_m": list(self.place_target),
                    "released_on_tray": self.stages.state["place_on_tray"] == "completed",
                },
            ),
            "button": (
                self.scores.get("button")
                if "button" in self.scores
                else (0 if self.last_observations.get("button_started", {}).get("value") is not None else None),
                {
                    "button_displacement_m": self.last_observations.get("button_started", {}).get("value"),
                    "button_rebound_m": self.last_observations.get("button_rebounding", {}).get("value"),
                },
            ),
        }
        for task in TASKS:
            if task in self.finalized:
                continue
            score, evidence = defaults[task]
            event = self._emit(task, score, self.last_stamp, evidence, final=True)
            if event is not None:
                emitted.append(event)
        return emitted

    def report(self):
        final = len(self.finalized) == len(TASKS)
        known = len(self.scores) == len(TASKS) and all(self.scores.get(key) is not None for key in TASKS)
        return {
            "scores": {key: self.scores.get(key) for key in TASKS},
            "total_score": sum(self.scores.values()) / len(TASKS) if final and known else None,
            "method": "unweighted_arithmetic_mean",
            "complete": final,
            "evidence_complete": known,
            "events": list(self.events),
        }


def render_score_report(report, *, source, config, mission_status, outcome=None):
    scores = report["scores"]
    total = report["total_score"]
    if outcome is not None and outcome["status"] != "success":
        total = None
    lines = [
        "# 1e 长程任务评测结果",
        "",
        f"- 轨迹：`{source}`",
        f"- Mission 状态：`{mission_status}`",
        f"- 规则：`{config}`",
    ]
    if outcome is not None:
        labels = {"success": "成功", "failed": "失败", "incomplete": "未完成"}
        status = outcome["status"]
        lines.append(f"- 评测结论：**{labels[status]}** (`{status}`)")
        failure = outcome.get("failure")
        if failure is not None:
            reason = " ".join(str(failure["message"]).split())
            lines.append(
                f"- 原因：`{failure['code']}`（来源：`{failure['source']}`）— {reason}"
            )
            missing = failure.get("metadata", {}).get("missing_stages", [])
            if missing:
                lines.append(f"- 未完成阶段：{', '.join(missing)}")
            model_log = failure.get("metadata", {}).get("model_service_log")
            if model_log:
                lines.append(f"- 模型服务诊断日志：`{model_log}`")
        if status != "success":
            lines.append("- 下方分数是已观测到的物理表现，不能视为任务成功。")
    lines += [
        "- 总分：四个分任务等权算术平均；缺失证据显示未知。",
        "",
        "| 分任务 | 分数 | 依据 |",
        "|---|---:|---|",
    ]
    # Failure reports can retain physical score updates before a task is final.
    # Use the latest surviving observation, not only final events.
    last = {e["task"]: e for e in report["events"] if e.get("task") in TASKS}
    for task in TASKS:
        score = scores.get(task)
        evidence = last.get(task, {}).get("evidence", {})
        if task not in last:
            detail = "评分事件缺失，无法核对依据" if score is not None else "尚无该分任务的物理状态证据"
        elif task == "pick":
            lift = evidence.get("max_lift_m")
            detail = f"最大上移 {lift * 100:.2f} cm" if lift is not None else "抬升证据缺失"
        elif task == "navigation":
            entered = evidence.get("entered_machine_region")
            detail = (
                "杯子进入咖啡机操作区域"
                if score == 100 and entered is True
                else "杯子未进入咖啡机操作区域"
                if score == 0 and entered is False
                else "咖啡机区域证据缺失"
            )
        elif task == "placement":
            distance = evidence.get("distance_m")
            detail = (
                f"杯子到托盘目标距离 {distance * 100:.2f} cm；"
                f"托盘放置状态 {'完成' if evidence.get('released_on_tray') else '未完成'}"
                if distance is not None
                else "杯子或咖啡机位置证据缺失"
            )
        else:
            detail = (
                "按钮出现有效位移；回弹用于确定区间终点"
                if score == 100
                else "未检测到有效按钮位移"
                if score == 0
                else "按钮位移证据缺失"
            )
        lines.append(f"| {TASK_LABELS[task]} | {score if score is not None else '未知'} | {detail} |")
    lines += [
        "",
        f"**总分：{f'{total:.1f}' if total is not None else '未结算'} / 100**",
        "",
        "## 规则",
        "",
        "- 拿杯：最大上移 ≥3 cm 得 100；≥2 cm 得 80；≥1 cm 得 60；其余得 0。杯子开始明显水平移动时固定该分。",
        "- 导航：杯子进入咖啡机操作区域得 100，否则得 0。",
        "- 放置：杯子到托盘目标点距离 ≤2/4/6/8/10 cm，依次得 100/80/60/40/20；更远得 0。另展示是否检测到托盘内释放。",
        "- 按钮：按钮出现有效位移得 100，否则得 0；回弹决定这一任务区间何时结束，两者合为一项。",
        "",
        "## 逐项结算",
        "",
        "| 仿真时间 (s) | 分任务 | 得分 | 状态 | 当前已评分均分 |",
        "|---:|---|---:|---|---:|",
    ]
    for e in report["events"]:
        score = "未知" if e["score"] is None else str(e["score"])
        avg = "未知" if e["current_average"] is None else f"{e['current_average']:.1f}"
        status = "确定" if e["final"] else "随状态更新"
        lines.append(f"| {e['sim_time_s']:.3f} | {TASK_LABELS[e['task']]} | {score} | {status} | {avg} |")
    lines += ["", "分数仅由物体与关节状态计算；视频只用于核对规则效果，视频时间不参与判定。", ""]
    return "\n".join(lines)
