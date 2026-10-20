"""Atomic task scoring over public, immutable physical evidence."""

from copy import deepcopy
from dataclasses import asdict

from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.engine import evaluate_all
from fastsim_plugin_mission.evaluation.grasp_motion import GraspMotionConfig, GraspMotionDetector
from fastsim_plugin_mission.evaluation.stages import StageTracker

from .time_budget import MAX_SIM_DURATION_S, evaluation_deadline_s


class AtomicEvaluator:
    def __init__(self, spec, catalog):
        self.spec = spec
        self.previous = None
        self.first_time = None
        self.count = 0
        self.max_gap = 0.0
        self.events = []
        self.states = {}
        self.gripper_attempts = {}
        if not spec["atoms"]:
            raise ValueError("No declared atomic tasks")
        if (
            spec.get("aggregation", {}).get("atomic_completion", "latch_first_verified_completion")
            != "latch_first_verified_completion"
        ):
            raise ValueError("Unsupported atomic completion policy")
        if (
            spec.get("aggregation", {}).get(
                "controller_failure", "preserve_completed_atoms_and_settle_unfinished_atoms_as_failed"
            )
            != "preserve_completed_atoms_and_settle_unfinished_atoms_as_failed"
        ):
            raise ValueError("Unsupported controller failure policy")
        for atom in spec["atoms"]:
            key = atom["id"]
            state = dict(atom=atom, errors=set(), values={}, status="pending", completion=None)
            if key in self.states:
                raise ValueError("Duplicate atomic id")
            self.states[key] = state
            if atom["kind"] == "navigation":
                from .navigation import NavigationDetector

                state["navigation"] = NavigationDetector(atom, catalog)
                continue
            attempt = atom.get("gripper_attempt")
            if attempt:
                identity = (atom["robot_entity_id"], attempt["joint"])
                matches = [
                    j
                    for art in catalog.articulations
                    if art.entity_id == identity[0]
                    for j in art.joints
                    if j.authored_name == identity[1] and j.position_unit == "m"
                ]
                if len(matches) != 1:
                    raise ValueError("Gripper attempt joint unavailable: " + key)
                watch = self.gripper_attempts.setdefault(
                    identity,
                    dict(
                        joint_id=matches[0].joint_id,
                        open_position_m=attempt["open_position_m"],
                        tolerance_m=attempt["tolerance_m"],
                        ordinal=0,
                        closed=False,
                        available=False,
                    ),
                )
                if (watch["open_position_m"], watch["tolerance_m"]) != (
                    attempt["open_position_m"],
                    attempt["tolerance_m"],
                ):
                    raise ValueError("Inconsistent gripper attempt opening rules")
                state["attempt_identity"] = identity
            if atom["kind"] == "button":
                joints = [
                    j
                    for art in catalog.articulations
                    if art.entity_id == atom["entity_id"]
                    for j in art.joints
                    if atom["joint_id"] in (j.joint_id, j.authored_name)
                ]
                if len(joints) != 1 or joints[0].position_unit != "m" or joints[0].joint_type != "prismatic":
                    raise ValueError("Button requires a unique physical prismatic joint: " + key)
                state.update(
                    button_joint=joints[0].joint_id,
                    button_baseline=None,
                    button_peak=0.0,
                    button_reading={"passed": False},
                )
                continue
            if atom["kind"] == "grasp":
                links = [
                    link
                    for link in catalog.links
                    if link.entity_id == atom["robot_entity_id"] and link.authored_name == atom["gripper_owner_link"]
                ]
                if len(links) != 1:
                    raise ValueError("Physical gripper link unavailable: " + key)
                state["detector"] = GraspMotionDetector(
                    GraspMotionConfig(
                        atom["object_entity_id"], atom["robot_entity_id"], links[0].link_id, **atom["grasp_rule"]
                    )
                )
                continue
            if atom["kind"] == "place":
                if atom.get("goal_reference_entity_id"):
                    links = [
                        link
                        for link in catalog.links
                        if link.entity_id == atom["goal_reference_entity_id"]
                        and link.authored_name == atom.get("goal_reference_link")
                    ]
                    if atom.get("goal_reference_link") and len(links) != 1:
                        raise ValueError("Placement reference link unavailable: " + key)
                    state["goal_reference_link_id"] = links[0].link_id if links else None
                joints = [
                    j
                    for art in catalog.articulations
                    if art.entity_id == atom["robot_entity_id"]
                    for j in art.joints
                    if j.authored_name == atom["release_joint"]
                ]
                if len(joints) != 1 or joints[0].position_unit != "m":
                    raise ValueError("Physical release joint unavailable: " + key)
                metrics = dict(
                    position=dict(
                        kind="position_error",
                        entity_id=atom["object_entity_id"],
                        target=atom["goal_xyz_m"],
                        tolerance=atom["position_tolerance_m"],
                    ),
                    orientation=dict(
                        kind="orientation_error",
                        entity_id=atom["object_entity_id"],
                        target=atom["goal_quat_xyzw"],
                        tolerance=atom["angle_tolerance_rad"],
                    ),
                    released=dict(
                        kind="joint_error",
                        entity_id=atom["robot_entity_id"],
                        joint_id=joints[0].joint_id,
                        unit="m",
                        target=atom["release_position_m"],
                        tolerance=atom["release_tolerance_m"],
                    ),
                )
                metrics["place_region"] = dict(
                    metrics["position"], tolerance=max(atom["position_tolerance_m"], atom["place_tiers_m"][-1][0])
                )
                finish = ["place_region", "orientation", "released"]
                hold = atom["stable_release_hold_s"]
                transition = True
            elif atom["kind"] == "metrics":
                metrics = {k: dict(v) for k, v in atom["metrics"].items()}
                for metric in metrics.values():
                    if metric["kind"] == "joint_error":
                        matches = [
                            j
                            for art in catalog.articulations
                            if art.entity_id == metric["entity_id"]
                            for j in art.joints
                            if metric["joint_id"] in (j.joint_id, j.authored_name)
                        ]
                        if len(matches) != 1:
                            raise ValueError("Metric joint binding unavailable: " + key)
                        metric["joint_id"] = matches[0].joint_id
                    if "link_id" in metric:
                        matches = [
                            link
                            for link in catalog.links
                            if link.entity_id == metric["entity_id"]
                            and metric["link_id"] in (link.link_id, link.authored_name)
                        ]
                        if len(matches) != 1:
                            raise ValueError("Metric link binding unavailable: " + key)
                        metric["link_id"] = matches[0].link_id
                finish = list(metrics)
                hold = atom.get("hold_s", 0.0)
                transition = atom.get("transition", False)
            else:
                raise ValueError("Unsupported atomic type " + str(atom["kind"]))
            state["program"] = EvaluationProgram.from_document(dict(schema="mission-evaluation/2", metrics=metrics))
            state["tracker"] = StageTracker(
                state["program"],
                dict(stages={"atom": dict(finish=finish, hold_s=hold, transition=transition)}),
                links=catalog.links,
            )

    def update(self, snapshot):
        now = snapshot.evidence.sim_time_s
        if self.previous is not None and (snapshot.evidence.run_id, snapshot.evidence.generation) != (
            self.previous.evidence.run_id,
            self.previous.evidence.generation,
        ):
            raise ValueError("Run/generation changed; create a new evaluator")
        if self.previous is not None:
            gap = now - self.previous.evidence.sim_time_s
            if gap < 0:
                raise ValueError("Evaluation clock regressed")
            self.max_gap = max(self.max_gap, gap)
        else:
            self.first_time = now
        self.previous = snapshot
        self.count += 1
        # A lifecycle completion request can finish after the scoring boundary.
        # Keep actual timestamps for coverage, but never credit late completion.
        if now > evaluation_deadline_s(self.spec) + 1e-9:
            return self.report()
        for identity, watch in self.gripper_attempts.items():
            value = next(
                (
                    j.position
                    for j in snapshot.joints
                    if j.entity_id == identity[0] and j.joint_id == watch["joint_id"] and j.unit == "m"
                ),
                None,
            )
            import math

            watch["available"] = value is not None and math.isfinite(value)
            if not watch["available"]:
                continue
            closed = abs(value - watch["open_position_m"]) > watch["tolerance_m"]
            if closed and not watch["closed"]:
                watch["ordinal"] += 1
            watch["closed"] = closed
        for key, state in self.states.items():
            atom = state["atom"]
            if atom.get("gripper_attempt"):
                watch = self.gripper_attempts[state["attempt_identity"]]
                if not watch["available"]:
                    if state["completion"] is None:
                        state["errors"].add("gripper_attempt_joint_unavailable")
                    continue
                expected = atom["gripper_attempt"]["ordinal"]
                if watch["ordinal"] < expected:
                    continue
                if watch["ordinal"] > expected or (atom["kind"] == "grasp" and not watch["closed"]):
                    state["attempt_ended"] = True
                    continue
            if any(self.states[d]["status"] != "completed" for d in atom.get("after", [])):
                continue
            if atom["kind"] == "navigation":
                reading = state["navigation"].update(snapshot)
                if reading.get("passed") is None and state["completion"] is None:
                    state["errors"].add(reading.get("reason", "navigation_evidence_unavailable"))
            elif atom["kind"] == "button":
                value = next(
                    (
                        j.position
                        for j in snapshot.joints
                        if j.entity_id == atom["entity_id"] and j.joint_id == state["button_joint"] and j.unit == "m"
                    ),
                    None,
                )
                import math

                if value is None or not math.isfinite(value):
                    if state["completion"] is None:
                        state["errors"].add("button_joint_unavailable")
                else:
                    if state["button_baseline"] is None:
                        state["button_baseline"] = value
                    displacement = abs(value - state["button_baseline"])
                    state["button_peak"] = max(state["button_peak"], displacement)
                    rebound = state["button_peak"] - displacement
                    state["button_reading"] = dict(
                        passed=state["button_peak"] >= atom["press_threshold_m"]
                        and rebound >= atom["rebound_threshold_m"],
                        joint_position_m=value,
                        displacement_m=displacement,
                        peak_displacement_m=state["button_peak"],
                        rebound_m=rebound,
                        press_threshold_m=atom["press_threshold_m"],
                        rebound_threshold_m=atom["rebound_threshold_m"],
                    )
            elif atom["kind"] == "grasp":
                detector = state["detector"]
                reading = detector.update(snapshot)
                if state["completion"] is None and reading.get("reason") in {
                    "required_pose_unavailable",
                    "nonfinite_pose",
                    "invalid_quaternion",
                    "sample_gap",
                }:
                    state["errors"].add(reading["reason"])
            else:
                if atom["kind"] == "place" and (atom.get("goal_reference_entity_id") or atom.get("goal_candidates")):
                    from .action_graph import _angle, _compose
                    from dataclasses import replace

                    base = ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0))
                    if atom.get("goal_reference_entity_id"):
                        reference = next(
                            (
                                p
                                for p in snapshot.poses
                                if p.entity_id == atom["goal_reference_entity_id"]
                                and p.link_id == state["goal_reference_link_id"]
                                and p.frame_id in {"world", "frame.world"}
                            ),
                            None,
                        )
                        if reference is None:
                            if state["completion"] is None:
                                state["errors"].add("placement_reference_pose_unavailable")
                            continue
                        base = (reference.xyz_m, reference.quat_xyzw)
                    goals = [
                        _compose(base, (tuple(g["xyz_m"]), tuple(g["quat_xyzw"])))
                        for g in atom.get(
                            "goal_candidates", [dict(xyz_m=atom["goal_xyz_m"], quat_xyzw=atom["goal_quat_xyzw"])]
                        )
                    ]
                    actual = next(
                        (
                            p
                            for p in snapshot.poses
                            if p.entity_id == atom["object_entity_id"]
                            and p.link_id is None
                            and p.frame_id in {"world", "frame.world"}
                        ),
                        None,
                    )
                    import math

                    xyz, quat = (
                        min(
                            goals,
                            key=lambda goal: (
                                _angle(actual.quat_xyzw, goal[1]) > atom["angle_tolerance_rad"],
                                math.dist(actual.xyz_m, goal[0]),
                            ),
                        )
                        if actual
                        else goals[0]
                    )
                    old = state["program"]
                    state["program"] = replace(
                        old,
                        metrics={
                            k: replace(v, target=quat if k == "orientation" else xyz)
                            if k in {"position", "orientation", "place_region"}
                            else v
                            for k, v in old.metrics.items()
                        },
                    )
                    state["tracker"].program = state["program"]
                values = evaluate_all(state["program"], snapshot)
                state["values"] = {m.metric_id: m for m in values}
                for m in values:
                    if state["completion"] is None and m.validity != "valid":
                        state["errors"].add(m.metric_id + ":" + str(m.error))
                for event in state["tracker"].update(snapshot):
                    self.events.append(dict(event, atomic_task_id=key))
            reading = self._action(state, False, True)
            if state["completion"] is None and reading["status"] == "completed" and reading["validity"] == "valid":
                state["completion"] = deepcopy(reading)
                state["completion"]["completed_at_sim_time_s"] = now
                self.events.append(dict(event="atomic.completed", atomic_task_id=key, t=now, score=reading["score"]))
            state["status"] = "completed" if state["completion"] is not None else reading["status"]
        return self.report()

    def _action(self, state, final, complete):
        atom = state["atom"]
        kind = atom["kind"]
        values = state["values"]
        score = None
        passed = False
        if kind == "navigation":
            metrics = state["navigation"].last_result
            passed = metrics.get("passed") is True
            score = 100.0 if passed else 0.0 if final and complete else None
            status = "completed" if passed else "failed" if final and complete else "pending"
            detail = dict(rule={k: atom[k] for k in ("position_tolerance_m", "yaw_tolerance_rad", "hold_s")})
            reason = None if passed else metrics.get("reason", "navigation_goal_or_stability_not_met")
        elif kind == "button":
            metrics = state["button_reading"]
            passed = metrics.get("passed") is True
            score = 100.0 if passed else 0.0 if final and complete else None
            status = "completed" if passed else "failed" if final and complete else "pending"
            detail = dict(rule={k: atom[k] for k in ("press_threshold_m", "rebound_threshold_m")})
            reason = None if passed else "button_press_and_rebound_not_observed"
        elif kind == "grasp":
            detector = state["detector"]
            metrics = detector.last_result
            passed = metrics.get("state") == "passed"
            failed = metrics.get("state") == "failed" or (
                (final and complete or state.get("attempt_ended")) and not passed
            )
            score = 100.0 if passed else 0.0 if failed else None
            status = "completed" if passed else "failed" if failed else "pending"
            detail = dict(rule=asdict(detector.config))
            reason = (
                None
                if passed
                else metrics.get("reason")
                or ("relative_pose_stability_not_met" if failed else "awaiting_motion_and_relative_stability")
            )
        elif kind == "place":
            available = all(k in values for k in ("position", "orientation", "released", "place_region"))
            released = "atom" in state["tracker"].completed
            pose_valid = available and all(
                values[k].passed is True for k in ("place_region", "orientation", "released")
            )
            passed = bool(
                released
                and available
                and all(values[k].passed is True for k in ("position", "orientation", "released"))
            )
            if released and pose_valid:
                score = float(
                    next((s for threshold, s in atom["place_tiers_m"] if values["position"].value <= threshold), 0)
                )
            elif final and complete or state.get("attempt_ended"):
                score = 0.0
            status = (
                "completed" if passed else "failed" if final and complete or state.get("attempt_ended") else "pending"
            )
            metrics = {k: asdict(v) for k, v in values.items()}
            reason = None if passed else "goal_pose_or_stable_release_not_met"
            detail = dict(
                stable_release_observed=released,
                goal_xyz_m=atom["goal_xyz_m"],
                goal_quat_xyzw=atom["goal_quat_xyzw"],
                distance_score_tiers_m=atom["place_tiers_m"],
                rule={
                    k: atom[k]
                    for k in (
                        "position_tolerance_m",
                        "angle_tolerance_rad",
                        "release_tolerance_m",
                        "stable_release_hold_s",
                    )
                },
            )
        else:
            passed = bool(
                "atom" in state["tracker"].completed and values and all(m.passed is True for m in values.values())
            )
            if values:
                score = (
                    sum(
                        (m.score if m.score is not None else float(m.passed))
                        for m in values.values()
                        if m.validity == "valid"
                    )
                    / len(values)
                    * 100
                    if all(
                        m.validity == "valid" and (m.score is not None or m.passed is not None) for m in values.values()
                    )
                    else None
                )
            if final and complete and not passed:
                score = 0.0 if not values else score
            status = "completed" if passed else "failed" if final and complete else "pending"
            metrics = {k: asdict(v) for k, v in values.items()}
            reason = None if passed else "physical_metric_predicate_not_met"
            detail = {}
        valid = not state["errors"] and (not final or complete)
        if not valid:
            score = None
            status = "unknown"
        success = passed if final and valid else None
        action = dict(
            id=atom["id"],
            kind=kind,
            label=atom["label"],
            source_nodes=atom["source_nodes"],
            source_pointer=atom["source_pointer"],
            object_entity_id=atom.get("object_entity_id"),
            status=status,
            score=score,
            success=success,
            success_indicator=int(success) if success is not None else None,
            validity="valid" if valid else "invalid",
            metrics=metrics,
            evidence_errors=sorted(state["errors"]),
            reason=reason,
            **detail,
        )
        if state["completion"] is not None and valid:
            action = deepcopy(state["completion"])
            action.update(
                success=True,
                success_indicator=1,
                current_metrics=metrics,
                current_conditions_passed=bool(passed),
                current_score=score,
                completion_locked=True,
                reason=None,
            )
        return action

    def report(self, result=None):
        final = result is not None
        verified_early_completion = bool(
            final
            and result.get("status") == "mission.completed"
            and self.states
            and all(
                state["completion"] is not None
                and state["completion"]["completed_at_sim_time_s"] <= evaluation_deadline_s(self.spec) + 1e-9
                for state in self.states.values()
            )
        )
        normal = bool(
            final
            and (
                verified_early_completion
                or (
                    result.get("status") in {"simulation_budget_exhausted", "simulation_time_limit"}
                    and result.get("sim_duration_s", 0) + 1 / 60 >= evaluation_deadline_s(self.spec)
                )
            )
            and not result.get("error")
            and not result.get("close_error")
        )
        controller_failed = bool(
            final
            and result.get("status") == "failed"
            and result.get("controller_failure", {}).get("kind") in {"ik_rejection", "controller_failure"}
        )
        window_errors = []
        if final:
            if not normal and not controller_failed:
                window_errors.append("execution_did_not_complete_admitted_window")
            elif (
                self.first_time is None
                or self.first_time > 0.25
                or self.previous is None
                or abs(result["sim_duration_s"] - self.previous.evidence.sim_time_s) > 0.1
            ):
                window_errors.append("physical_evidence_window_incomplete")
        if self.max_gap > 0.25 + 1e-9:
            window_errors.append("physical_snapshot_gap")
        usable = (normal or controller_failed) and not window_errors
        time_limit_exceeded = bool(
            final
            and usable
            and result.get("sim_duration_s", 0) + 1e-9 >= MAX_SIM_DURATION_S
            and any(state["completion"] is None for state in self.states.values())
        )
        actions = {key: self._action(state, final, usable) for key, state in self.states.items()}
        if window_errors:
            for a in actions.values():
                a.update(status="unknown", score=None, success=None, success_indicator=None, validity="invalid")
        if controller_failed or time_limit_exceeded:
            for key, a in actions.items():
                a["controller_terminated"] = controller_failed
                a["time_limit_terminated"] = time_limit_exceeded
                a["settlement_reason"] = (
                    "preserved_verified_completion"
                    if self.states[key]["completion"] is not None
                    else "simulation_time_limit_terminal_result"
                    if time_limit_exceeded and a["validity"] == "valid"
                    else "controller_failure_terminal_result"
                    if a["validity"] == "valid"
                    else "evidence_fault"
                )
        valid = not window_errors and all(a["validity"] == "valid" for a in actions.values())
        known = [a["score"] for a in actions.values() if a["score"] is not None]
        n = len(actions)
        total = sum(known) / n if final and valid and len(known) == n else None
        success = (
            False
            if controller_failed or time_limit_exceeded
            else all(a["success"] is True for a in actions.values())
            if final and valid
            else None
        )
        return dict(
            schema="atomic-task-result/2",
            sample_id=self.spec["sample_id"],
            final=final,
            scoring_contract=(
                "YAML atomic completion checkpoints; controller failure or 300s simulation timeout "
                "preserves earned scores and fails unfinished atoms"
            ),
            parser=self.spec["parser"],
            source_action_audit=self.spec.get("source_action_audit") if final else None,
            atomic_task_count=n,
            actions=actions,
            total_score=total,
            success=success,
            provisional_score=sum(known) / n if valid else None,
            validity="valid" if valid else "invalid",
            window_complete=bool(normal and not window_errors),
            controller_failure=controller_failed,
            controller_failure_detail=result.get("controller_failure") if final else None,
            time_limit_exceeded=time_limit_exceeded,
            max_sim_duration_s=MAX_SIM_DURATION_S,
            evaluation_deadline_s=evaluation_deadline_s(self.spec),
            terminal_failure_settled=bool((controller_failed or time_limit_exceeded) and valid),
            physical_prefix_complete=bool(usable),
            evidence_errors=window_errors + [k + ":" + v for k, s in self.states.items() for v in sorted(s["errors"])],
            sim_time_s=self.previous.evidence.sim_time_s if self.previous else 0.0,
            snapshot_count=self.count,
            max_snapshot_gap_s=self.max_gap,
            coverage=dict(scored=len(known), eligible=n),
            runtime_status=result.get("status") if final else "observing",
            provenance=self.spec["provenance"],
        )
