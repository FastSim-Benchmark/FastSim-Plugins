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
        # The runner can observe the boundary one physics tick late. Keep that
        # physical timestamp for coverage, but never credit a late completion.
        if now > MAX_SIM_DURATION_S + 1e-9:
            return self.report()
        for key, state in self.states.items():
            atom = state["atom"]
            if any(self.states[d]["status"] != "completed" for d in atom.get("after", [])):
                continue
            if atom["kind"] == "grasp":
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
        if kind == "grasp":
            detector = state["detector"]
            metrics = detector.last_result
            passed = metrics.get("state") == "passed"
            failed = metrics.get("state") == "failed" or (final and complete and not passed)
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
            elif final and complete:
                score = 0.0
            status = "completed" if passed else "failed" if final and complete else "pending"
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
        normal = bool(
            final
            and result.get("status") in {"simulation_budget_exhausted", "mission.completed", "simulation_time_limit"}
            and result.get("sim_duration_s", 0) + 1 / 60 >= evaluation_deadline_s(self.spec)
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
