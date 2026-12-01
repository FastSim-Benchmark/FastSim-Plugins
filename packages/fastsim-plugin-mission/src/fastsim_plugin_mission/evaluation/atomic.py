"""Atomic task scoring over public, immutable physical evidence."""

from copy import deepcopy
from dataclasses import asdict

from fastsim_plugin_mission.evaluation.config import EvaluationProgram
from fastsim_plugin_mission.evaluation.engine import evaluate_all
from fastsim_plugin_mission.evaluation.grasp_motion import (
    BOTTOM_LIFT_POLICY, LIFT_POLICIES, GraspMotionConfig, GraspMotionDetector, StableGripperTransport,
)
from fastsim_plugin_mission.evaluation.stages import StageTracker

from .completion_policy import any_flip_success, current_fruit_scoring, physical_completion
from .placement_policy import SETTLED_POSITION_POLICY, compile_bindings, distance_only, requires_surface
from .time_budget import simulation_duration_cap_s, evaluation_deadline_s


# Measured fingers can rebound briefly while settling against an object.
# A new attempt requires a continuously observed opening, not one sample.
GRIPPER_OPEN_CONFIRMATION_S = 0.2


def _advance_gripper_attempt(watch, value, now):
    delta = value - watch["open_position_m"]
    close = watch["close_position_m"]
    travel = (abs(delta) if close is None else
              delta * (1 if close > watch["open_position_m"] else -1))
    previous = watch.get("last_observed_time_s")
    if previous is None or now - previous > 0.25 + 1e-9:
        watch["opening_since_s"] = None
    watch["last_observed_time_s"] = now
    if not watch["closed"]:
        if travel > watch["tolerance_m"]:
            watch["ordinal"] += 1
            watch["closed"] = True
        watch["opening_since_s"] = None
    elif travel <= watch["tolerance_m"] * 0.5:
        if watch.get("opening_since_s") is None:
            watch["opening_since_s"] = now
        if now - watch["opening_since_s"] >= GRIPPER_OPEN_CONFIRMATION_S - 1e-9:
            watch["closed"] = False
            watch["opening_since_s"] = None
    else:
        watch["opening_since_s"] = None


class AtomicEvaluator:
    def __init__(self, spec, catalog):
        self.spec = spec
        from .relationships import RelationshipGate
        self.relationship_gate = RelationshipGate(spec)
        self.previous = None
        self.first_time = None
        self.count = 0
        self.max_gap = 0.0
        self.events = []
        self.states = {}
        self.gripper_attempts = {}
        self.score_aggregation = spec.get("aggregation", {}).get("score", "mean")
        self.current_state_scoring = current_fruit_scoring(spec)
        if self.score_aggregation not in {"mean", "sum"}:
            raise ValueError("Unsupported atomic score aggregation")
        flip_contract = (len(spec["atoms"]) in {1, 2}
                         and all(a.get("kind") == "flip" and a.get("max_score") == 50 for a in spec["atoms"])
                         and spec.get("aggregation", {}).get("max_score") == 50 * len(spec["atoms"]))
        self.level_quality_scoring = any(a.get('placement_policy') in {'controlled_container_level_distance/3', 'controlled_container_level_distance/4'} for a in spec['atoms'])
        if self.level_quality_scoring and (len(spec['atoms']) != 2 or sorted(a['kind'] for a in spec['atoms']) != ['grasp','place']):
            raise ValueError('Level-distance task total requires one source-bound grasp and one placement')
        self.level_weighted_scoring = any(a.get('placement_policy') == 'controlled_container_level_distance/4' for a in spec['atoms'])
        self.fruit_score_contract = None
        if self.current_state_scoring:
            from .fruit import validate_score_contract

            self.fruit_score_contract = validate_score_contract(spec)
        fruit_contract = self.current_state_scoring
        if self.score_aggregation == "sum" and not (flip_contract or fruit_contract):
            raise ValueError("Sum aggregation requires declared box-flip or fruit containment contributions")
        if any_flip_success(spec) and (self.score_aggregation != "sum" or not flip_contract):
            raise ValueError("Any-box completion requires source-bound box flip sum aggregation")
        if self.current_state_scoring and (self.score_aggregation != "sum" or not fruit_contract):
            raise ValueError("Current fruit containment requires source-bound physical contributions")
        if not spec["atoms"]:
            raise ValueError("No declared atomic tasks")
        if (
            spec.get("aggregation", {}).get("atomic_completion", "latch_first_verified_completion")
            != ("current_physical_state" if self.current_state_scoring else "latch_first_verified_completion")
        ):
            raise ValueError("Unsupported atomic completion policy")
        if (
            spec.get("aggregation", {}).get(
                "controller_failure", "preserve_completed_atoms_and_settle_unfinished_atoms_as_failed"
            )
            != ("preserve_current_containment_and_settle_other_atoms_as_failed" if self.current_state_scoring
                else "preserve_completed_atoms_and_settle_unfinished_atoms_as_failed")
        ):
            raise ValueError("Unsupported controller failure policy")
        fruit_geometry = None
        # A frozen new-policy specification must carry the compiler's exact
        # source-attempt binding. Never trust an arbitrary object-name pointer.
        expected_atoms = deepcopy(spec["atoms"])
        compile_bindings(expected_atoms)
        for actual, expected in zip(spec["atoms"], expected_atoms):
            if distance_only(actual) and actual.get("placement_grasp_binding") != expected["placement_grasp_binding"]:
                raise ValueError("Placement source-attempt binding is missing or inconsistent: " + actual["id"])
        if any(a.get("kind") == "containment" and "geometry_ref" in a for a in spec["atoms"]):
            from .fruit import hydrate_shared_geometry

            fruit_geometry = hydrate_shared_geometry(spec.get("shared_geometry"))
        for atom in spec["atoms"]:
            key = atom["id"]
            state = dict(atom=atom, errors=set(), values={}, status="pending", completion=None)
            if key in self.states:
                raise ValueError("Duplicate atomic id")
            self.states[key] = state
            if atom["kind"] == "containment":
                from .fruit import ContainmentDetector

                state["containment"] = ContainmentDetector(atom, fruit_geometry)
                continue
            if atom["kind"] == "flip":
                from .flip_box import FlipDetector

                state["flip"] = FlipDetector(atom)
                continue
            if atom["kind"] == "navigation":
                from .navigation import NavigationDetector

                state["navigation"] = NavigationDetector(atom, catalog)
                continue
            if atom["kind"] == "coffee":
                from .coffee import CoffeeDetector

                state["coffee"] = CoffeeDetector(atom, catalog)
                continue
            attempt = atom.get("gripper_attempt")
            if attempt and atom["kind"] != "place":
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
                        close_position_m=attempt.get("close_position_m"),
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
                old_close, new_close = watch["close_position_m"], attempt.get("close_position_m")
                if ((old_close is None) != (new_close is None) or
                        (old_close is not None and
                         (old_close - watch["open_position_m"]) *
                         (new_close - watch["open_position_m"]) <= 0)):
                    raise ValueError("Inconsistent gripper closing direction")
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
                import math

                links = [
                    link
                    for link in catalog.links
                    if link.entity_id == atom["robot_entity_id"] and link.authored_name == atom["gripper_owner_link"]
                ]
                if len(links) != 1:
                    raise ValueError("Physical gripper link unavailable: " + key)
                rule = dict(atom["grasp_rule"])
                policy = atom.get("grasp_policy")
                if "grasp_policy" not in atom:
                    # Older explicit frozen specs could serialize a partial
                    # rule. Missing values must retain the former defaults.
                    rule.setdefault("position_tolerance_m", .010)
                    rule.setdefault("rotation_tolerance_rad", math.radians(5))
                elif policy not in ("relative_stability/2", *LIFT_POLICIES):
                    raise ValueError("Unsupported grasp policy: " + key)
                if policy in LIFT_POLICIES and rule.get("minimum_lift_m", 0) <= 0:
                    raise ValueError("Lift-aware grasp requires positive minimum_lift_m: " + key)
                if policy not in LIFT_POLICIES and rule.get("minimum_lift_m", 0) != 0:
                    raise ValueError("Lift requirement needs versioned lift-aware grasp policy: " + key)
                points = atom.get("bottom_lift_collision_points_m", ())
                if (policy == BOTTOM_LIFT_POLICY) != bool(points):
                    raise ValueError("Bottom-lift policy and collision hull must be declared together: " + key)
                state["detector"] = GraspMotionDetector(
                    GraspMotionConfig(
                        atom["object_entity_id"], atom["robot_entity_id"], links[0].link_id, **rule
                    ), lift_only=policy in ("lift_once/1", BOTTOM_LIFT_POLICY), bottom_points=points
                )
                if atom.get("grasp_transport_evidence"):
                    state["transport_detector"] = StableGripperTransport(atom["grasp_transport_evidence"])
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
                rule = atom.get("support_surface") or {}
                support_link = rule.get("support_link_id")
                matches = [link.link_id for link in catalog.links
                           if link.entity_id == rule.get("support_entity_id")
                           and support_link in (link.link_id, link.authored_name)] if support_link else []
                state["support_link_id"] = matches[0] if len(matches) == 1 else support_link
                state["support_binding_error"] = (
                    "source_support_link_unavailable" if support_link and len(matches) != 1 else None
                )
                if atom.get("completion_rule"):
                    from .place_completion import ReleasedPlaceDetector
                    if atom.get('placement_policy') in {'controlled_container_distance/2', 'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
                        from .controlled_place import ControlledContainerDetector
                        detector_type = ControlledContainerDetector
                    else:
                        detector_type = ReleasedPlaceDetector
                    state["release_stability"] = detector_type(atom, catalog,
                        support_link_id=state.get("support_link_id") or state.get("goal_reference_link_id"))
                metrics = dict(position=dict(
                    kind="position_error", entity_id=atom["object_entity_id"],
                    target=atom["goal_xyz_m"], tolerance=atom["position_tolerance_m"],
                ))
                metrics["place_region"] = dict(
                    metrics["position"], tolerance=atom["place_tiers_m"][-1][0],
                )
                # Distance determines the score tier; orientation is not a gate.
                # Released-stable completion is applied separately below.
                # Only explicit position-only policy omits surface admission.
                finish, hold, transition = ["place_region"], 0.0, False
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
        last_place = {}
        previous_manipulator_place = {}
        for key, state in self.states.items():
            atom = state["atom"]
            manipulator = (atom.get('robot_entity_id'), atom.get('gripper_owner_link'))
            if atom.get('kind') == 'grasp' and atom.get('grasp_retry_policy') == 'until_source_place/1':
                state['preceding_semantic_place_id'] = previous_manipulator_place.get(manipulator)
            if atom.get('kind') == 'place':
                previous_manipulator_place[manipulator] = key
            if distance_only(atom):
                identity = (atom["object_entity_id"], atom["robot_entity_id"])
                state["previous_source_place_id"] = last_place.get(identity)
                state["placement_cycle_eligible"] = identity not in last_place
                last_place[identity] = key
        containment = [state["containment"] for state in self.states.values() if "containment" in state]
        if any(d.rule.get("support_policy") == "plate_connected_collision_surfaces/1" for d in containment):
            from .fruit import PlateSupportScene

            scene = PlateSupportScene(containment)
            for detector in containment:
                detector.support_scene = scene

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
            watch["position_m"] = value
            if not watch["available"]:
                watch["opening_since_s"] = None
                watch["last_observed_time_s"] = None
                continue
            _advance_gripper_attempt(watch, value, now)
        keys = self.relationship_gate.order or self.states.keys()
        for key in keys:
            state = self.states[key]
            atom = state["atom"]
            if atom.get("grasp_policy") == BOTTOM_LIFT_POLICY:
                state["detector"].observe_baseline(snapshot)
            if not self.relationship_gate.ready(self, state, snapshot):
                continue
            if atom.get("gripper_attempt") and atom["kind"] != "place":
                watch = self.gripper_attempts[state["attempt_identity"]]
                if not watch["available"]:
                    if state["completion"] is None:
                        state["errors"].add("gripper_attempt_joint_unavailable")
                    continue
                expected = atom["gripper_attempt"]["ordinal"]
                if atom.get('kind') == 'grasp' and atom.get('grasp_retry_policy') == 'until_source_place/1':
                    previous_place = state.get('preceding_semantic_place_id')
                    if previous_place and self.states[previous_place]['completion'] is None:
                        continue
                    if not watch['closed']:
                        if state.get('transport_detector'):
                            state['transport_detector'].reference = None
                        if state.get('observed_grasp_attempt') is not None:
                            state['attempt_ended'] = True
                        continue
                    if state.get('observed_grasp_attempt') != watch['ordinal'] and state['completion'] is None:
                        state.setdefault('grasp_retry_history', []).append(dict(
                            previous_ordinal=state.get('observed_grasp_attempt'),
                            metrics=deepcopy(state['detector'].last_result), errors=sorted(state['errors'])))
                        old = state['detector']
                        state['detector'] = GraspMotionDetector(old.config, lift_only=old.lift_only,
                                                               bottom_points=old.bottom_points)
                        state['observed_grasp_attempt'] = watch['ordinal']
                        state['attempt_ended'] = False
                        state['errors'].clear()
                    expected = watch['ordinal']
                if watch["ordinal"] < expected:
                    continue
                if watch["ordinal"] > expected or (atom["kind"] == "grasp" and not watch["closed"]):
                    state["attempt_ended"] = True
                    continue
            if self.relationship_gate.contract is None and atom["kind"] != "place" and any(self.states[d]["status"] != "completed" for d in atom.get("after", [])):
                continue
            if atom["kind"] == "containment":
                reading = state["containment"].update(snapshot)
                if reading.get("passed") is None:
                    state["errors"].add(reading["reason"])
            elif atom["kind"] == "flip":
                reading = state["flip"].update(snapshot)
                if reading.get("passed") is None and state["completion"] is None:
                    state["errors"].add(reading["reason"])
            elif atom["kind"] == "navigation":
                reading = state["navigation"].update(snapshot)
                reading = self.relationship_gate.navigation_reading(state, reading)
                if reading.get("passed") is None and state["completion"] is None:
                    state["errors"].add(reading.get("reason", "navigation_evidence_unavailable"))
            elif atom["kind"] == "coffee":
                reading = state["coffee"].update(snapshot)
                if not reading["button_evidence_valid"] and state["completion"] is None:
                    state["errors"].add("button_joint_unavailable")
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
                        and (not atom.get("require_rebound", True) or rebound >= atom["rebound_threshold_m"]),
                        joint_position_m=value,
                        displacement_m=displacement,
                        peak_displacement_m=state["button_peak"],
                        rebound_m=rebound,
                        press_threshold_m=atom["press_threshold_m"],
                        rebound_threshold_m=atom["rebound_threshold_m"],
                        require_rebound=atom.get("require_rebound", True),
                    )
            elif atom["kind"] == "grasp":
                detector = state["detector"]
                reading = detector.update(snapshot)
                transport = state.get("transport_detector")
                if transport and not reading.get("passed") and detector.initial_object_position is not None:
                    verified_transport = transport.update(snapshot, detector, self.gripper_attempts[state["attempt_identity"]])
                    if verified_transport:
                        detector.state = 'passed'
                        detector.last_result = reading = verified_transport
                if state["completion"] is None and reading.get("reason") in {
                    "required_pose_unavailable",
                    "nonfinite_pose",
                    "invalid_quaternion",
                    "sample_gap",
                }:
                    state["errors"].add(reading["reason"])
            else:
                if atom["kind"] == "place" and (atom.get("goal_reference_entity_id") or atom.get("goal_candidates")):
                    from dataclasses import replace

                    from .action_graph import _compose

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
                            key=lambda goal: math.dist(actual.xyz_m[:2], goal[0][:2])
                            if atom.get("placement_policy") == SETTLED_POSITION_POLICY
                            else math.dist(actual.xyz_m, goal[0]),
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
                if atom["kind"] == "place":
                    if requires_surface(atom):
                        state["surface_proximity"] = self._surface_proximity(state, snapshot)
                    from .settled_place import measure

                    state["values"], state["settled_goal_evidence"] = measure(
                        atom, state["program"], snapshot, state["values"],
                        state.get("surface_proximity", {}))
                    if atom.get('placement_policy') in {'container_released_stable/1', 'controlled_container_distance/2', 'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
                        from .container_place import measure as measure_container
                        state['values'], state['container_evidence'] = measure_container(atom, state, snapshot, state['values'])
                else:
                    for event in state["tracker"].update(snapshot):
                        self.events.append(dict(event, atomic_task_id=key))
            if distance_only(atom):
                self._update_placement_cycle(state, now)
            if atom["kind"] == "place" and "release_stability" in state:
                position = state["values"].get("position")
                region = (position is not None and position.validity == "valid"
                          and position.value <= atom["place_tiers_m"][-1][0])
                if requires_surface(atom):
                    surface = state.get("surface_proximity", {})
                    region = region and surface.get("validity") == "valid" and surface.get("passed") is True
                options = {}
                if atom.get('placement_policy') in {'controlled_container_distance/2', 'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
                    container = state.get('container_evidence', {})
                    region = region and container.get('validity') == 'valid' and container.get('passed') is True
                    binding = atom.get('placement_grasp_binding', {})
                    grasp = self.states.get(binding.get('grasp_atomic_id'), {})
                    options['grasp_verified'] = (binding.get('status') == 'bound' and grasp.get('completion') is not None)
                state["release_stability"].update(snapshot,
                    eligible=state.get("placement_cycle_eligible", True), region_ready=bool(region), **options)
            reading = self._action(state, False, True)
            if self.current_state_scoring and reading["status"] != "completed":
                if state["completion"] is not None:
                    self.events.append(dict(event="atomic.no_longer_completed", atomic_task_id=key, t=now,
                                            reason="fruit_no_longer_currently_contained"))
                state["completion"] = None
            if state["completion"] is None and reading["status"] == "completed" and reading["validity"] == "valid":
                state["completion"] = deepcopy(reading)
                state["completion"]["completed_at_sim_time_s"] = now
                self.events.append(dict(event="atomic.completed", atomic_task_id=key, t=now, score=reading["score"]))
            state["status"] = "completed" if state["completion"] is not None else reading["status"]
            if distance_only(atom) and state["completion"] is not None:
                self._confirm_grasp_from_placement(state, now)
        return self.report()

    @staticmethod
    def _surface_proximity(state, snapshot):
        """Admit current geometry proof without poisoning later observations."""
        atom = state["atom"]
        rule = atom.get("support_surface") or {}
        unavailable = dict(
            atomic_task_id=atom["id"], object_entity_id=atom["object_entity_id"],
            support_entity_id=rule.get("support_entity_id"),
            support_link_id=state.get("support_link_id", rule.get("support_link_id")),
            threshold_m=rule.get("threshold_m", .005), gap_m=None, passed=None,
            validity="unavailable", available=False, source="geometry_surface_proximity",
            contact_force_measured=False, binding_source=rule.get("binding_source"),
            reason="surface_evidence_missing",
        )

        def reject(reason, fact=None):
            value = dict(asdict(fact)) if fact is not None else dict(unavailable)
            value.update(gap_m=None, passed=None, validity="unavailable", available=False, reason=reason)
            return value

        if not rule.get("support_entity_id") or not rule.get("binding_source"):
            return reject("source_support_binding_unavailable")
        if state.get("support_binding_error"):
            return reject(state["support_binding_error"])
        if snapshot is None:
            return unavailable
        fact = next((value for value in snapshot.surface_evidence if value.atomic_task_id == atom["id"]), None)
        if fact is None:
            return unavailable
        if (fact.object_entity_id != atom["object_entity_id"]
                or fact.support_entity_id != rule["support_entity_id"]
                or fact.support_link_id != state.get("support_link_id")
                or fact.binding_source != rule["binding_source"]):
            return reject("surface_binding_mismatch", fact)
        if fact.threshold_m != rule.get("threshold_m", .005):
            return reject("surface_threshold_mismatch", fact)
        if fact.validity != "valid":
            value = asdict(fact)
            value["available"] = False
            return value
        stamp = snapshot.evidence
        # Geometry catalog SHA identifies geometry, not SceneQuery's catalog.
        # Compare the shared authority cut only; the source validates the
        # geometry/frame resource projection before producing this fact.
        fields = ("run_id", "generation", "sim_tick", "sim_time_s", "sequence",
                  "world_revision", "catalog_revision", "attachment_revision")
        if fact.stamp is None or any(getattr(fact.stamp, name) != getattr(stamp, name) for name in fields):
            return reject("surface_evidence_stamp_mismatch", fact)
        value = asdict(fact)
        value["available"] = True
        return value

    def _update_placement_cycle(self, state, now):
        """Read every distance, but do not credit a future repeated source use."""
        if state["placement_cycle_eligible"]:
            return
        atom = state["atom"]
        attempt = atom.get("gripper_attempt")
        watch = self.gripper_attempts.get((atom["robot_entity_id"], attempt["joint"])) if attempt else None
        if watch and watch["available"] and watch["ordinal"] >= attempt["ordinal"]:
            state["placement_cycle_eligible"] = True
            return
        previous = self.states[state["previous_source_place_id"]]
        completed = previous["completion"]
        position = previous["values"].get("position")
        if (completed is not None and completed["completed_at_sim_time_s"] < now
                and position is not None and position.validity == "valid"
                and position.value > previous["atom"]["position_tolerance_m"]):
            state["placement_cycle_eligible"] = True

    def _confirm_grasp_from_placement(self, state, now):
        if state['atom'].get('placement_policy') in {'controlled_container_distance/2', 'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
            return
        metrics = state['completion']['metrics']
        if state['atom'].get('placement_policy') == 'container_released_stable/1':
            container, release = metrics.get('container_containment', {}), metrics.get('release_stability', {})
            if (container.get('validity') != 'valid' or container.get('passed') is not True
                    or release.get('validity') != 'valid' or release.get('passed') is not True):
                return
        else:
            surface = metrics.get("surface_proximity", {})
            if surface.get("validity") != "valid" or surface.get("passed") is not True:
                return
        binding = state["atom"]["placement_grasp_binding"]
        if binding["status"] != "bound":
            return
        grasp = self.states[binding["grasp_atomic_id"]]
        # Reaching a placement target by sliding cannot substitute for measured
        # sustained lift under the new grasp standard. Frozen policies retain
        # their former alternative placement proof.
        if grasp["atom"].get("grasp_policy") in LIFT_POLICIES:
            return
        if grasp["completion"] is not None:
            return
        position = state["completion"]["metrics"]["position"]
        grasp["placement_confirmation"] = dict(
            binding, place_id=state["atom"]["id"], confirmed_at_sim_time_s=now,
            distance_m=position["value"], position_tolerance_m=state["atom"]["position_tolerance_m"],
        )
        # Placement supplies an alternative physical proof. Preserve failed or
        # unavailable independent grasp evidence as diagnostics, without making
        # that unused proof a validity gate on this explicit confirmation.
        grasp["independent_grasp_evidence_errors"] = sorted(grasp["errors"])
        grasp["errors"].clear()
        action = self._action(grasp, False, True)
        grasp["completion"] = deepcopy(action)
        grasp["completion"]["completed_at_sim_time_s"] = now
        grasp["status"] = "completed"
        self.events.append(dict(event="atomic.grasp_confirmed_by_placement", atomic_task_id=grasp["atom"]["id"],
                                place_id=state["atom"]["id"], t=now, score=100.0))

    def _action(self, state, final, complete):
        inactive = self.relationship_gate.inactive_action(state, final, complete)
        if inactive is not None:
            return inactive
        atom = state["atom"]
        kind = atom["kind"]
        values = state["values"]
        score = None
        passed = False
        if kind == "containment":
            metrics = state["containment"].last_result
            passed = metrics.get("passed") is True
            score = float(atom["max_score"]) if passed else 0.
            status = "completed" if passed else "failed" if final and complete else "pending"
            detail = dict(rule=atom["rule"], max_score=atom["max_score"], score_contribution=True,
                          current_state_scoring=True, completion_locked=False,
                          completed_at_sim_time_s=(state["completion"] or {}).get("completed_at_sim_time_s"),
                          plate_entity_id=atom["plate_entity_id"], geometry_provenance=dict(
                              fruit=state["containment"].geometry["fruit"].get("provenance"),
                              plate=state["containment"].geometry["plate"].get("provenance")))
            if self.fruit_score_contract is not None:
                detail.update(fruit_score_contract=self.fruit_score_contract, score_fraction=atom["score_fraction"])
            reason = None if passed else metrics.get("reason", "fruit_not_currently_contained")
        elif kind == "flip":
            metrics = state["flip"].last_result
            passed = metrics.get("passed") is True
            score = float(metrics["earned_score"])
            status = "completed" if passed else "failed" if final and complete else "pending"
            detail = dict(rule=atom["rule"], max_score=atom["max_score"], score_contribution=True)
            reason = None if passed else metrics.get("reason", "flip_180_degrees_and_stability_not_met")
        elif kind == "navigation":
            metrics = state["navigation"].last_result
            passed = metrics.get("passed") is True
            score = 100.0 if passed else 0.0 if final and complete else None
            status = "completed" if passed else "failed" if final and complete else "pending"
            detail = dict(rule={k: atom[k] for k in ("position_tolerance_m", "yaw_tolerance_rad", "hold_s")})
            if not atom.get("heading_required", True):
                detail["rule"].pop("yaw_tolerance_rad")
                detail["rule"]["heading_required"] = False
            reason = None if passed else metrics.get("reason", "navigation_goal_or_stability_not_met")
        elif kind == "coffee":
            metrics = state["coffee"].last_result
            passed = metrics.get("passed") is True
            score = 100.0 if passed else 0.0 if final and complete else None
            status = "completed" if passed else "failed" if final and complete else "pending"
            from .coffee import BUTTON_ONLY, FLUID_LIFECYCLE

            gate = atom.get("coffee_completion_policy", FLUID_LIFECYCLE)
            rule_keys = ("press_threshold_m", "press_direction") if gate == BUTTON_ONLY else (
                "press_threshold_m", "plateau_hold_s", "min_growth_particles")
            detail = dict(rule={k: state["coffee"].atom[k] for k in rule_keys},
                completion_ready=metrics.get("completion_ready", False), completion_gate=gate,
                success_basis="physical_button_press_without_rebound")
            if gate != BUTTON_ONLY:
                detail.update(fluid_entity_id=atom["fluid_entity_id"],
                              cup_region_provenance=atom["cup_region"].get("provenance"))
            reason = None if passed else metrics.get("reason", "physical_button_not_pressed")
        elif kind == "button":
            metrics = state["button_reading"]
            passed = metrics.get("passed") is True
            score = 100.0 if passed else 0.0 if final and complete else None
            status = "completed" if passed else "failed" if final and complete else "pending"
            detail = dict(rule={k: atom[k] for k in ("press_threshold_m", "rebound_threshold_m")})
            reason = None if passed else ("button_press_and_rebound_not_observed"
                                        if atom.get("require_rebound", True) else "button_press_not_observed")
        elif kind == "grasp":
            detector = state["detector"]
            metrics = detector.last_result
            passed = metrics.get("state") == "passed"
            failed = metrics.get("state") == "failed" or (
                ((final and complete) or state.get("attempt_ended")) and not passed
            )
            score = 100.0 if passed else 0.0 if failed else None
            status = "completed" if passed else "failed" if failed else "pending"
            detail = dict(rule=asdict(detector.config), grasp_policy=atom.get("grasp_policy", "relative_stability/1"))
            reason = (
                None
                if passed
                else metrics.get("reason")
                or ("relative_pose_stability_not_met" if failed else "awaiting_motion_and_relative_stability")
            )
            confirmation = state.get("placement_confirmation")
            if confirmation:
                detail.update(success_basis="placement_confirmation", confirmed_by_place_id=confirmation["place_id"],
                              placement_confirmation=deepcopy(confirmation), independent_grasp_metrics=deepcopy(metrics),
                              independent_grasp_evidence_errors=state["independent_grasp_evidence_errors"])
                passed, score, status, reason = True, 100.0, "completed", None
            else:
                if detector.bottom_points:
                    detail["success_basis"] = "observed_collision_hull_bottom_world_z_lift"
                else:
                    detail["success_basis"] = ("sustained_world_z_lift_and_relative_pose_stability"
                        if detector.config.minimum_lift_m > 0 else "independent_relative_pose_stability")
            if atom.get('grasp_retry_policy'):
                detail.update(grasp_retry_policy=atom['grasp_retry_policy'],
                              observed_grasp_attempt=state.get('observed_grasp_attempt'),
                              grasp_retry_history=deepcopy(state.get('grasp_retry_history', [])))
        elif kind == "place":
            surface_required = requires_surface(atom)
            surface = ((state.get("surface_proximity") or self._surface_proximity(state, None))
                       if surface_required else None)
            position = values.get("position")
            position_valid = position is not None and position.validity == "valid"
            surface_valid = not surface_required or surface["validity"] == "valid"
            cycle_ready = state.get("placement_cycle_eligible", True)
            near_surface = not surface_required or (surface_valid and surface["passed"] is True)
            completion = state["release_stability"].last_result if "release_stability" in state else None
            lifecycle_ready = completion is None or completion.get("passed") is True
            container = state.get('container_evidence', {})
            containment_ready = (atom.get('placement_policy') not in {'controlled_container_distance/2', 'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}
                                 or container.get('validity') == 'valid' and container.get('passed') is True)
            eligible = position_valid and near_surface and cycle_ready and lifecycle_ready and containment_ready
            if eligible:
                score = float(next((s for threshold, s in atom["place_tiers_m"]
                                    if position.value <= threshold), 0))
            elif final and complete and surface_valid:
                score = 0.0
            levelness = None
            if atom.get('placement_policy') in {'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
                levelness = container.get('levelness', {})
                if eligible and levelness.get('validity') == 'valid':
                    from .level_place import interpolate
                    distance_score = interpolate(position.value, atom['container_region']['levelness']['distance_score_anchors_m'])
                    from .level_place import combine_quality
                    score = combine_quality(distance_score, levelness['score'], atom['container_region']['levelness'])
                    levelness = dict(levelness, distance_score=distance_score,
                                     combined_score=score, combination=atom['container_region']['levelness'].get('combination', 'distance_times_levelness/100'))
                else:
                    eligible = False
                    if final and complete: score = 0.
            threshold = atom.get('container_region', {}).get('levelness', {}).get('minimum_success_score', 60.)
            hard_level_ok = (atom.get('placement_policy') != 'controlled_container_level_distance/4' or
                levelness is not None and levelness.get('tilt_deg') is not None and
                levelness['tilt_deg'] <= atom['container_region']['levelness']['maximum_tilt_deg'] + 1e-7)
            passed = bool(eligible and hard_level_ok and score is not None and
                (score + 1e-9 >= threshold if levelness is not None else score > 0))
            status = "completed" if passed else "failed" if final and complete else "pending"
            metrics = {k: asdict(v) for k, v in values.items()}
            if levelness is not None:
                metrics["levelness"] = deepcopy(levelness)
            if surface_required:
                metrics["surface_proximity"] = deepcopy(surface)
            if completion is not None:
                metrics["release_stability"] = deepcopy(completion)
                metrics["released"] = dict(passed=completion.get("released"),
                    value=completion.get("release_error_m"),unit="m",validity=completion["validity"])
            reason = (None if passed else surface.get("reason") or "surface_proximity_unavailable"
                      if not surface_valid else "awaiting_source_placement_cycle" if not cycle_ready
                      else "support_surface_gap_not_met" if not near_surface else "goal_root_distance_not_met")
            detail = dict(
                placement_policy=atom.get("placement_policy"),
                goal_provenance=atom.get("goal_provenance"),
                goal_source=("kinematic_derived" if atom["goal_provenance"]["derived"] else "source_yaml_explicit")
                if atom.get("goal_provenance") else None,
                goal_derived=atom["goal_provenance"]["derived"] if atom.get("goal_provenance") else None,
                goal_xyz_m=atom["goal_xyz_m"], goal_quat_xyzw=atom["goal_quat_xyzw"],
                distance_score_tiers_m=atom["place_tiers_m"],
                place_goal_criteria=("controlled_source_goal_root_3d_distance_and_container"
                                     if atom.get("placement_policy") in {"controlled_container_distance/2", "controlled_container_level_distance/3", "controlled_container_level_distance/4"} else
                                     "source_goal_horizontal_distance_and_fixed_support_gap"
                                     if atom.get("placement_policy") == SETTLED_POSITION_POLICY else
                                     "object_root_distance_and_target_surface_proximity"
                                     if surface_required else "position_only"),
                placement_cycle_eligible=cycle_ready,
                rule=dict(position_only=True, position_tolerance_m=atom["place_tiers_m"][-1][0]),
            )
            if atom.get("placement_policy") == SETTLED_POSITION_POLICY:
                detail["settled_goal_evidence"] = deepcopy(state.get("settled_goal_evidence"))
            if atom.get('placement_policy') in {'container_released_stable/1', 'controlled_container_distance/2', 'controlled_container_level_distance/3', 'controlled_container_level_distance/4'}:
                metrics['container_containment'] = deepcopy(state.get('container_evidence'))
                detail.update(place_goal_criteria=('controlled_source_goal_root_3d_distance_and_container'
                    if atom.get('placement_policy') in {'controlled_container_distance/2', 'controlled_container_level_distance/3', 'controlled_container_level_distance/4'} else
                    'main_collision_geometry_inside_source_bound_container'),
                              container_region_provenance=atom['container_region']['provenance'])
                if not passed and not (state.get('container_evidence') or {}).get('passed'):
                    reason = (state.get('container_evidence') or {}).get('reason') or 'container_evidence_unavailable'
            if levelness is not None:
                detail.update(place_goal_criteria=('controlled_root_distance_weighted_gravity_levelness' if self.level_weighted_scoring else 'controlled_root_distance_times_gravity_levelness'),
                    minimum_success_score=threshold, orientation_rule='plane_tilt_only_no_yaw')
                if eligible and not passed: reason = ('tilt_exceeds_45deg' if not hard_level_ok else 'combined_placement_score_below_success_threshold')
                detail['maximum_tilt_deg'] = atom['container_region']['levelness'].get('maximum_tilt_deg')
            if completion is not None:
                detail.update(completion_rule=deepcopy(atom["completion_rule"]),
                    stable_release_observed=completion.get("passed") is True)
                if not lifecycle_ready:
                    reason = completion.get("reason") or reason
            if surface_required:
                detail["rule"].update(surface_gap_threshold_m=surface["threshold_m"],
                                      surface_evidence_source="geometry_surface_proximity")
            if "placement_grasp_binding" in atom:
                detail["placement_grasp_binding"] = deepcopy(atom["placement_grasp_binding"])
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
        surface_unavailable = (requires_surface(atom) and state["completion"] is None
                               and metrics["surface_proximity"]["validity"] != "valid")
        valid = valid and not surface_unavailable
        if kind == "place" and "release_stability" in state and state["completion"] is None:
            valid = valid and state["release_stability"].last_result.get("validity") == "valid"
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
            validity="valid" if valid else "unavailable" if surface_unavailable and not state["errors"] else "invalid",
            metrics=metrics,
            evidence_errors=sorted(state["errors"]),
            reason=reason,
            **detail,
        )
        if state["completion"] is not None and valid and not self.current_state_scoring:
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
            if kind == "coffee":
                # Button success/score are latched, but the liquid lifecycle
                # gate must continue reading current physical observations.
                action["completion_ready"] = bool(metrics.get("completion_ready", False))
        return action

    def report(self, result=None):
        final = result is not None
        completed_within_deadline = physical_completion(self.spec, {
            key: state["completion"]
            if state["completion"] is not None
            and state["completion"]["completed_at_sim_time_s"] <= evaluation_deadline_s(self.spec) + 1e-9
            else {"status": "pending"}
            for key, state in self.states.items()
        })
        verified_early_completion = bool(
            final
            and result.get("status") == "mission.completed"
            and completed_within_deadline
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
        completed_before_controller_failure = bool(
            controller_failed and completed_within_deadline
            and self.spec.get("terminal_policy") == "physical_completion_before_controller_failure/1"
        )
        operator_failed = bool(
            final and result.get("status") == "task_failed"
            and result.get("task_failure", {}).get("kind") == "operator_confirmed_physical_failure"
            and result.get("task_failure", {}).get("reason")
        )
        window_errors = []
        if final:
            if not normal and not controller_failed and not operator_failed:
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
        usable = (normal or controller_failed or operator_failed) and not window_errors
        time_limit_exceeded = bool(
            final
            and usable
            and result.get("sim_duration_s", 0) + 1e-9 >= simulation_duration_cap_s(self.spec)
            and not completed_within_deadline
        )
        actions = {key: self._action(state, final, usable) for key, state in self.states.items()}
        if window_errors:
            for a in actions.values():
                a.update(status="unknown", score=None, success=None, success_indicator=None, validity="invalid")
        if controller_failed or time_limit_exceeded or operator_failed:
            for key, a in actions.items():
                a["controller_terminated"] = controller_failed
                a["time_limit_terminated"] = time_limit_exceeded
                a["settlement_reason"] = (
                    "current_containment_at_terminal_snapshot"
                    if self.current_state_scoring and a["validity"] == "valid"
                    else
                    "preserved_verified_completion"
                    if self.states[key]["completion"] is not None
                    else "simulation_time_limit_terminal_result"
                    if time_limit_exceeded and a["validity"] == "valid"
                    else "operator_confirmed_physical_failure"
                    if operator_failed and a["validity"] == "valid"
                    else "controller_failure_terminal_result"
                    if a["validity"] == "valid"
                    else "evidence_fault"
                )
        valid = not window_errors and all(a["validity"] == "valid" for a in actions.values())
        known = [a["score"] for a in actions.values() if a["score"] is not None]
        n = len(actions)
        aggregate_score = sum(known) if self.score_aggregation == "sum" else sum(known) / n
        if self.level_quality_scoring and not self.level_weighted_scoring:
            # Historical product-only task totals retain their frozen meaning.
            aggregate_score = next(a['score'] or 0. for a in actions.values() if a['kind'] == 'place')
        if self.fruit_score_contract is not None:
            # Do not sum rounded display contributions (three times 33.3 is
            # 99.9), or accumulate floating error for other source counts.
            aggregate_score = 100. * sum(a["status"] == "completed" and a["validity"] == "valid"
                                         for a in actions.values()) / n
        total = aggregate_score if final and valid and len(known) == n else None
        success = (
            None
            if self.current_state_scoring and (not final or not valid)
            else False
            if (controller_failed and not completed_before_controller_failure) or time_limit_exceeded or operator_failed
            else physical_completion(self.spec, actions)
            if final and valid
            else None
        )
        return dict(
            schema="atomic-task-result/2",
            sample_id=self.spec["sample_id"],
            final=final,
            scoring_contract=(("Controlled source-bound grasp and release are mandatory gates. Placement score is 70% continuous root-distance score plus 30% gravity-levelness score; task total is the mean of grasp and placement scores. Success requires score >=60 AND tilt <=45deg. Yaw is not scored." if self.level_weighted_scoring else "Controlled source-bound grasp and release are mandatory gates. Task total is continuous root-distance score multiplied by principal-plane gravity-levelness score divided by 100. Minimum task score 60; yaw and plane-normal sign are not scored. Frozen historical policies retain their original rules.") if self.level_quality_scoring else (
                (f"Source fruits: {n}; each currently inside the real plate for 0.75s earns 100/{n}; maximum 100. "
                 "Scores are revoked on exit; all source fruits must currently pass. Boundary margin 2mm; "
                 + ("Direct plate support enters at -5 to +10mm and retains at -10 to +12mm; "
                    "stacked fruit requires current upward collision-surface support connected to the plate. "
                    "This is geometric support evidence, not contact-force measurement. "
                    if self.spec.get("parser") in {"fruit_plate_containment/2", "fruit_plate_containment/3"} else
                    "support clearance -5 to +10mm in the live plate frame. ")
                 if self.current_state_scoring else
                 f"Source-bound relative flip: {n} boxes; each stable 90deg earns 25, stable 180deg earns 50; "
                 f"sum max {self.spec['aggregation']['max_score']}. "
                 + ("Any one box at stable 180deg succeeds; a successful episode may score 50. "
                    if any_flip_success(self.spec) else "All source boxes must reach stable 180deg to succeed. ")
                 if self.score_aggregation == "sum" else "YAML atomic completion checkpoints; arithmetic mean. ")
                + ("Controller failure or simulation budget end settles the current valid containment scores."
                   if self.current_state_scoring else "Controller failure or expiration of the admitted simulation budget "
                   "preserves earned scores and fails unfinished atoms")
                + (" Placement first requires same-stamp geometric proximity to its source-bound support surface "
                   "(default 5mm; not a measured contact force), then distance tiers 5/8/10cm earn 100/80/60. "
                   "Explicit resting goals and historical policies use object-root 3D distance. "
                   + ("Derived release goals with support_settled_position/4 use the Euclidean combination of "
                      "horizontal root error and fixed source-bound support-patch gap, rather than release height. "
                      if any(a.get('placement_policy') == SETTLED_POSITION_POLICY for a in self.spec['atoms']) else "")
                   + "Missing surface evidence remains unknown; orientation is not a gate. "
                   + ("New placements require observed gripper release, continuous goal/surface admission and "
                      "support-relative positional stability for the declared hold interval before completion. "
                      if any(a.get("completion_rule") for a in self.spec["atoms"] if a["kind"] == "place")
                      else "This historical specification has no release/stability completion gate. ")
                   + "Only a verified source-attempt-matched placement can confirm its grasp."
                   if any(requires_surface(a) for a in self.spec["atoms"]) else "")
                + (" Explicit position_only/2 placements use only object-root 3D distance tiers 5/8/10cm "
                   "for 100/80/60 points; beyond 10cm earns zero. They do not read or require surface geometry, "
                   "orientation, opening or stability; they cannot supply surface proof to confirm a grasp."
                   if any(a.get("placement_policy") == "position_only/2" for a in self.spec["atoms"]) else "")
                        )),
            placement_quality_contract=(dict(task_total=('(grasp_score + placement_score) / 2; placement_score = 0.7 * distance_score + 0.3 * levelness_score' if self.level_weighted_scoring else 'distance_score * levelness_score / 100'), minimum_success_score=60,
                grasp_and_controlled_release='mandatory_gates_not_additional_points', orientation='principal_plane_tilt_to_gravity_no_yaw') if self.level_quality_scoring else None),
            score_aggregation=("mean" if self.level_weighted_scoring else "placement_distance_times_levelness/1") if self.level_quality_scoring else self.score_aggregation,
            success_policy=self.spec.get("aggregation", {}).get("success", "all_atoms_pass"),
            task_completion_satisfied=bool(valid and completed_within_deadline),
            max_score=self.spec.get("aggregation", {}).get("max_score", 100.0),
            parser=self.spec["parser"],
            fruit_score_contract=self.fruit_score_contract,
            source_action_audit=self.spec.get("source_action_audit") if final else None,
            atomic_task_count=n,
            actions=actions,
            total_score=total,
            success=success,
            provisional_score=aggregate_score if valid else None,
            validity="valid" if valid else "invalid",
            window_complete=bool(normal and not window_errors),
            controller_failure=controller_failed,
            terminal_policy=self.spec.get("terminal_policy", "controller_failure_is_failure/1"),
            completed_before_controller_failure=bool(completed_before_controller_failure and valid),
            controller_failure_detail=result.get("controller_failure") if final else None,
            time_limit_exceeded=time_limit_exceeded,
            max_sim_duration_s=simulation_duration_cap_s(self.spec),
            evaluation_deadline_s=evaluation_deadline_s(self.spec),
            terminal_failure_settled=bool((controller_failed or time_limit_exceeded or operator_failed)
                                        and valid and not completed_before_controller_failure),
            operator_confirmed_failure=operator_failed,
            task_failure_detail=result.get("task_failure") if final else None,
            physical_prefix_complete=bool(usable),
            evidence_errors=window_errors + [k + ":" + v for k, s in self.states.items() for v in sorted(s["errors"])],
            sim_time_s=self.previous.evidence.sim_time_s if self.previous else 0.0,
            snapshot_count=self.count,
            max_snapshot_gap_s=self.max_gap,
            coverage=dict(scored=len(known), eligible=n),
            runtime_status=result.get("status") if final else "observing",
            provenance=self.spec["provenance"],
            grasp_standards=sorted({a.get("grasp_policy", "relative_stability/1")
                                    for a in self.spec["atoms"] if a["kind"] == "grasp"}),
        )
