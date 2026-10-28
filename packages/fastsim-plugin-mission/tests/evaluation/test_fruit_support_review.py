"""Independent support-graph review: snapshot identity, resets and held evidence."""

from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.fruit import _pack_geometry, hydrate_shared_geometry
from fastsim_plugin_mission.evaluation.models import AttachmentFact
from test_fruit_containment import snapshot
from test_fruit_support import box_part, engine, positions, settle


def test_one_immutable_snapshot_is_measured_once_for_all_four_atoms(monkeypatch):
    evaluator = engine()
    calls = []
    for state in evaluator.states.values():
        detector = state["containment"]
        original = detector._measure

        def measured(point, original=original, detector=detector):
            calls.append((detector.atom["id"], id(point)))
            return original(point)

        monkeypatch.setattr(detector, "_measure", measured)
    point = snapshot(0, positions=positions())
    evaluator.update(point)
    assert len(calls) == 4
    evaluator.update(point)
    assert len(calls) == 4


def test_new_same_time_snapshot_does_not_reuse_stale_support_graph():
    evaluator = engine()
    assert settle(evaluator, positions())["fruit.pear.in_plate"]["score"] == 25
    changed = snapshot(1, positions=positions(banana=(.4, 0, .02)))
    point = evaluator.update(changed)
    pear = point["actions"]["fruit.pear.in_plate"]
    assert pear["metrics"]["inside"] is False
    assert pear["score"] == 0


def test_evidence_gap_restarts_stack_stability_even_when_support_still_exists():
    evaluator = engine()
    assert settle(evaluator, positions())["fruit.pear.in_plate"]["score"] == 25
    point = evaluator.update(snapshot(2, positions=positions()))
    pear = point["actions"]["fruit.pear.in_plate"]
    assert pear["metrics"]["inside"] is True
    assert pear["metrics"]["passed"] is False
    assert pear["metrics"]["stable_s"] == 0
    for t in (2.25, 2.5, 2.75):
        point = evaluator.update(snapshot(t, positions=positions()))
    assert point["actions"]["fruit.pear.in_plate"]["metrics"]["passed"] is True


def test_original_v1_geometry_without_parts_retains_direct_plate_semantics():
    spec = deepcopy(engine().spec)
    spec["parser"] = "fruit_plate_containment/1"
    spec.pop("fruit_score_contract", None)
    geometry = hydrate_shared_geometry(spec["shared_geometry"])
    for fruit in geometry["fruits"].values():
        fruit.pop("support_parts")
    spec["shared_geometry"] = _pack_geometry(geometry)
    for atom in spec["atoms"]:
        atom["rule"] = {key: value for key, value in atom["rule"].items()
                        if key in {"boundary_margin_m", "support_gap_min_m", "support_gap_max_m",
                                   "hold_s", "max_gap_s"}}
    legacy = AtomicEvaluator(spec, SimpleNamespace(links=(), articulations=()))
    atoms = settle(legacy, positions())
    assert atoms["fruit.banana.in_plate"]["score"] == 25
    assert atoms["fruit.pear.in_plate"]["score"] == 0


def test_explicit_current_robot_attachment_cannot_count_as_released_plate_fruit():
    evaluator = engine()
    for t in (0, .25, .5, .75, 1):
        point = snapshot(t, positions=positions())
        held = replace(point, entities=point.entities+("robots.robot",),
                       attachments=(AttachmentFact("robots.robot", "objects.pear"),))
        report = evaluator.update(held)
    pear = report["actions"]["fruit.pear.in_plate"]
    assert pear["score"] == 0


def test_interfruit_edges_use_whole_body_upward_order_not_a_low_isolated_part():
    lower_part, high_part = box_part(), box_part()
    high_part["vertices_m"] = [[x, y, z+.12] for x, y, z in high_part["vertices_m"]]
    evaluator = engine([lower_part, high_part])
    atoms = settle(evaluator, positions())
    assert atoms["fruit.banana.in_plate"]["score"] == 25
    # A low individual part must not override the graph's whole-body height
    # ordering. This is deliberately conservative for noncompact geometry.
    assert atoms["fruit.pear.in_plate"]["score"] == 0


def test_held_supporter_does_not_anchor_other_fruit_and_release_restarts_hold():
    evaluator = engine()
    for t in (0, .25, .5, .75, 1):
        point = snapshot(t, positions=positions())
        held = replace(point, entities=point.entities+("robots.robot",),
                       attachments=(AttachmentFact("robots.robot", "objects.banana"),))
        report = evaluator.update(held)
    assert report["actions"]["fruit.banana.in_plate"]["score"] == 0
    assert report["actions"]["fruit.pear.in_plate"]["score"] == 0
    for t in (1.25, 1.5, 1.75):
        report = evaluator.update(snapshot(t, positions=positions()))
        assert report["actions"]["fruit.pear.in_plate"]["score"] == 0
    report = evaluator.update(snapshot(2, positions=positions()))
    assert report["actions"]["fruit.banana.in_plate"]["score"] == 25
    assert report["actions"]["fruit.pear.in_plate"]["score"] == 25
