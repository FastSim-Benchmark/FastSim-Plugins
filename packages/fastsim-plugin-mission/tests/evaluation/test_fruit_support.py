"""Plate-connected stacks, contact jitter and physical support loss."""

from copy import deepcopy
from types import SimpleNamespace

import numpy as np

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.fruit import compile_fruit_spec
from test_fruit_containment import geometry, snapshot, source


def box_part(x=0., y=0.):
    vertices = [[a+x, b+y, z] for a in (-.02, .02) for b in (-.02, .02) for z in (0, .04)]
    faces = [[0, 1, 3], [0, 3, 2], [4, 6, 7], [4, 7, 5], [0, 4, 5], [0, 5, 1],
             [2, 3, 7], [2, 7, 6], [0, 2, 6], [0, 6, 4], [1, 5, 7], [1, 7, 3]]
    return dict(vertices_m=vertices, triangles=faces, provenance=dict(prim_path="/Body"))


def engine(parts=None):
    values = geometry()
    for fruit in values["fruits"].values():
        fruit["support_parts"] = [box_part()]
    if parts:
        values["fruits"]["objects.banana"]["support_parts"] = parts
        vertices = np.concatenate([p["vertices_m"] for p in parts])
        values["fruits"]["objects.banana"]["collision_vertices_m"] = vertices.tolist()
    spec = compile_fruit_spec(source(), sample_id="support", duration_s=300, identity={}, geometry_inputs=values)
    return AtomicEvaluator(spec, SimpleNamespace(links=(), articulations=()))


def positions(**updates):
    return dict(dict(apple=(.10, .10, .02), banana=(0, 0, .02),
                     pear=(0, 0, .06), lemon=(-.10, -.10, .12)), **updates)


def settle(evaluator, xyz, start=0):
    for t in np.arange(start, start+1.001, .25):
        point = evaluator.update(snapshot(float(t), positions=xyz))
    return point["actions"]


def test_stack_connected_to_plate_passes_but_floating_fruit_does_not():
    atoms = settle(engine(), positions())
    pear = atoms["fruit.pear.in_plate"]
    assert pear["score"] == 25
    assert pear["metrics"]["support_mode"] == "stacked_fruit"
    assert pear["metrics"]["support_path"] == ["objects.plate", "objects.banana", "objects.pear"]
    assert pear["metrics"]["support_contact"]["contact_force_measured"] is False
    assert atoms["fruit.lemon.in_plate"]["score"] == 0


def test_unanchored_floating_stack_and_same_height_side_touch_cannot_support():
    for xyz in (positions(banana=(0, 0, .12), pear=(0, 0, .16)),
                positions(banana=(0, 0, .02), pear=(.04, 0, .04))):
        atoms = settle(engine(), xyz)
        assert atoms["fruit.pear.in_plate"]["score"] == 0


def test_independent_banana_parts_do_not_fill_the_gap_between_them():
    evaluator = engine([box_part(x=-.06), box_part(x=.06)])
    atoms = settle(evaluator, positions())
    assert atoms["fruit.banana.in_plate"]["score"] == 25
    assert atoms["fruit.pear.in_plate"]["score"] == 0


def test_supporter_removed_or_stack_leaves_plate_revokes_and_reentry_restarts():
    for xyz in (positions(banana=(.4, 0, .02)), positions(pear=(.19, 0, .06))):
        evaluator = engine()
        assert settle(evaluator, positions())["fruit.pear.in_plate"]["score"] == 25
        p = evaluator.update(snapshot(1.25, positions=xyz))
        assert p["actions"]["fruit.pear.in_plate"]["score"] == 0
        evaluator.update(snapshot(1.5, positions=positions()))
        assert evaluator.update(snapshot(1.75, positions=positions()))["actions"]["fruit.pear.in_plate"]["score"] == 0


def test_direct_support_hysteresis_keeps_stability_but_real_exit_revokes():
    evaluator = engine()
    xyz = positions(pear=(-.1, .1, .02))
    assert settle(evaluator, xyz)["fruit.banana.in_plate"]["score"] == 25
    for t, gap in ((1.25, -.0051), (1.5, -.0079), (1.75, -.0049), (2., -.006)):
        point = evaluator.update(snapshot(t, positions=positions(banana=(0, 0, .02+gap), pear=(-.1, .1, .02))))
        row = point["actions"]["fruit.banana.in_plate"]
        assert row["score"] == 25 and row["metrics"]["stable_s"] >= 1.
        assert row["metrics"]["active_support_gap_min_m"] == -.010
    row = evaluator.update(snapshot(2.25, positions=positions(banana=(0, 0, .009), pear=(-.1, .1, .02))))["actions"]["fruit.banana.in_plate"]
    assert row["score"] == 0
    # A fresh object does not enter using the more permissive retention band.
    fresh = engine()
    assert settle(fresh, positions(banana=(0, 0, .012), pear=(-.1, .1, .02)))["fruit.banana.in_plate"]["score"] == 0


def test_evidence_gap_resets_retention_and_legacy_rules_keep_their_old_threshold():
    evaluator = engine()
    settle(evaluator, positions(pear=(-.1, .1, .02)))
    point = evaluator.update(snapshot(2., positions=positions(banana=(0, 0, .012), pear=(-.1, .1, .02))))
    assert point["actions"]["fruit.banana.in_plate"]["metrics"]["inside"] is False
    assert point["actions"]["fruit.banana.in_plate"]["score"] is None  # A real evidence gap remains unknown.
    spec = deepcopy(evaluator.spec)
    for atom in spec["atoms"]:
        for key in ("support_policy", "support_exit_gap_min_m", "support_exit_gap_max_m",
                    "interfruit_gap_min_m", "interfruit_gap_max_m"):
            atom["rule"].pop(key)
    legacy = AtomicEvaluator(spec, SimpleNamespace(links=(), articulations=()))
    assert settle(legacy, positions())["fruit.pear.in_plate"]["score"] == 0
