"""Source-count equal shares preserve physical completion and legacy reports."""

from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace

import pytest
from test_fruit_containment import geometry, source

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.batch_statistics import aggregate
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact


def inputs(count):
    names = ["apple", "banana", "lemon", "pear"][:count]
    names += ["fruit_"+str(i) for i in range(len(names), count)]
    document, values = source(), geometry()
    document["scenario"]["scene"]["objects"] = {name: dict(use="object://test/fruit-"+name) for name in names}
    document["scenario"]["scene"]["objects"]["plate"] = dict(use="object://test/plate")
    prototype = values["fruits"]["objects.apple"]
    values["fruits"] = {"objects."+name: deepcopy(prototype) for name in names}
    return document, values


def specification(count=3, *, sample_id="three", duration=1):
    document, values = inputs(count)
    return compile_spec(document, sample_id=sample_id, duration_s=duration, geometry_inputs=values)


def observation(spec, time_s, passed, *, positions=None):
    entities = spec["fruit_score_contract"]["source_entities"] if spec.get("fruit_score_contract") else [
        a["object_entity_id"] for a in spec["atoms"]]
    points = [PoseFact("objects.plate", None, "world", (0,0,0), (0,0,0,1), (0,0,0))]
    for i, entity in enumerate(entities):
        xyz = ((i % 3-1)*.1, (i//3-1)*.1, .02) if i < passed else (.5+i*.1, 0, .02)
        if positions and entity in positions:
            xyz = positions[entity]
        points.append(PoseFact(entity, None, "world", xyz, (0,0,0,1), (0,0,0)))
    stamp = EvidenceStamp("dynamic-fruit",1,round(time_s*60),time_s,round(time_s*60)+1,1,1,"a"*64,1,0)
    return EvaluationSnapshot(stamp, ("objects.plate", *entities), (), tuple(points), (), ())


def evaluator(spec):
    return AtomicEvaluator(spec, SimpleNamespace(links=(), articulations=()))


def settle(engine, spec, passed, **kwargs):
    for time_s in (0, .25, .5, .75, 1):
        engine.update(observation(spec,time_s,passed,**kwargs))
    return engine.report(dict(status="simulation_budget_exhausted",sim_duration_s=1))


@pytest.mark.parametrize("passed", range(4))
def test_three_fruits_score_unrounded_equal_shares_and_only_all_three_complete(passed):
    spec = specification()
    result = settle(evaluator(spec), spec, passed)
    assert spec["atomic_task_count"] == 3 and spec["source_action_audit"]["task_kind_counts"] == {"containment":3}
    assert spec["fruit_score_contract"]["source_entities"] == ["objects.apple","objects.banana","objects.lemon"]
    assert all(a["score_fraction"] == dict(numerator=100,denominator=3) for a in spec["atoms"])
    assert result["validity"] == "valid" and result["total_score"] == 100.*passed/3
    assert result["success"] is (passed == 3)
    assert sum(a["score"] == 100./3 for a in result["actions"].values()) == passed
    assert all(a["max_score"] == 100./3 for a in result["actions"].values())
    assert result["fruit_score_contract"] == spec["fruit_score_contract"]


@pytest.mark.parametrize("count", [1,2,3,4,7])
def test_full_source_set_is_exactly_one_hundred_for_arbitrary_supported_counts(count):
    spec = specification(count)
    result = settle(evaluator(spec),spec,count)
    assert result["total_score"] == 100.0 and result["success"] is True


@pytest.mark.parametrize("parser", ["fruit_plate_containment/1","fruit_plate_containment/2"])
def test_historical_four_fruit_frozen_specs_retain_twenty_five_and_current_state_scoring(parser):
    spec = specification(4)
    spec["parser"] = parser
    spec.pop("fruit_score_contract")
    for atom in spec["atoms"]:
        atom.pop("score_fraction")
    result = settle(evaluator(spec),spec,3)
    assert result["total_score"] == 75 and result["success"] is False
    assert all(a["max_score"] == 25 for a in result["actions"].values())
    assert result["fruit_score_contract"] is None


def test_exit_revokes_one_third_and_controller_failure_preserves_only_current_two_thirds():
    spec = specification(duration=300)
    engine = evaluator(spec)
    for t in (0,.25,.5,.75,1):
        engine.update(observation(spec,t,3))
    assert engine.report()["provisional_score"] == 100
    live = engine.update(observation(spec,1.25,2))
    assert live["provisional_score"] == 200./3 and not live["task_completion_satisfied"]
    final = engine.report(dict(status="failed",sim_duration_s=1.25,controller_failure=dict(kind="ik_rejection")))
    assert final["total_score"] == 200./3 and final["success"] is False
    assert [a["score"] for a in final["actions"].values()] == [100./3,100./3,0]


def test_dynamic_count_keeps_short_stability_missing_evidence_and_stack_support_rules():
    spec = specification()
    engine = evaluator(spec)
    for time_s in (0,.25,.5):
        assert engine.update(observation(spec,time_s,3))["provisional_score"] == 0
    assert engine.update(observation(spec,.75,3))["provisional_score"] == 100
    unknown = evaluator(spec)
    point = observation(spec,0,3)
    unknown.update(replace(point,poses=point.poses[1:]))
    for time_s in (.25,.5,.75,1):
        unknown.update(observation(spec,time_s,3))
    result = unknown.report(dict(status="simulation_budget_exhausted",sim_duration_s=1))
    assert result["validity"] == "invalid" and result["total_score"] is None
    stacked = evaluator(spec)
    result = settle(stacked,spec,3,positions={"objects.apple":(.1,.1,.02),
        "objects.banana":(0,0,.02),"objects.lemon":(0,0,.06)})
    assert result["total_score"] == 100
    assert result["actions"]["fruit.lemon.in_plate"]["metrics"]["support_mode"] == "stacked_fruit"


@pytest.mark.parametrize("mutation", ["missing_geometry","extra_geometry","no_source","no_fruits","unknown_plate"])
def test_source_roster_and_geometry_must_match_exactly(mutation):
    document, values = inputs(3)
    if mutation == "missing_geometry":
        values["fruits"].pop("objects.apple")
    elif mutation == "extra_geometry":
        values["fruits"]["objects.pear"] = deepcopy(values["fruits"]["objects.apple"])
    elif mutation == "no_source":
        document["scenario"]["scene"]["objects"] = {}
    elif mutation == "no_fruits":
        document["scenario"]["scene"]["objects"] = dict(plate={})
        values["fruits"] = {}
    else:
        values["plate"]["entity_id"] = "objects.other_plate"
    with pytest.raises(ValueError,match=r"source|fruit|Fruit"):
        compile_spec(document,sample_id="bad",duration_s=1,geometry_inputs=values)


@pytest.mark.parametrize("field,value", [("fruit_count",4),("fruit_count",True),("points_per_fruit",33.3),
    ("total_score",99.9),("source_entities",["objects.apple"]),("policy","rounded_shares")])
def test_tampered_dynamic_score_contract_is_rejected(field,value):
    spec = specification()
    spec["fruit_score_contract"][field] = value
    with pytest.raises(ValueError,match="contract"):
        evaluator(spec)


def test_mixed_cardinality_is_rejected_before_combining_atom_statistics():
    specs = {"three":specification(3),"four":specification(4,sample_id="four")}
    with pytest.raises(ValueError,match="Fruit counts differ"):
        aggregate([dict(sample_id=key) for key in specs],specs,[])


def test_summary_and_human_report_show_one_decimal_but_keep_exact_scores(tmp_path,monkeypatch):
    from fastsim_plugin_mission.evaluation import report

    spec = specification()
    result = settle(evaluator(spec),spec,3)
    result["episode_id"] = 1
    summary = aggregate([dict(sample_id="three")],dict(three=spec),[result])
    monkeypatch.setattr(report,"export_image",lambda *args:None)
    report.export_report(tmp_path,summary,dict(specs=dict(three=spec)))
    text = (tmp_path/"report.md").read_text()
    assert "3个源水果" in text and "每个33.3分" in text and "33.3 + 33.3 + 33.3" in text
    assert "25分" not in text and "四个" not in text and "100.00" in text
    assert summary["fruit_count_by_sample"] == dict(three=3)
    assert summary["fruit_score_contract_by_sample"]["three"] == spec["fruit_score_contract"]
    assert summary["mean_score"] == 100 and summary["success_rate"] == 1
