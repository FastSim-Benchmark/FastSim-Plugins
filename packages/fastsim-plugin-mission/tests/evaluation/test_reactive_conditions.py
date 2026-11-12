"""Pure condition algebra, reference frames and simulation-time semantics."""

import itertools
import math
from dataclasses import replace

import pytest

from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact
from fastsim_plugin_mission.reactive import Measurement, compile_condition
from fastsim_plugin_mission.reactive.conditions import Boolean, Predicate, Verdict


def state(tick, a=0.0, b=0.0, *, missing=False, xyz=(0.0, 0.0, 0.0), quat=(0.0, 0.0, 0.0, 1.0), time=None):
    evidence = EvidenceStamp("run", 1, tick, tick / 60 if time is None else time, tick + 1, 1, 1, "a" * 64, 1, 0)
    return EvaluationSnapshot(
        evidence,
        ("machine", "object", "reference"),
        (),
        (
            PoseFact("object", None, "world", xyz, quat, (0.0, 0.0, 0.0)),
            PoseFact(
                "reference", None, "world", (1.0, 0.0, 0.0), (0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)), (0.0, 0.0, 0.0)
            ),
        ),
        () if missing else (JointFact("machine", "a", a, "m"), JointFact("machine", "b", b, "m")),
        (),
    )


def joint(name="a", reference="absolute"):
    return dict(kind="joint", entity_id="machine", joint_id=name, unit="m", reference=reference)


def compare(threshold=1.0, name="a", reference="absolute", operator="gte"):
    return dict(kind="compare", measurement=joint(name, reference), operator=operator, threshold=threshold)


def values(condition, samples):
    return [condition.evaluate(s).value for s in samples]


@pytest.mark.parametrize("left,right", tuple(itertools.product((True, False, None), repeat=2)))
def test_three_valued_boolean_truth_tables(left, right):
    children = (Predicate(lambda _: Verdict(left)), Predicate(lambda _: Verdict(right)))
    both = Boolean("and", children).evaluate(state(0)).value
    either = Boolean("or", children).evaluate(state(0)).value
    assert both is (False if False in (left, right) else None if None in (left, right) else True)
    assert either is (True if True in (left, right) else None if None in (left, right) else False)


@pytest.mark.parametrize("value", (True, False, None))
def test_not_preserves_unknown(value):
    c = Boolean("not", (Predicate(lambda _: Verdict(value)),))
    assert c.evaluate(state(0)).value is (None if value is None else not value)


def test_missing_joint_does_not_satisfy_not_and_recovers():
    c = compile_condition(dict(kind="not", condition=compare()))
    assert values(c, [state(0, missing=True), state(1, 2), state(2, 0)]) == [None, False, True]


def test_absolute_and_moving_reference_position_regions():
    measurement = dict(kind="position", entity_id="object", reference_entity_id="reference")
    c = compile_condition(dict(kind="region", measurement=measurement, bounds=[-0.1, -0.1, -0.1, 0.1, 1.1, 0.1]))
    # Reference is rotated +90 degrees, so world delta (-1,0,0) is local (0,+1,0).
    assert c.evaluate(state(0)).value is True
    assert c.evaluate(state(1, xyz=(1.0, 2.0, 0.0))).value is False
    absolute = compile_condition(
        dict(kind="region", measurement=dict(kind="position", entity_id="object"), bounds=[0, 0, 0, 1, 1, 1])
    )
    assert values(absolute, [state(0), state(1, xyz=(2, 0, 0))]) == [True, False]


def test_relative_orientation_and_quaternion_sign_equivalence():
    m = dict(kind="orientation", entity_id="object", reference_entity_id="reference")
    c = compile_condition(
        dict(kind="orientation_near", measurement=m, target=[0, 0, -math.sqrt(0.5), math.sqrt(0.5)], tolerance=0.0001)
    )
    assert c.evaluate(state(0)).value is True
    same = compile_condition(
        dict(
            kind="orientation_near",
            measurement=dict(kind="orientation", entity_id="object"),
            target=[0, 0, 0, -1],
            tolerance=0,
        )
    )
    assert same.evaluate(state(0)).value is True


def test_initial_baseline_survives_reset_and_activation_baseline_is_recaptured():
    initial = Measurement(joint(reference="initial"), initial=state(0, 5))
    initial.activate(state(1, 7))
    assert initial.read(state(2, 8)).value == 3
    initial.reset()
    initial.activate(state(3, 10))
    assert initial.read(state(3, 10)).value == 5
    activation = Measurement(joint(reference="activation"))
    activation.activate(state(0, 5))
    assert activation.read(state(1, 8)).value == 3
    activation.reset()
    activation.activate(state(2, 10))
    assert activation.read(state(3, 11)).value == 1


def test_position_distance_and_near():
    c = compile_condition(
        dict(
            kind="compare",
            measurement=dict(kind="position", entity_id="object", reference="initial", axis="norm"),
            operator="gte",
            threshold=5,
        ),
        initial=state(0),
    )
    assert c.evaluate(state(1, xyz=(3.0, 4.0, 0.0))).value is True
    near = compile_condition(
        dict(kind="near", measurement=dict(kind="position", entity_id="object"), target=[1, 1, 1], tolerance=0.1)
    )
    assert near.evaluate(state(0, xyz=(1.0, 1.0, 1.0))).value is True


def test_sequence_activation_baseline_and_no_same_tick_cascade():
    c = compile_condition(dict(kind="sequence", children=[compare(), compare(2, "b", "activation")]))
    samples = [state(0, 0, 100), state(1, 1, 200), state(2, 1, 201), state(3, 1, 202)]
    assert values(c, samples) == [False, False, False, True]
    assert c.evaluate(state(4, 0, 0)).status == "completed"
    assert [h["sim_tick"] for h in c.last.details["history"]] == [1, 3]
    same = compile_condition(dict(kind="sequence", children=[compare(), compare()]))
    sample = state(0, 2)
    assert same.evaluate(sample).value is False
    assert same.evaluate(sample).value is False
    assert same.evaluate(state(1, 2)).value is True


def test_sequence_does_not_consume_event_before_activation():
    c = compile_condition(
        dict(kind="sequence", children=[compare(), dict(kind="edge", direction="rising", condition=compare(name="b"))])
    )
    assert values(c, [state(0, 0, 2), state(1, 2, 2), state(2, 2, 2), state(3, 2, 0), state(4, 2, 2)]) == [
        False,
        False,
        False,
        False,
        True,
    ]


def test_edge_requires_known_previous_state_and_invalidation_breaks_it():
    c = compile_condition(dict(kind="edge", direction="rising", condition=compare()))
    assert values(c, [state(0, 2), state(1, 0), state(2, 2), state(3, 2)]) == [False, False, True, False]
    c.invalidate()
    assert c.evaluate(state(4, 2)).value is False
    assert values(c, [state(5, missing=True), state(6, 2)]) == [None, False]


def test_hold_ticks_and_simulation_duration_do_not_count_repeated_reads():
    c = compile_condition(dict(kind="hold", condition=compare(), ticks=3, duration_s=2 / 60))
    s = state(0, 2)
    assert c.evaluate(s).value is False
    assert c.evaluate(s).value is False
    assert values(c, [state(1, 2), state(2, 2)]) == [False, True]
    assert c.evaluate(state(4, 2)).value is False  # missing tick breaks continuity
    assert c.evaluate(state(5, missing=True)).value is None
    assert c.evaluate(state(6, 2)).value is False


def test_hysteresis_retains_state_between_thresholds_and_overlap_is_unknown():
    c = compile_condition(dict(kind="hysteresis", enter=compare(2), leave=compare(1, operator="lte")))
    assert values(
        c, [state(0, 0), state(1, 3), state(2, 1.5), state(3, missing=True), state(4, 1.5), state(5, 0.5)]
    ) == [False, True, True, None, True, False]
    bad = compile_condition(dict(kind="hysteresis", enter=compare(1), leave=compare(2, operator="lte")))
    assert bad.evaluate(state(0, 1.5)).value is None


def test_rebound_and_reset():
    c = compile_condition(
        dict(kind="rebound", measurement=joint(reference="initial"), peak_threshold=2, rebound_threshold=0.5),
        initial=state(0, 10),
    )
    assert values(c, [state(1, 10), state(2, 13), state(3, 12.8), state(4, 12)]) == [False, False, False, True]
    c.reset()
    assert c.evaluate(state(5, 11)).value is False


def test_stability_window_restarts_after_movement_or_unknown():
    c = compile_condition(dict(kind="stable", measurement=joint(), tolerance=0.1, duration_s=1, max_gap_s=2))
    assert values(
        c, [state(0, 0, time=0), state(1, 0.05, time=0.5), state(2, 0.09, time=1), state(3, 1, time=1.1)]
    ) == [False, False, True, False]
    c.invalidate()
    assert c.evaluate(state(4, 1, time=2)).value is False


def test_guard_resets_sequence_instead_of_preserving_partial_progress():
    c = compile_condition(
        dict(kind="guard", guard=compare(name="b"), condition=dict(kind="sequence", children=[compare(), compare()]))
    )
    assert values(c, [state(0, 2, 2), state(1, 2, 0), state(2, 2, 2), state(3, 2, 2)]) == [False, False, False, True]


def test_latch_and_event_count_window():
    latch = compile_condition(dict(kind="latch", condition=compare()))
    assert values(latch, [state(0, 0), state(1, 2), state(2, 0)]) == [False, True, True]
    count = compile_condition(dict(kind="count", condition=compare(), count=2, window_s=1))
    assert values(count, [state(0, 0), state(1, 2), state(2, 2), state(3, 0), state(4, 2)]) == [False] * 4 + [True]
    assert count.evaluate(state(5, 0, time=2)).value is False


def test_stage_and_global_timeouts_and_completion_lock():
    c = compile_condition(dict(kind="sequence", timeout_s=1, children=[compare(), compare(name="b", threshold=2)]))
    assert c.evaluate(state(0, 0, time=0)).value is False
    assert c.evaluate(state(1, 2, time=0.5)).value is False
    assert c.evaluate(state(2, 2, time=1.1)).status == "timed_out"
    c.reset()
    assert c.evaluate(state(3, 2, 3, time=2)).value is False
    assert c.evaluate(state(4, 2, 3, time=2.5)).value is True
    assert c.evaluate(state(5, time=10)).value is True


@pytest.mark.parametrize(
    "document",
    [
        dict(kind="and", children=[]),
        dict(kind="not", condition=compare(), extra=True),
        dict(kind="compare", measurement=joint(), operator="eval", threshold=0),
        dict(kind="compare", measurement=joint(), operator="gt", threshold=float("nan")),
        dict(kind="region", measurement=joint(), bounds=[0, 0, 0, 1, 1, 1]),
        dict(kind="range", measurement=joint(), bounds=[2, 1]),
        dict(kind="near", measurement=joint(), target=[1, 2, 3], tolerance=1),
        dict(
            kind="orientation_near",
            measurement=dict(kind="orientation", entity_id="object"),
            target=[0, 0, 0, 2],
            tolerance=1,
        ),
        dict(kind="hold", condition=compare(), ticks=True),
        dict(kind="count", condition=compare(), count=0, window_s=1),
        dict(kind="unknown"),
    ],
)
def test_invalid_conditions_fail_at_compile_time(document):
    with pytest.raises(ValueError):
        compile_condition(document)


def test_recursive_and_excessively_large_conditions_are_bounded():
    recursive = dict(kind="not")
    recursive["condition"] = recursive
    with pytest.raises(ValueError, match="budget"):
        compile_condition(recursive)
    with pytest.raises(ValueError):
        compile_condition(dict(kind="and", children=[compare()] * 129))


def test_world_frame_and_missing_reference_are_unknown():
    c = compile_condition(
        dict(kind="region", measurement=dict(kind="position", entity_id="object"), bounds=[0, 0, 0, 1, 1, 1])
    )
    s = state(0)
    invalid = replace(s, poses=(replace(s.poses[0], frame_id="local"), s.poses[1]))
    assert c.evaluate(invalid).value is None


def test_sequence_new_edge_uses_state_at_activation_as_baseline():
    c = compile_condition(
        dict(kind="sequence", children=[compare(), dict(kind="edge", direction="rising", condition=compare(name="b"))])
    )
    assert values(c, [state(0, 0, 0), state(1, 2, 0), state(2, 2, 2)]) == [False, False, True]


def test_derived_overflow_remains_unknown_under_not():
    c = compile_condition(
        dict(
            kind="not",
            condition=dict(
                kind="compare",
                measurement=dict(kind="position", entity_id="object", axis="norm"),
                operator="gt",
                threshold=1,
            ),
        )
    )
    assert c.evaluate(state(0, xyz=(1.7e308, 1.7e308, 1.7e308))).value is None


def test_verdict_evidence_is_detached_and_immutable():
    details = {"nested": {"value": 1}}
    result = Verdict(True, details=details)
    details["nested"]["value"] = 2
    assert result.details["nested"]["value"] == 1
    with pytest.raises(TypeError):
        result.details["nested"]["value"] = 3
