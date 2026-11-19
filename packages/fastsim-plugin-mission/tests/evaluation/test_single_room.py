from dataclasses import replace
import math

import pytest

from fastsim_plugin_mission.evaluation import EvaluationProgram, JointFact, evaluate_metric
from fastsim_plugin_mission.evaluation.single_room import ATOM_IDS, configure_source, finish_spec, relations
from fastsim_plugin_mission.evaluation.time_budget import evaluation_deadline_s, simulation_terminal_status

from test_metrics import snapshot


@pytest.mark.parametrize(('angle_deg', 'passes'), [(0, False), (-19.99, False), (-20, False),
                                                    (-20.01, True), (-90, True)])
def test_microwave_open_uses_directed_strict_boundary(angle_deg, passes):
    nodes = dict.fromkeys(('open-microwave', 'initialize-both-arm-hold', 'reposition-for-close',
                           'regrasp-open-door', 'close-microwave', 'release-after-close',
                           'withdraw-left-after-release-after-close'))
    closed = dict(kind='joint_error', entity_id='robot', joint_id='hinge', unit='rad', target=0, tolerance=.01)
    source = dict(scenario=dict(behavior=dict(task=nodes), scene={},
                                evaluation=dict(metrics=dict(microwave_door_closed=closed))))
    configure_source(source, '2d')
    opening, closing = source['evaluation']['semantic_tasks']
    assert opening['hold_s'] == 0 and closing['hold_s'] == .5
    assert closing['metrics']['close_door'] == closed
    assert 'open_microwave' not in relations('2d')['activations']
    evidence = replace(snapshot(), joints=(JointFact('robot', 'hinge', math.radians(angle_deg), 'rad'),))
    program = EvaluationProgram.from_document(dict(schema='mission-evaluation/2', metrics=opening['metrics']))
    assert evaluate_metric(program, 'open_door', evidence).passed is passes


@pytest.mark.parametrize(('task', 'duration', 'cap'), [('2a', 540, 300), ('2d', 360, 360), ('2e', 540, 540),
                                                      ('2e', 100, 540)])
def test_deadline_uses_profile_without_changing_default(task, duration, cap):
    kinds = ('grasp', 'navigation', 'place', 'coffee', 'grasp', 'navigation', 'place')
    spec = dict(atoms=[dict(id=key, kind=kind, robot_entity_id='robot', grasp_rule={'minimum_lift_m': .01}) for key, kind in zip(ATOM_IDS[task], kinds)],
                expected_duration_s=duration, provenance={})
    assert evaluation_deadline_s(spec) == min(duration, 300)
    spec = finish_spec(spec, task)
    assert evaluation_deadline_s(spec) == min(duration, cap)
    assert spec['max_sim_duration_s'] == cap
    assert simulation_terminal_status(spec, min(duration, cap) - .01) is None
    assert simulation_terminal_status(spec, min(duration, cap)) == (
        'simulation_time_limit' if duration >= cap else 'simulation_budget_exhausted')
