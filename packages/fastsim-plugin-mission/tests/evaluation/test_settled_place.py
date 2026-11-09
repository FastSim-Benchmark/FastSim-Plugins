"""Derived release waypoints must not reject a physically settled placement."""
from dataclasses import replace
from types import SimpleNamespace as NS
import pytest
from test_place_completion import snap
from place_surface_fixtures import surface_fact
from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.place_completion import default_rule
from fastsim_plugin_mission.evaluation.placement_policy import ROOT_DISTANCE_POLICY, SETTLED_POSITION_POLICY


def setup(*, derived=True, policy=None):
    atom = dict(id='place', kind='place', object_entity_id='box', robot_entity_id='robot',
        gripper_owner_link='tcp', release_joint='jaw', release_position_m=0.,
        gripper_attempt=dict(joint='jaw', ordinal=1, open_position_m=0., close_position_m=-.02, tolerance_m=.005),
        goal_xyz_m=[0, 0, .12], goal_quat_xyzw=[0, 0, 0, 1],
        support_surface=dict(support_entity_id='table', binding_source='explicit_evaluation_binding', threshold_m=.005),
        completion_rule=default_rule())
    if derived:
        atom['goal_provenance'] = dict(derived=True, method='source_urdf_fk_and_rigid_grasp')
    if policy:
        atom['placement_policy'] = policy
    spec = compile_spec(dict(evaluation=dict(atomic_tasks=[atom])), sample_id='generic-settled-test', duration_s=80)
    catalog = NS(links=(NS(entity_id='robot', link_id='tcp', authored_name='tcp'),),
        articulations=(NS(entity_id='robot', joints=(NS(authored_name='jaw', joint_id='joint', position_unit='m'),)),))
    return spec, AtomicEvaluator(spec, catalog)


def run(engine, *, x=0., gap=.003, held=False, receiver='table', missing=False):
    for t in [0., .2, .4, .6, .8, 1., 1.2, 1.4, 1.6, 1.75]:
        s = snap(t, joint=-.02 if held or t < 1. else 0., x=x)
        if receiver not in s.entities:
            s = replace(s, entities=s.entities + (receiver,))
        facts = () if missing else (surface_fact(s.evidence, 'place', 'box', receiver, gap_m=gap),)
        result = engine.update(replace(s, surface_evidence=facts))
        if t < 1.75:
            assert result['actions']['place']['status'] != 'completed'
    return result['actions']['place']


def test_derived_release_height_uses_verified_support_and_full_release_hold():
    spec, engine = setup()
    assert spec['atoms'][0]['placement_policy'] == SETTLED_POSITION_POLICY
    result = run(engine)
    assert result['status'] == 'completed' and result['score'] == 100


@pytest.mark.parametrize('kwargs', [dict(held=True), dict(gap=.02), dict(x=.101), dict(receiver='wrong'), dict(missing=True)])
def test_settled_placement_does_not_bypass_other_admission(kwargs):
    _, engine = setup()
    assert run(engine, **kwargs)['status'] != 'completed'


@pytest.mark.parametrize('x,score', [(.04, 100), (.07, 80), (.09, 60)])
def test_same_distance_tiers_apply_after_grounding(x, score):
    _, engine = setup()
    result = run(engine, x=x)
    assert result['status'] == 'completed' and result['score'] == score


@pytest.mark.parametrize('kwargs', [dict(derived=False), dict(policy=ROOT_DISTANCE_POLICY)])
def test_explicit_resting_goals_and_historical_policy_keep_xyz_distance(kwargs):
    spec, engine = setup(**kwargs)
    assert spec['atoms'][0]['placement_policy'] == ROOT_DISTANCE_POLICY
    assert run(engine)['status'] != 'completed'


def test_explicit_settled_policy_requires_derived_provenance():
    with pytest.raises(ValueError, match='derived release goal'):
        setup(derived=False, policy=SETTLED_POSITION_POLICY)
