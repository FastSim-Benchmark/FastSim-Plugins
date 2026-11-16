"""File-checkpoint admission and exact suffix scheduling for static waits."""
import asyncio
from types import SimpleNamespace

import pytest
from fastsim.plugins import PluginContractError
from fastsim_plugin_mission_test_support.graphs import compile_recipe_graph

from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.control import ControlIdentity
from fastsim_plugin_mission.blueprint.runtime import BlueprintExecutionError, BlueprintRuntime
from fastsim_plugin_mission.plugin import MissionPlugin, _checkpoint_config
from fastsim_plugin_mission.simulation_wait import wait_simulation_duration
from tests.evaluation.test_scene import NotifyingScene, waiting_port
from tests.plugin.test_blueprint_plugin import _motion


def graph(**extra):
    first, last, done = _motion(), _motion(), _motion()
    first['next'] = {'success': ['wait_before']}
    last['next'] = {'success': ['wait_after']}
    return compile_recipe_graph({
        'schema': 'mission-blueprint/3', 'name': 'static-wait-checkpoint', 'entry': 'first',
        'first': first,
        'wait_before': {'kind': 'simulation_wait', 'duration_simulation_seconds': 30.,
                        'timeout_s': 60., 'next': {'success': ['last']}},
        'last': last,
        'wait_after': {'kind': 'simulation_wait', 'duration_simulation_seconds': 2.,
                       'timeout_s': 60., 'next': {'success': ['done']}},
        'done': done, **extra,
    })


def settings(tmp_path, **extra):
    return _checkpoint_config({'enabled': True, 'before_node': 'last',
                               'path': str(tmp_path/'last.fsc'), **extra})


def test_wait_chain_is_still_rejected_by_default(tmp_path):
    config = settings(tmp_path)
    assert config.allow_simulation_wait is False
    with pytest.raises(PluginContractError, match='stateless serial'):
        MissionPlugin._checkpoint_actions(SimpleNamespace(_checkpoint_config=config), admit_blueprint(graph()))


def test_opt_in_counts_only_actions_and_preserves_motion_prefix(tmp_path):
    task = admit_blueprint(graph())
    config = settings(tmp_path, allow_simulation_wait=True, additional=[
        {'before_node': 'done', 'path': str(tmp_path/'done.fsc')},
    ])
    boundaries = MissionPlugin._checkpoint_actions(SimpleNamespace(_checkpoint_config=config), task)
    assert [(b.before_node, ordinal) for b, ordinal in boundaries] == [('last', 2), ('done', 3)]
    count, selections = MissionPlugin._resume_prefix_state(task, boundaries[0][1], {})
    assert count == 1 and selections == {}


@pytest.mark.parametrize('value', [None, 0, 1, 'true', []])
def test_wait_opt_in_requires_an_exact_boolean(tmp_path, value):
    with pytest.raises(PluginContractError, match='allow_simulation_wait must be a boolean'):
        settings(tmp_path, allow_simulation_wait=value)


def test_wait_node_cannot_be_a_file_checkpoint_boundary(tmp_path):
    config = settings(tmp_path, allow_simulation_wait=True, before_node='wait_before')
    with pytest.raises(PluginContractError, match='exactly one Mission Action'):
        MissionPlugin._checkpoint_actions(SimpleNamespace(_checkpoint_config=config), admit_blueprint(graph()))


@pytest.mark.parametrize('extra', [
    {'inputs': {'target': {'type': 'number', 'default': 1}}},
    {'outputs': {'value': 1}},
])
def test_opt_in_does_not_admit_external_workflow_state(tmp_path, extra):
    config = settings(tmp_path, allow_simulation_wait=True)
    with pytest.raises(PluginContractError, match='stateless serial'):
        MissionPlugin._checkpoint_actions(SimpleNamespace(_checkpoint_config=config), admit_blueprint(graph(**extra)))


def test_resume_skips_prefix_wait_and_executes_original_suffix_wait():
    async def run():
        compiled = graph()
        scene = NotifyingScene()
        port = waiting_port(scene)
        called = []
        class Driver:
            def resources(self, node, config):
                return ()
            async def execute(self, node, config, invocation_id):
                called.append(node.id)
                if node.kind == 'simulation_wait':
                    return await wait_simulation_duration(
                        port, config['duration_simulation_seconds'], timeout_s=config['timeout_s'],
                    )
                return {}
        runtime = BlueprintRuntime(
            compiled, Driver(), ControlIdentity('run', 'mission', 'a'*64, compiled.digest, 'execution'),
        )
        runtime.resume_before_node('last', allow_simulation_wait=True)
        task = asyncio.create_task(runtime.run())
        await asyncio.wait_for(scene.notices.started.wait(), 1.)
        assert called == ['last', 'wait_after'] and not task.done()
        scene.notices.items.put_nowait(lambda: scene.advance(tick=210))
        assert (await asyncio.wait_for(task, 1.)).status == 'succeeded'
        assert called == ['last', 'wait_after', 'done']
        assert scene.notices.close_count == 1
    asyncio.run(run())


def test_runtime_default_and_wait_boundary_remain_rejected():
    compiled = graph()
    identity = ControlIdentity('run', 'mission', 'a'*64, compiled.digest, 'execution')
    for node, fields in [('last', {}), ('wait_before', {'allow_simulation_wait': True})]:
        runtime = BlueprintRuntime(compiled, object(), identity)
        with pytest.raises(BlueprintExecutionError, match='ready stateless serial'):
            runtime.resume_before_node(node, **fields)


@pytest.mark.parametrize('mutation', ['branch', 'cycle', 'state'])
def test_wait_opt_in_rejects_nonstatic_topology(tmp_path, mutation):
    from dataclasses import replace
    from types import MappingProxyType

    compiled = graph()
    from fastsim_plugin_mission.blueprint.model import BlueprintEdge

    if mutation == 'branch':
        compiled = replace(compiled, edges=(*compiled.edges, BlueprintEdge('extra', 'first', 'success', 'last')))
    elif mutation == 'cycle':
        compiled = replace(compiled, edges=(*compiled.edges, BlueprintEdge('back', 'done', 'success', 'first')))
    else:
        nodes = dict(compiled.nodes)
        nodes['last'] = replace(
            nodes['last'], config=MappingProxyType({**nodes['last'].config, 'ready_after': ('first',)}),
        )
        compiled = replace(compiled, nodes=MappingProxyType(nodes))
    config = settings(tmp_path, allow_simulation_wait=True)
    with pytest.raises(PluginContractError, match='stateless serial'):
        MissionPlugin._checkpoint_actions(SimpleNamespace(_checkpoint_config=config), admit_blueprint(compiled))


def test_wait_prefix_retains_attachment_selection(tmp_path):
    attach = {
        'kind': 'action',
        'action': {
            'name': 'attach', 'type': 'curobo_attachment', 'robot': 'arm',
            'motions': {'change': {
                'robot': 'robot', 'kind': 'curobo_attachment', 'solver_profile': 'arm_solver',
                'operation': 'attach', 'object': 'cube',
            }},
        },
        'next': {'success': ['wait_before']},
    }
    admitted = admit_blueprint(graph(first=attach))
    config = settings(tmp_path, allow_simulation_wait=True)
    boundary, ordinal = MissionPlugin._checkpoint_actions(SimpleNamespace(_checkpoint_config=config), admitted)[0]
    assert boundary.before_node == 'last' and ordinal == 2
    count, selected = MissionPlugin._resume_prefix_state(admitted, ordinal, {'cube': 'objects.cube'})
    assert count == 1
    assert selected['arm_solver'].object_entity_id == 'objects.cube'


def test_disabled_checkpoint_does_not_accept_wait_opt_in():
    with pytest.raises(PluginContractError, match='only enabled: false'):
        _checkpoint_config({'enabled': False, 'allow_simulation_wait': True})
