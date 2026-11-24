"""Lower the 3b/3e production source behaviors to seven physical atoms."""
from copy import deepcopy

from .atomic_spec import compile_spec
from .coffee import BUTTON_ONLY, compile_cup_region
from .container_place import POLICY
from .cross_room_receivers import compile_receiving_regions
from .native_binding import semantic_inputs
from .relationships import SCHEMA
from .source_actions import articulated_references


_DISHES = ("pick_dirty_plate_rim", "navigate-0", "place_plate_rack_slot", "navigate-1",
           "pick_dirty_cup_handle", "navigate-2", "place_cup_filter_basket")
_COFFEE = ("move-to-mug-grasp", "navigate-to-coffee-workstation", "open-right-gripper-after-place",
           "receive_coffee", "regrasp-coffee-cup", "navigate-to-final-workstation", "open-right-gripper-after-return")
_COFFEE_BUTTON = ("close-left-gripper-for-button", "approach-coffee-button", "prepress-coffee-button",
                  "press-coffee-button", "withdraw-left-hand-from-button", "restore-left-arm-after-button",
                  "open-left-empty-gripper", "stabilize-left-open-margin")


def _coffee_profile(raw, source, project, asset_library):
    (rule,) = raw['plugins']['coffee_environment']['config']['rules']
    trigger = rule['condition']['enter']
    if trigger['kind'] != 'joint_position':
        raise ValueError('Cross-room coffee requires a source button joint')
    scene = raw['scenario']['scene']
    cup = 'objects.mug'
    nodes = raw['scenario']['behavior']['task']
    semantic = dict(id=_COFFEE[3], kind='coffee', label='按键接咖啡', entity_id=trigger['entity_id'],
                    joint_id=trigger['joint_id'], object_entity_id=cup, fluid_entity_id=rule['action']['request']['fluid_id'],
                    press_threshold_m=trigger['threshold'], press_direction=trigger['direction'],
                    coffee_completion_policy=BUTTON_ONLY,
                    plateau_hold_s=1., min_growth_particles=1, source_nodes=list(_COFFEE_BUTTON),
                    cup_region=compile_cup_region(raw, project=project, source_path=source,
                                                   cup_entity_id=cup, asset_library=asset_library))
    handled = {*_COFFEE_BUTTON, 'move-cup-inward-before-lowering', 'move-cup-above-coffee-tray',
               'lower-cup-onto-coffee-tray', 'approach-coffee-cup-handle', 'regrasp-coffee-cup'}
    auxiliary = [key for key, node in nodes.items()
                 if isinstance(node, dict) and node.get('kind') == 'action' and key not in handled
                 and articulated_references(node.get('action', {}), set(scene.get('articulations', {})))]
    return dict(semantic_tasks=[semantic], auxiliary_nodes=auxiliary,
                gripper_bindings=[dict(robot='g2', ee='right_gripper_center', joint='op3_e_r_joint1', open_position_m=-.0001)],
                place_supports={_COFFEE[2]: dict(support_entity_id=trigger['entity_id'],
                    support_link_id='CoffeeMachine003_Body', threshold_m=.005, binding_source='source_object_link_tray_target'),
                    _COFFEE[6]: dict(support_entity_id='environment', threshold_m=.005,
                                    binding_source='source_return_table_world_target')})


def _bind_dishes(atoms, raw, source, project):
    table = {atom['id']: atom for atom in atoms}
    table[_DISHES[0]]['grasp_rule'].update(minimum_lift_m=.03, tau_s=1., stability_duration_s=.75)
    table[_DISHES[4]]['grasp_rule'].update(minimum_lift_m=.02, tau_s=.05, stability_duration_s=.20)
    for key, region in compile_receiving_regions(raw, atoms, source=source, project=project).items():
        atom = table[key]
        atom.pop('support_surface', None)
        if key == _DISHES[2]:
            region['receiving_floor_policy'] = 'open_wire_rack_root_height/1'
            region['provenance']['receiver_type'] = 'open_wire_rack'
        atom.update(placement_policy=POLICY, goal_reference_entity_id=region['target_entity_id'], container_region=region)
    return {
        _DISHES[1]: dict(all_of=[], payload_grasp=_DISHES[0], require_reentry=True),
        _DISHES[3]: dict(all_of=[_DISHES[1]], require_reentry=True),
        _DISHES[5]: dict(all_of=[_DISHES[3]], payload_grasp=_DISHES[4], require_reentry=True),
    }


def compile_cross_room(raw, profile, *, source, project, sample_id, source_uri, duration_s,
                       asset_library=None, source_resource_base=None):
    if profile not in ('3b', '3e'):
        raise ValueError(f'Unknown cross-room evaluation profile {profile!r}')
    prepared = deepcopy(raw)
    if profile == '3e':
        prepared['evaluation'] = _coffee_profile(prepared, source, project, asset_library)
    robots, read_goal, resources = semantic_inputs(prepared, project, {}, source_path=source,
        asset_library=asset_library, source_resource_base=source_resource_base)
    compile_options = dict(sample_id=sample_id, duration_s=duration_s, source_uri=source_uri,
                           robot_manifests=robots, read_goal=read_goal)
    source_spec = compile_spec(prepared, **compile_options)
    by_id = {atom['id']: atom for atom in source_spec['atoms']}
    required = _DISHES if profile == '3b' else _COFFEE
    expected = set(required) if profile == '3b' else {*required, 'navigate-through-kitchen-doorway'}
    if set(by_id) != expected:
        raise ValueError(f'{profile} source graph differs from the expected atoms: {sorted(by_id)}')
    atoms = [by_id[key] for key in required]
    if profile == '3b':
        gates = _bind_dishes(atoms, prepared, source, project)
    else:
        gates = {key: dict(all_of=[required[i-1]]) for i, key in enumerate(required) if i}
        for i in (1, 5):
            gates[required[i]].update(payload_grasp=required[i-1], require_reentry=True)
    prepared['evaluation'] = dict(atomic_tasks=atoms, relationships=dict(schema=SCHEMA, activations=gates))
    spec = compile_spec(prepared, **compile_options)
    spec['provenance']['cross_room_profile'] = profile
    return spec, resources
