"""Source bindings for the versioned 2a through 2e scoring profiles."""

from copy import deepcopy
import math

from .source_actions import articulated_references

PROFILE_VERSION = 'single-room/1'
ATOM_IDS = {
    '2a': ('pick_cup_handle', 'place_cup_upper_right-navigate', 'place_cup_upper_right',
           'pick_cup_2_handle-navigate', 'pick_cup_2_handle', 'place_cup_2_table_center-navigate',
           'place_cup_2_table_center'),
    '2b': ('navigate-plate-counter', 'pick_dirty_plate_rim', 'place_plate_rack_slot', 'navigate-1',
           'pick_dirty_cup_handle', 'navigate-2', 'place_cup_filter_basket'),
    '2c': ('grasp_beverage', 'carry_to_opening', 'open_refrigerator', 'carry_to_placement',
           'place_beverage', 'navigate_to_closing', 'close_refrigerator'),
    '2d': ('grasp_beverage', 'carry_to_microwave', 'open_microwave', 'place_beverage', 'close_microwave'),
    '2e': ('move-to-mug-grasp', 'navigate-straight-to-coffee-workstation', 'open-right-gripper-after-place',
           'receive_coffee', 'regrasp-coffee-cup', 'navigate-straight-to-return-workstation',
           'open-right-gripper-after-return'),
}
MODEL_PROFILES = {'2a-model': '2a', '2b-model': '2b'}
LONG_BUDGETS_S = {'2c': 360.0, '2d': 360.0, '2e': 540.0}


def relations(task):
    if task == '2a-model':
        return dict(schema='mission-evaluation-relations/1', parallel_pick_place=[
            dict(grasp='pick_cup_handle', carry='place_cup_upper_right-navigate',
                 place='place_cup_upper_right'),
            dict(approach='pick_cup_2_handle-navigate', grasp='pick_cup_2_handle',
                 carry='place_cup_2_table_center-navigate', place='place_cup_2_table_center',
                 approach_require_reentry=True),
        ])
    ids = ATOM_IDS[MODEL_PROFILES.get(task, task)]
    if task == '2a':
        gates = {
            ids[1]: dict(all_of=[], payload_grasp=ids[0], require_reentry=True),
            ids[3]: dict(all_of=[ids[1]], require_reentry=True),
            ids[5]: dict(all_of=[ids[3]], payload_grasp=ids[4], require_reentry=True),
        }
    elif task == '2b':
        gates = {
            ids[3]: dict(all_of=[ids[0]], require_reentry=True),
            ids[5]: dict(all_of=[ids[3]], payload_grasp=ids[4], require_reentry=True),
        }
    elif task == '2c':
        gates = {
            ids[1]: dict(all_of=[], payload_grasp=ids[0], require_reentry=True),
            ids[3]: dict(all_of=[ids[2]], payload_grasp=ids[0], require_reentry=True),
            ids[4]: dict(all_of=[ids[2], ids[0]]),
            ids[5]: dict(all_of=[ids[3]], require_reentry=True),
            ids[6]: dict(all_of=[ids[2], ids[5]]),
        }
    else:
        gates = {key: dict(all_of=[ids[index - 1]]) for index, key in enumerate(ids) if index}
        gates[ids[1]].update(payload_grasp=ids[0], require_reentry=True)
        if task == '2d':
            # Door opening is an independently observable outcome.
            gates.pop(ids[2])
        if task == '2e':
            gates[ids[5]].update(payload_grasp=ids[4], require_reentry=True)
    return dict(schema='mission-evaluation-relations/1', activations=gates)


def configure_source(raw, task):
    """Bind only authored source nodes. Resource resolution belongs to Core."""
    ids = ATOM_IDS.get(MODEL_PROFILES.get(task, task))
    if ids is None:
        raise ValueError(f'Unknown single-room profile {task!r}')
    nodes = raw['scenario']['behavior']['task']
    settings = dict(relationships=relations(task))
    if task in ('2a', '2a-model'):
        settings['place_supports'] = {
            key: dict(support_entity_id='environment', threshold_m=.005,
                      binding_source=('scene006_dining_table_source_goal_collision_patch'
                                      if task == '2a-model' else 'explicit_source_scene006_diningtable001_tabletop'))
            for key in (ids[2], ids[6])
        }
        if task == '2a-model':
            for support in settings['place_supports'].values():
                support['support_link_id'] = None
    elif task == '2b-model':
        # Bind after compiling the physical fixture regions.
        del settings['relationships']
    elif task == '2e':
        settings['gripper_bindings'] = [
            dict(robot='g2', ee='right_gripper_center', joint='op3_e_r_joint1', open_position_m=-.0001),
        ]
        settings['semantic_tasks'] = [
            dict(id=ids[3], kind='coffee', label='按键接咖啡', entity_id='articulations.coffee_machine',
                 joint_id='CoffeeMachine003_Button06_PrismaticJoint', object_entity_id='objects.mug',
                 fluid_entity_id='fluids.coffee', press_threshold_m=.0002, plateau_hold_s=1.,
                 min_growth_particles=1, press_direction=1,
                 source_nodes=['close-left-gripper-for-button', 'approach-coffee-button',
                               'prepress-coffee-button', 'press-coffee-button', 'withdraw-left-hand-from-button',
                               'restore-left-arm-after-button', 'open-left-empty-gripper',
                               'stabilize-left-open-margin']),
        ]
        settings['place_supports'] = {
            ids[2]: dict(support_entity_id='articulations.coffee_machine', support_link_id='CoffeeMachine003_Body',
                         threshold_m=.005, binding_source='source_object_link_tray_target'),
            ids[6]: dict(support_entity_id='environment', threshold_m=.005,
                         binding_source='source_return_to_initial_table_world_target'),
        }
        # The semantic lowering assigns source ordering. Apply these gates to
        # the resulting stable IDs after verifying the exact seven-task graph.
        del settings['relationships']
    elif task == '2c':
        from .refrigerator_2c import source_atoms
        settings['atomic_tasks'] = source_atoms(raw)
    elif task == '2d':
        settings['gripper_bindings'] = [
            dict(robot='g2_right', ee='right_gripper_center', joint='op3_e_r_joint1', open_position_m=-.0001),
            dict(robot='g2_left', ee='left_gripper_center', joint='op3_e_joint1', open_position_m=-.0001),
        ]
        closed = raw['scenario']['evaluation']['metrics']['microwave_door_closed']
        opened = deepcopy(closed)
        # The source hinge opens from 0 toward -90 degrees. Set the closest
        # representable tolerance that excludes the 20 degree boundary.
        opened.update(target=-math.pi / 2,
                      tolerance=math.nextafter(math.pi / 2 - math.radians(20), 0.0))
        opening_nodes = [key for key in nodes if any(token in key for token in
                         ('microwave-handle', 'left-gripper-before-approach', 'open-left-gripper'))]
        settings['semantic_tasks'] = [
            dict(id=ids[2], kind='metrics', label='打开微波炉门',
                 source_nodes=list(dict.fromkeys([*opening_nodes, 'open-microwave', 'initialize-both-arm-hold'])),
                 metrics=dict(open_door=opened), transition=True, hold_s=0.0),
            dict(id=ids[4], kind='metrics', label='关闭微波炉门',
                 source_nodes=['reposition-for-close', 'regrasp-open-door', 'close-microwave',
                               'release-after-close', 'withdraw-left-after-release-after-close'],
                 metrics=dict(close_door=deepcopy(closed)), transition=True, hold_s=.5),
        ]
    bound = {node for atom in settings.get('semantic_tasks', []) for node in atom['source_nodes']}
    if bound - nodes.keys():
        raise ValueError(f'{task} source is missing declared semantic nodes: {sorted(bound - nodes.keys())}')
    if bound:
        articulations = set(raw['scenario']['scene'].get('articulations', {}))
        settings['auxiliary_nodes'] = [
            key for key, node in nodes.items() if isinstance(node, dict) and node.get('kind') == 'action'
            and key not in bound and articulated_references(node.get('action', {}), articulations)
        ]
    raw['evaluation'] = settings


def bind_microwave(raw, robots, read_goal):
    """Resolve the beverage insertion goal and carrying target from the source tape."""
    from .source_motion_ir import analyze_manipulation_cycles, flatten_source_motions
    from .source_targets import SourceTargetResolver

    tape = flatten_source_motions(raw)
    read_resource = getattr(read_goal, 'read_resource', None)
    analysis = analyze_manipulation_cycles(raw, allow_derived_goals=True,
                                           robot_manifests=robots, read_resource=read_resource)
    if not analysis['ready'] or len(analysis['cycles']) != 1:
        raise ValueError('2d requires exactly one unambiguous beverage manipulation cycle')
    cycle, = analysis['cycles']
    targets = {event.node_id: event for event in tape}
    insertion = targets['insert-boxed-beverage-above-microwave-floor']
    resolver = SourceTargetResolver(raw, tape, robot_manifests=robots, read_resource=read_resource, read_goal=read_goal)
    goals = resolver.resolve_cycle(
        object_alias=cycle['object_entity_id'].removeprefix('objects.'),
        robot_alias=cycle['robot_alias'], ee_frame=cycle['ee_frame'],
        close_ordinal=cycle['close_ordinal'], release_ordinal=cycle['release_ordinal'],
        place_motion_ordinal=insertion.ordinal, explicit_target=insertion.motion.target,
    )
    name = cycle['gripper_joint']
    opened = cycle['open_position_m']
    common = dict(object_entity_id=cycle['object_entity_id'], robot_entity_id=cycle['robot_entity_id'],
                  ee_frame=cycle['ee_frame'], gripper_attempt=dict(joint=name, open_position_m=opened,
                  tolerance_m=.005, ordinal=cycle['attempt_ordinal'], close_position_m=cycle['close_position_m']))
    settings = raw['evaluation']
    open_door, close_door = settings.pop('semantic_tasks')
    nav = targets['translate-straight-to-goal'].motion
    settings['atomic_tasks'] = [
        dict(id='grasp_beverage', kind='grasp', label='抓取饮料',
             source_nodes=['pick-boxed-beverage-a-close', 'pick-boxed-beverage-a-lift'], **deepcopy(common)),
        dict(id='carry_to_microwave', kind='navigation', label='携饮料导航', robot_entity_id=cycle['robot_entity_id'],
             goal_candidates_xy_yaw=[list(goal.row) for goal in nav.goals], source_nodes=['translate-straight-to-goal'],
             base_joints=['joint_mobile_forward', 'joint_mobile_side', 'joint_mobile_yaw']),
        open_door,
        dict(id='place_beverage', kind='place', label='饮料放入微波炉', release_joint=name,
             release_position_m=opened, position_only=True,
             source_nodes=['insert-boxed-beverage-above-microwave-floor', 'place-boxed-beverage-in-microwave-final',
                           'place-boxed-beverage-in-microwave-release'],
             support_surface=dict(support_entity_id='articulations.microwave_a', threshold_m=.005,
                                  binding_source='source_microwave_insertion_goal'), **deepcopy(common), **goals),
        close_door,
    ]


def finish_spec(spec, task, *, container_regions=None):
    from .relationships import bind_relationships
    from .time_budget import evaluation_deadline_s, simulation_duration_cap_s

    atoms = spec['atoms']
    expected = ATOM_IDS[MODEL_PROFILES.get(task, task)]
    if len(atoms) != len(expected) or {atom['id'] for atom in atoms} != set(expected):
        raise ValueError(f'{task} source decomposed into unexpected atoms: {[a["id"] for a in atoms]}')
    by_id = {atom['id']: atom for atom in atoms}
    spec['atoms'] = [by_id[key] for key in expected]
    if task == '2e':
        spec = bind_relationships(spec, relations(task))
    if task in ('2b', '2b-model'):
        by_id[expected[4]]['grasp_rule'].update(tau_s=.05, stability_duration_s=.20, minimum_lift_m=.02)
        from .container_place import POLICY, validate
        if container_regions is None or set(container_regions) != {expected[2], expected[6]}:
            raise ValueError('2b requires both source collision-derived receiving regions')
        for key, region in container_regions.items():
            validate(region)
            place = by_id[key]
            if place['object_entity_id'] != region['object_entity_id']:
                raise ValueError(f'{key} has a mismatched source object')
            place.pop('support_surface', None)
            place.update(placement_policy=POLICY, goal_reference_entity_id=region['target_entity_id'],
                         container_region=region)
    if task == '2a-model':
        for atom in atoms:
            if atom['kind'] == 'grasp':
                atom['grasp_rule']['minimum_lift_m'] = .03
    if task == '2b-model':
        from .grasp_motion import BOTTOM_LIFT_POLICY

        for key in container_regions:
            by_id[key].update(position_only=True, goal_reference_link=None)
        plate_nav, cup_nav = by_id[expected[0]], by_id[expected[3]]
        for key in ('robot_entity_id', 'goal_candidates_xy_yaw', 'position_tolerance_m'):
            if plate_nav[key] != cup_nav[key]:
                raise ValueError('Distinct arrivals require the same source station and robot')
        plate = by_id[expected[1]]
        plate.update(grasp_policy=BOTTOM_LIFT_POLICY,
                     bottom_lift_collision_points_m=container_regions[expected[2]]['object_hull_points_m'])
        plate['grasp_rule'].update(minimum_lift_m=.01, tau_s=0., stability_duration_s=0.)
        spec = bind_relationships(spec, dict(schema='mission-evaluation-relations/1', parallel_pick_place=[
            dict(approach=expected[0], grasp=expected[1], place=expected[2]),
            dict(approach=expected[3], grasp=expected[4], carry=expected[5], place=expected[6],
                 approach_require_reentry=True),
        ]))
        source_bindings = spec['relationship_source_bindings']
        relation = spec['relationships']
        relation['activations'][expected[3]].update(
            all_of=[expected[0]], require_xy_departure=True)
        spec = bind_relationships(spec, relation)
        spec['relationship_source_bindings'] = source_bindings + spec['relationship_source_bindings']
        spec['provenance']['scoring_revision'] = '2b_distinct_arrivals_bottom_lift_10mm/1'
    if task in ('2a', '2b'):
        # Preserve the source-attempt binding while allowing Astra's bounded,
        # target-aware executor to retry the currently active grasp.
        for atom in atoms:
            if atom['kind'] == 'grasp':
                atom['grasp_retry_policy'] = 'until_source_place/1'
                atom['grasp_policy'] = 'lifted_relative_stability/1'
                if task == '2a' or atom['id'] == expected[1]:
                    atom['grasp_rule']['minimum_lift_m'] = .03
    profile = dict(version=PROFILE_VERSION, task=task)
    spec['single_room_profile'] = profile
    spec['provenance']['single_room_profile'] = deepcopy(profile)
    spec['max_sim_duration_s'] = simulation_duration_cap_s(spec)
    spec['evaluation_deadline_s'] = evaluation_deadline_s(spec)
    return spec
