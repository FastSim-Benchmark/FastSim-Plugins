"""Bind score stages to the authored successful refrigerator motion sequence."""
from fastsim_plugin_mission.evaluation.action_graph import _yaw
from fastsim_plugin_mission.task.planar import PlanarMapping


def success_segment(nodes, start, end):
    name = start
    segment = []
    while name not in segment:
        segment.append(name)
        node = nodes[name]
        if name == end:
            return segment
        following = node.get('next', {}).get('success', [])
        if len(following) != 1:
            break
        name = following[0]
    raise ValueError(f'Source sequence {start} does not uniquely lead to {end}')


def bind_source_flow(spec, scenario):
    nodes = scenario['behavior']['task']
    groups = {
        'carry_place': ('navigate-opening-to-placement', 'advance-to-original-placement-station'),
        'place_fridge': ('preplace-beverage', 'release-left-beverage'),
    }
    if spec['fridge_task'] == '3c':
        groups.update(
            place_island=('island-align-carton-above-surface', 'island-wait-for-carton'),
            pick_left=('island-clear-right-gripper', 'island-lift-left'),
            carry_open=('island-navigate-to-original-opening-route', 'navigate-directly-to-right-opening-station'),
        )
        previous = nodes['island-navigate-with-carton']['action']['joints']
        reset = nodes['island-reset-base-for-left-pick']['action']['joints']
        if previous != reset:
            raise ValueError('The island handoff now declares a different pickup station')
    pose = scenario['scene']['robots']['g2']['pose']
    anchor = PlanarMapping((*pose['xyz_m'][:2], _yaw(pose['quat_xyzw'])))
    for atom in spec['atoms']:
        if atom['id'] not in groups:
            continue
        atom['source_nodes'] = success_segment(nodes, *groups[atom['id']])
        if atom['id'] == 'carry_place':
            stop = nodes[atom['source_nodes'][-1]]['action']['joints']
            facing = nodes['face-placement-after-short-navigation']['action']['joints']
            atom['goal_candidates_xy_yaw'] = [list(anchor.to_parent(
                (stop['joint_mobile_forward'], stop['joint_mobile_side'], facing['joint_mobile_yaw'])))]
    spec['provenance']['source_flow'] = 'authored-success-edges/final-workstation/1'
    return spec
