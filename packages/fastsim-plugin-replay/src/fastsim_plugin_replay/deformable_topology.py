"""Prepare-time restoration of recorded native topology, before World construction."""
from __future__ import annotations

from dataclasses import replace
from .offline import ReplayReader
from .errors import ReplayInputError


def load_deformable_topologies(path, *, expected_sha256=None):
    """Read the one-time native topology table and verify every frame's closure."""
    result = {}
    with ReplayReader.open(path, expected_sha256=expected_sha256) as reader:
        for record in reader.iter_records('render.state'):
            state = record.decoded
            for topology in state.deformable_topologies:
                identity = topology['entity_id']
                if identity in result:
                    raise ReplayInputError('deformable topology must appear exactly once')
                result[identity] = topology
            for item in state.deformables:
                topology = result.get(item.entity_id)
                if topology is None or len(topology['rest_positions_m']) != item.node_count:
                    raise ReplayInputError('deformable frame has no matching recorded native topology')
    return result


def restore_deformable_world_spec(world_spec, path, *, entity_paths, expected_sha256=None):
    """Return a new SDK WorldSpec using FSR topology; call BEFORE backend.build.

    entity_paths maps recorded Core IDs to target SDK EntityPaths. This explicit
    mapping prevents guessing backend paths. No solver state is mutated at runtime.
    """
    from unirobosim.api import ArrayValue, DeformableTopology
    table = load_deformable_topologies(path, expected_sha256=expected_sha256)
    if set(table) - set(entity_paths):
        raise ReplayInputError('recorded deformables missing target entity mapping')
    by_path = {str(entity_paths[key]): value for key, value in table.items()}
    entities = []
    matched = set()
    for entity in world_spec.entities:
        value = by_path.get(str(entity.path))
        if value is None:
            entities.append(entity)
            continue
        if entity.deformable is None:
            raise ReplayInputError('recorded deformable target is not deformable')
        def array(rows, width, dtype):
            return ArrayValue((len(rows), width), tuple(x for row in rows for x in row), dtype=dtype) if rows else None
        body = replace(entity.deformable,
            topology=DeformableTopology(value['topology']),
            rest_positions_m=array(value['rest_positions_m'], 3, 'float32'),
            surface_triangles=array(value['surface_triangles'], 3, 'int32'),
            tetrahedra=array(value['tetrahedra'], 4, 'int32'),
            initial_node_velocities_m_s=None, kinematic_node_indices=())
        entities.append(replace(entity, deformable=body))
        matched.add(str(entity.path))
    if matched != set(by_path):
        raise ReplayInputError('recorded topology target does not exist in WorldSpec')
    return replace(world_spec, entities=tuple(entities))
