"""Compile source-YAML scoring through Core; asset preparation stays with RPL/Core."""
from pathlib import Path
import hashlib,json
import yaml
from .native_binding import semantic_inputs
from .atomic_spec import compile_spec


def prepare_specification(source, project, output, *, sample_id, source_uri, duration_s,
                          asset_library=None, source_resource_base=None, single_room_profile=None):
    source,output=Path(source),Path(output)
    raw=yaml.safe_load(source.read_text())
    if single_room_profile is not None:
        from .single_room import configure_source
        configure_source(raw, single_room_profile)
    # Match the batch entry: coffee requires collision-derived cup evidence,
    # not a hand-authored radius or an inference-time geometry substitute.
    from .source_actions import semantic_settings
    settings = semantic_settings(raw)
    if settings.get('container_placements'):
        from .container_place import compile_regions
        settings['container_placements'] = compile_regions(raw, settings['container_placements'], source=source, project=project)
    from .coffee import compile_cup_region
    from copy import deepcopy
    coffee_regions=[]
    regions_by_cup={}
    for atom in semantic_settings(raw).get('semantic_tasks',[]):
        if not isinstance(atom,dict) or atom.get('kind')!='coffee' or 'cup_region' in atom:
            continue
        cup=atom.get('object_entity_id')
        if not isinstance(cup,str) or not cup:
            raise ValueError('Coffee requires an explicit object_entity_id before compiling its cup region')
        if cup not in regions_by_cup:
            regions_by_cup[cup]=compile_cup_region(raw,project=project,source_path=source,
                cup_entity_id=cup,asset_library=Path(asset_library) if asset_library else None)
        atom['cup_region']=deepcopy(regions_by_cup[cup])
        coffee_regions.append(dict(atomic_id=atom.get('id'),object_entity_id=cup,
            geometry_sha256=atom['cup_region']['geometry_sha256'],source='core_bound_source_collision_geometry'))
    robots,read_goal,receipts=semantic_inputs(raw,str(project),{},source_path=source,
        asset_library=Path(asset_library) if asset_library else None,
        source_resource_base=Path(source_resource_base) if source_resource_base else None)
    from .fruit import source_identity
    geometry = None
    if source_identity(raw, str(source_uri or source)) is not None:
        from .fruit_geometry import compile_geometry_inputs
        geometry = compile_geometry_inputs(raw, project=project, source_path=source,
            asset_library=Path(asset_library) if asset_library else None)
    if single_room_profile == '2c':
        from .refrigerator_2c import bind_shelf
        bind_shelf(raw, source=source, project=project)
    if single_room_profile == '2d':
        from .single_room import bind_microwave
        bind_microwave(raw, robots, read_goal)
    specification=compile_spec(raw,sample_id=sample_id,duration_s=duration_s,
        robot_manifests=robots,read_goal=read_goal,source_uri=source_uri,geometry_inputs=geometry)
    if single_room_profile is not None:
        from .single_room import finish_spec
        regions = None
        if single_room_profile in ('2b', '2b-model'):
            from .single_room_geometry import compile_2b_regions
            regions = compile_2b_regions(raw, specification['atoms'], source=source, project=project,
                                         model_profile=single_room_profile == '2b-model')
        specification = finish_spec(specification, single_room_profile, container_regions=regions)
        if single_room_profile == '2a-model':
            from .single_room_geometry import verify_2a_tabletop
            specification['provenance']['dining_table_collision'] = verify_2a_tabletop(
                raw, specification['atoms'], source=source, project=project)
    if coffee_regions:
        specification.setdefault('provenance',{})['compiled_coffee_regions']=coffee_regions
    return _write_specification(output, specification, receipts)


def prepare_cross_room_specification(source, project, output, *, profile, sample_id, source_uri, duration_s,
                                    asset_library=None, source_resource_base=None):
    """Resolve 3b or 3e physical scoring from one immutable production YAML."""
    from .cross_room import compile_cross_room
    source = Path(source)
    specification, receipts = compile_cross_room(yaml.safe_load(source.read_text()), profile, source=source,
        project=str(project), sample_id=sample_id, source_uri=source_uri, duration_s=duration_s,
        asset_library=Path(asset_library) if asset_library else None,
        source_resource_base=Path(source_resource_base) if source_resource_base else None)
    return _write_specification(Path(output), specification, receipts)


def _write_specification(output, specification, receipts):
    output.parent.mkdir(parents=True,exist_ok=True)
    data=json.dumps(specification,ensure_ascii=False,indent=2).encode();output.write_bytes(data)
    output.with_name(output.name.replace('.specification.json','.semantic-receipts.json') if output.name.endswith('.specification.json') else output.stem+'.semantic-receipts.json').write_text(json.dumps(receipts,indent=2))
    return dict(path=str(output.resolve()),sha256=hashlib.sha256(data).hexdigest(),
                atomic_task_count=len(specification['atoms']))
