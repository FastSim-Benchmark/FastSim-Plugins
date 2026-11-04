"""Compile source-YAML scoring through Core; asset preparation stays with RPL/Core."""
from pathlib import Path
import hashlib,json
import yaml
from .native_binding import semantic_inputs
from .atomic_spec import compile_spec


def prepare_specification(source, project, output, *, sample_id, source_uri, duration_s,
                          asset_library=None, source_resource_base=None):
    source,output=Path(source),Path(output)
    raw=yaml.safe_load(source.read_text())
    robots,read_goal,receipts=semantic_inputs(raw,str(project),{},source_path=source,
        asset_library=Path(asset_library) if asset_library else None,
        source_resource_base=Path(source_resource_base) if source_resource_base else None)
    from .fruit import source_identity
    geometry = None
    if source_identity(raw, str(source_uri or source)) is not None:
        from .fruit_geometry import compile_geometry_inputs
        geometry = compile_geometry_inputs(raw, project=project, source_path=source,
            asset_library=Path(asset_library) if asset_library else None)
    specification=compile_spec(raw,sample_id=sample_id,duration_s=duration_s,
        robot_manifests=robots,read_goal=read_goal,source_uri=source_uri,geometry_inputs=geometry)
    output.parent.mkdir(parents=True,exist_ok=True)
    data=json.dumps(specification,ensure_ascii=False,indent=2).encode();output.write_bytes(data)
    output.with_name(output.name.replace('.specification.json','.semantic-receipts.json') if output.name.endswith('.specification.json') else output.stem+'.semantic-receipts.json').write_text(json.dumps(receipts,indent=2))
    return dict(path=str(output.resolve()),sha256=hashlib.sha256(data).hexdigest(),
                atomic_task_count=len(specification['atoms']))
