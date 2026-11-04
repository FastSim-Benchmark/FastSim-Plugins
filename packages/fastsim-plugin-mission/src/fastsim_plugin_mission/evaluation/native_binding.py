"""Delegate native library binding to FastSim; never prepare simulation assets.

The same public functions back ``fastsim run --data-service/--asset-library``.
Mission consumes their immutable Run/project and declared task semantics only.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

from .artifacts import plain, sha256


def bind_source(source, configuration):
    """Return Core's bound model Run/project and a secret-free snapshot receipt."""
    source = Path(source)
    project = configuration.get("project")
    service = configuration.get("data_service")
    library = configuration.get("asset_library")
    if not service and not library and "asset://" not in source.read_text():
        return source, project, None

    from fastsim.integrations.data_service.client import bind_assets, create_run_binding

    job = None
    token = None
    if service:
        # Core creates/authenticates its own binding. Do not copy the job token
        # or turn the service's default recording destination into an upload.
        job = create_run_binding(service, asset_library=library)
        service, library, token = job["service_url"], job["asset_library"], job["job_token"]
    bound, native_project, report = bind_assets(
        source,
        service_url=service,
        asset_library=library,
        project_file=Path(project) if project else None,
        token=token,
    )
    if native_project is None:
        raise ValueError("A local FastSim asset library requires its normal project configuration")
    native_project = Path(native_project).resolve()
    # A remote binding already identifies one immutable snapshot. Hand that
    # exact library to final binding, without resolving a newer remote version.
    native_library = str(Path(library).resolve()) if library and not service else str(native_project.parent)
    receipt = dict(
        schema="mission-native-binding/1",
        owner="fastsim",
        data_service=service,
        requested_asset_library=configuration.get("asset_library"),
        asset_library_id=report.get("library_id"),
        version=report.get("version"),
        job_id=job["job_id"] if job else None,
        project=str(native_project),
        project_sha256=sha256(native_project),
        asset_library=native_library,
        bound_source=str(bound),
        bound_source_sha256=sha256(bound),
        report=report,
        runtime_binding="same_snapshot_bound_document",
    )
    return Path(bound), str(native_project), receipt


def bind_runtime(path, episode):
    """Use Core's URI binding for the final observer/model Run, if needed."""
    path = Path(path)
    receipt = episode.get("native_binding")
    library = receipt["asset_library"] if receipt else episode.get("asset_library")
    if not library and "asset://" not in path.read_text():
        return path
    from fastsim.integrations.data_service.client import bind_assets

    bound, _project, _report = bind_assets(
        path, service_url=None, asset_library=library,
        project_file=Path(episode["project"]) if episode.get("project") else None,
    )
    return Path(bound)


def semantic_inputs(source, project, robots, *, source_path, asset_library=None, source_resource_base=None):
    """Read task bindings via the caller's ordinary Core ProjectContext.

    No registries are copied/generated, no resources are enumerated, and model
    or scene variants are not inspected. Availability/integrity belongs to Core.
    """
    context = None

    def project_context():
        nonlocal context
        if context is None:
            from fastsim.config import load_project

            context = load_project(source_path, project_file=project)
        return context

    robots = dict(robots)
    references = {}
    for name, definition in source.get("scenario", {}).get("scene", {}).get("robots", {}).items():
        entity = "robots." + name
        if entity in robots or not definition.get("use"):
            continue
        selected = project_context().registry.resolve(definition["use"], source.get("backend", "isaaclab"))
        component_defaults = plain(getattr(selected.manifest, "defaults", {}))
        robots[entity] = {"semantics": plain(selected.manifest.semantics),
                         "initial_state": component_defaults.get("initial_state", {})}
        references[entity] = dict(
            owner="fastsim", component=selected.manifest.identity,
            version=str(selected.manifest.version), manifest_sha256=selected.manifest.digest,
        )

    resource_reads = []

    def read_resource(uri, *, base_uri=None):
        original_uri = uri
        if uri.startswith("asset://"):
            from fastsim.integrations.data_service.client import resolve_asset_references

            library = Path(asset_library) if asset_library else Path(project).parent
            uri = resolve_asset_references(uri, library)
        base = Path(base_uri).parent if base_uri else Path(source_resource_base or Path(source_path).parent)
        resource = project_context().resolver.resolve(uri, base_dir=base)
        digest = sha256(resource.local_path)
        receipt = dict(source_uri=original_uri, resolved_uri=str(resource.local_path), sha256=digest,
                       base_uri=base_uri, source_resource_base=str(source_resource_base) if source_resource_base else None)
        if receipt not in resource_reads:
            resource_reads.append(receipt)
        return dict(uri=str(resource.local_path), source_uri=original_uri, local_uri=str(resource.local_path),
                    sha256=digest, text=resource.local_path.read_bytes().decode("utf-8"))

    def read_goal(uri):
        return json.loads(read_resource(uri)["text"])

    static_frames = {}

    def read_static_frame(entity_id, link):
        """Source-only base-link semantics; never a live articulation estimate."""
        key = entity_id, link
        if key in static_frames:
            return plain(static_frames[key])
        from pxr import Usd, UsdGeom, UsdPhysics

        from ..task.unisolver.core.models import Transform
        from .source_targets import _output_pose, _scene_pose

        group, name = entity_id.split(".", 1)
        definition = source["scenario"]["scene"].get(group, {}).get(name)
        if not definition or not definition.get("use"):
            raise ValueError("Source static frame requires a declared component entity")
        selected = project_context().registry.resolve(definition["use"], source.get("backend", "isaaclab"))
        semantics = plain(selected.manifest.semantics)
        if link not in semantics.get("links", ()):
            raise ValueError("Source static frame is not a declared component link: " + str(link))
        variant = plain(selected.manifest.variants[selected.variant_name])
        model = variant.get("resources", {}).get("model")
        if not model or not model.get("sha256"):
            raise ValueError("Source static frame requires a SHA-pinned USD model")
        owner = Path(selected.resource_source)
        if not owner.is_absolute():
            owner = Path(selected.manifest.source)
        resolved = project_context().resolver.resolve(
            model["uri"], base_dir=owner.parent, expected_sha256=model["sha256"],
        )
        stage = Usd.Stage.Open(str(resolved.local_path))
        if stage is None or not stage.GetDefaultPrim():
            raise ValueError("Source static frame USD has no default component root")
        root = stage.GetDefaultPrim()
        matches = [p for p in Usd.PrimRange(root) if p.GetName() == link]
        if len(matches) != 1 or not matches[0].HasAPI(UsdPhysics.RigidBodyAPI):
            raise ValueError("Source static link requires exactly one declared rigid body")
        prim = matches[0]
        # Any non-fixed incoming articulation edge can alter this frame. A
        # default USD transform is not proof of its commanded joint position.
        for candidate in stage.Traverse():
            if candidate.IsA(UsdPhysics.Joint) and not candidate.IsA(UsdPhysics.FixedJoint):
                targets = UsdPhysics.Joint(candidate).GetBody1Rel().GetTargets()
                if any(prim.GetPath().HasPrefix(path) for path in targets):
                    raise ValueError("Source static frame belongs to a movable articulation link")
        current = prim
        while current and current != stage.GetPseudoRoot():
            transformable = UsdGeom.Xformable(current)
            if (transformable.TransformMightBeTimeVarying()
                    or any(op.GetAttr().GetNumTimeSamples() for op in transformable.GetOrderedXformOps())):
                raise ValueError("Source static frame has time-varying authored transforms")
            current = current.GetParent()
        scale = definition.get("scale", (1., 1., 1.))
        if (not isinstance(scale, (list, tuple)) or len(scale) != 3
                or any(type(v) not in (int, float) or not math.isfinite(v) or v <= 0 for v in scale)
                or max(scale)-min(scale) > 1e-12):
            raise ValueError("Source static frame requires a positive uniform entity scale")
        cache = UsdGeom.XformCache()
        matrix = cache.GetLocalToWorldTransform(prim) * cache.GetLocalToWorldTransform(root).GetInverse()
        # Gf's source matrix has row-vector convention; the frame origin is
        # scaled once by the authored Run instance scale before root rotation.
        from pxr import Gf

        decomposition = Gf.Transform(matrix)
        local_scale = tuple(decomposition.GetScale())
        rows = [tuple(float(matrix[i][j]) for j in range(3)) for i in range(3)]
        gram = [[sum(a*b for a, b in zip(x, y, strict=True)) for y in rows] for x in rows]
        if (min(local_scale) <= 0 or max(local_scale)-min(local_scale) > 1e-9
                or any(abs(gram[i][j]-(gram[0][0] if i == j else 0.)) > 1e-9
                       for i in range(3) for j in range(3))):
            raise ValueError("Source static frame contains nonuniform scale or reflection")
        quat = decomposition.GetRotation().GetQuat()
        local = Transform(tuple(float(v)*scale[0] for v in matrix.ExtractTranslation()),
                          (float(quat.GetReal()), *(float(v) for v in quat.GetImaginary())))
        world = _scene_pose(definition.get("pose")).compose(local)
        layers = []
        for layer in sorted(stage.GetUsedLayers(), key=lambda value: value.identifier):
            if not layer.realPath:
                if layer == stage.GetSessionLayer() and layer.empty:
                    continue
                raise ValueError("Source static frame has an untraceable USD layer")
            layers.append(dict(uri=str(Path(layer.realPath).resolve()), sha256=sha256(Path(layer.realPath))))
        receipt = dict(
            schema="mission-source-static-frame/1", entity_id=entity_id, link=link,
            pose_world=_output_pose(world), component_reference=definition["use"],
            manifest_sha256=selected.manifest.digest, model_sha256=model["sha256"],
            model_uri=str(resolved.local_path), prim_path=str(prim.GetPath()),
            source_entity_pose=plain(definition.get("pose", {})), source_entity_scale=list(scale),
            component_relative_pose=_output_pose(local), composed_layers=layers,
            authority="source_component_usd_static_base_link", live_physical_evidence=False,
        )
        static_frames[key] = receipt
        return plain(receipt)

    # A callable goal reader remains backward compatible. New source-goal
    # lowering can request text through the same normal Core resource context.
    read_goal.read_resource = read_resource
    read_goal.read_static_frame = read_static_frame
    read_goal.resource_reads = resource_reads
    read_goal.infer_world_goal_receiver = lambda goals, excluded: infer_world_goal_receiver(source, project_context(), goals, excluded)

    return robots, read_goal, references


def infer_world_goal_receiver(source, context, goals, excluded_entities):
    """Bind only a unique unmanipulated receiver containing every source goal.

    Collision bounds resolve semantic ownership only. The independent runtime
    surface reader still requires exact collision surfaces within 5 mm.
    """
    import numpy as np
    from pxr import Usd
    from .fruit import _rotation
    from .fruit_geometry import _collision_mesh_data
    candidates=[]
    for name, definition in source['scenario']['scene'].get('objects',{}).items():
        entity='objects.'+name
        if entity in excluded_entities:continue
        selected=context.registry.resolve(definition['use'],source.get('backend','isaaclab'))
        variant=plain(selected.manifest.variants[selected.variant_name])
        resource=variant.get('resources',{}).get('model',{})
        if not resource.get('sha256'):continue
        owner=Path(selected.resource_source)
        if not owner.is_absolute():owner=Path(selected.manifest.source)
        model=context.resolver.resolve(resource['uri'],base_dir=owner.parent,expected_sha256=resource['sha256'])
        stage=Usd.Stage.Open(str(model.local_path))
        if stage is None:continue
        points,*_= _collision_mesh_data(stage,np.asarray(definition.get('scale',[1.,1.,1.])))
        pose=definition.get('pose',{});points=points@_rotation(pose.get('quat_xyzw',[0,0,0,1])).T+np.asarray(pose.get('xyz_m',[0,0,0]))
        lower,upper=points.min(axis=0),points.max(axis=0)
        values=np.asarray([g['xyz_m'] for g in goals])
        if np.all(values>=lower-1e-6) and np.all(values<=upper+1e-6):
            candidates.append(dict(support_entity_id=entity,support_link_id=None,threshold_m=.005,
                binding_source='source_world_goals_unique_unmanipulated_collision_receiver',
                provenance=dict(model_sha256=resource['sha256'],world_bounds_min_m=lower.tolist(),world_bounds_max_m=upper.tolist(),
                    candidate_policy='all authored goal candidates inside the sole source receiver collision bounds',bounds_used_as_contact_evidence=False)))
    return candidates[0] if len(candidates)==1 else None
