"""Delegate native library binding to FastSim; never prepare simulation assets.

The same public functions back ``fastsim run --data-service/--asset-library``.
Mission consumes their immutable Run/project and declared task semantics only.
"""

from __future__ import annotations

import json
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


def semantic_inputs(source, project, robots, *, source_path, asset_library=None):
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

    def read_resource(uri, *, base_uri=None):
        original_uri = uri
        if uri.startswith("asset://"):
            from fastsim.integrations.data_service.client import resolve_asset_references

            library = Path(asset_library) if asset_library else Path(project).parent
            uri = resolve_asset_references(uri, library)
        base = Path(base_uri).parent if base_uri else Path(source_path).parent
        resource = project_context().resolver.resolve(uri, base_dir=base)
        return dict(uri=str(resource.local_path), source_uri=original_uri, local_uri=str(resource.local_path),
                    sha256=sha256(resource.local_path), text=resource.local_path.read_bytes().decode("utf-8"))

    def read_goal(uri):
        return json.loads(read_resource(uri)["text"])

    # A callable goal reader remains backward compatible. New source-goal
    # lowering can request text through the same normal Core resource context.
    read_goal.read_resource = read_resource

    return robots, read_goal, references
