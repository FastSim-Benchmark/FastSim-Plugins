"""Staged local/S3 artifacts and portable batch configuration."""

from __future__ import annotations

import hashlib
import math
import urllib.parse
from pathlib import Path

import yaml

from .artifacts import sha256
from .atomic_spec import compile_spec
from .camera_capture import camera_map
from .dashboard_service import settings as dashboard_settings
from .grasp_motion import DEFAULT_GRASP_POSITION_TOLERANCE_M, DEFAULT_GRASP_ROTATION_TOLERANCE_RAD


def load_document(path):
    return yaml.safe_load(Path(path).read_text())


def resolve_artifact(value, base, cache, *, s3_endpoint=None, connection=None):
    info = value if isinstance(value, dict) else {"uri": str(value)}
    uri = info.get("uri", info.get("local"))
    from .oss import pinned_digest

    expected = pinned_digest(uri, info.get("sha256"))
    local = info.get("local")
    parsed = urllib.parse.urlparse(uri)
    if local is not None or parsed.scheme in ("", "file"):
        path = Path(local or urllib.parse.unquote(parsed.path))
        if not path.is_absolute():
            path = Path(base) / path
        path = path.resolve()
    elif parsed.scheme == "s3":
        path = Path(cache) / (hashlib.sha256(uri.encode()).hexdigest() + Path(parsed.path).suffix)
        if not path.exists():
            from .oss import download, make_client

            options = dict(connection or {})
            if s3_endpoint is not None:
                options.setdefault("endpoint_url", s3_endpoint)
            download(make_client(options), uri, path, expected_sha256=expected)
    else:
        raise ValueError("Unsupported artifact URI scheme; use local, file or s3")
    if not path.is_file():
        raise FileNotFoundError(path)
    actual = sha256(path)
    if expected is not None and actual != expected:
        raise ValueError("Artifact SHA256 mismatch: " + str(path))
    return path, dict(uri=uri, local=str(path), sha256=actual)


def load_config(path):
    path = Path(path).resolve()
    cfg = load_document(path)
    if cfg.get("schema") != "fastsim-evaluation-batch/1":
        raise ValueError("Expected fastsim-evaluation-batch/1")
    base = path.parent
    output = Path(cfg["output_directory"])
    cfg["output_directory"] = str((base / output).resolve())
    if cfg.get("project"):
        cfg["project"] = str((base / Path(cfg["project"])).resolve())
    elif not cfg.get("data_service"):
        raise ValueError("Provide a normal FastSim project or data_service native binding")
    if cfg.get("results_root"):
        cfg["results_root"] = str((base / Path(cfg["results_root"])).resolve())
    if "asset_source" in cfg or "asset_root" in cfg:
        raise ValueError("Mission no longer prepares simulation assets; use FastSim project/data_service/asset_library")
    if cfg.get("asset_library") and not cfg.get("data_service"):
        cfg["asset_library"] = str((base / Path(cfg["asset_library"]).expanduser()).resolve())
    from .rpl_runtime import prepare_rpl_runtime

    prepare_rpl_runtime(cfg, base=base)
    if cfg.get("model_deployment"):
        connection = dict(cfg.get("oss", {}))
        if connection.get("credentials_file"):
            connection["credentials_file"] = str((base / Path(connection["credentials_file"]).expanduser()).resolve())
        model_path, reference = resolve_artifact(cfg["model_deployment"], base, Path(cfg["output_directory"]) / "cache",
                                                 s3_endpoint=cfg.get("s3_endpoint"), connection=connection)
        deployment = load_document(model_path)
        fields = {"model_plugin", "runtime_overrides", "sensor_definitions", "cameras", "model_provenance"}
        if deployment.get("schema") != "fastsim-model-evaluation-deployment/1" or "model_plugin" not in deployment:
            raise ValueError("model_deployment must use fastsim-model-evaluation-deployment/1 and declare model_plugin")
        if set(deployment) - fields - {"schema"}:
            raise ValueError("Unknown model_deployment fields")
        for key in fields & set(deployment):
            if key in cfg and cfg[key] != deployment[key]:
                raise ValueError("Conflicting batch/model_deployment field: " + key)
            cfg[key] = deployment[key]
        cfg["model_provenance"] = dict(cfg.get("model_provenance", {}), deployment=reference)
    cfg["config_path"] = str(path)
    cfg["config_sha256"] = sha256(path)
    cfg["cameras"] = camera_map(cfg.get("cameras", {}))
    grasp = cfg.setdefault("scoring", {}).setdefault("grasp_overrides", {})
    grasp.setdefault("position_tolerance_m", DEFAULT_GRASP_POSITION_TOLERANCE_M)
    grasp.setdefault("rotation_tolerance_rad", DEFAULT_GRASP_ROTATION_TOLERANCE_RAD)
    cfg["dashboard"] = dashboard_settings(cfg.get("dashboard"))
    episodes = cfg.get("episodes")
    if not isinstance(episodes, list) or not episodes:
        raise ValueError("episodes must be a nonempty ordered list")
    ids = []
    for episode in episodes:
        episode.setdefault("duration_s", 300)
        key = episode.get("id")
        if not isinstance(key, str) or not key or key in ids:
            raise ValueError("Episode ids must be unique nonempty strings")
        ids.append(key)
        if (
            type(episode.get("duration_s")) not in (int, float)
            or not math.isfinite(episode["duration_s"])
            or episode["duration_s"] <= 0
        ):
            raise ValueError("duration_s must be positive")
    return cfg


def admit(episode, cfg):
    cfg = dict(cfg)
    base = Path(cfg["config_path"]).parent
    cache = Path(cfg["output_directory"]) / "cache"
    refs = {}

    def artifact(key, value):
        connection = dict(cfg.get("oss", {}))
        if connection.get("credentials_file"):
            connection["credentials_file"] = str((base / Path(connection["credentials_file"]).expanduser()).resolve())
        path, ref = resolve_artifact(value, base, cache, s3_endpoint=cfg.get("s3_endpoint"), connection=connection)
        refs[key] = ref
        return path

    source = artifact("source_yaml", episode["source_yaml"])
    initial = artifact("initial_snapshot", episode["initial_snapshot"]) if episode.get("initial_snapshot") else None
    if episode.get("fsr"):
        artifact("fsr", episode["fsr"])
    source_document = load_document(source)
    profile = episode.get('single_room_profile')
    if profile is not None:
        if episode.get('evaluation_yaml') or episode.get('atomic_namespace'):
            raise ValueError('A single-room profile supplies its own evaluation bindings and atom IDs')
        from .single_room import configure_source
        configure_source(source_document, profile)
    source_resource_base = episode.get("source_resource_base", cfg.get("source_resource_base"))
    if source_resource_base is not None:
        if not isinstance(source_resource_base, str) or not source_resource_base.strip():
            raise ValueError("source_resource_base must explicitly name the production document's logical resource directory")
        source_resource_base = Path(source_resource_base).expanduser()
        source_resource_base = (base / source_resource_base).resolve() if not source_resource_base.is_absolute() else source_resource_base.resolve()
        if not source_resource_base.is_dir():
            raise ValueError("source_resource_base must be an existing cloud directory")
    from .native_binding import bind_source, semantic_inputs
    from .production import source_plugin_exclusions

    plugin_exclusions = source_plugin_exclusions(source_document, cfg)

    if episode.get("run_yaml"):
        if plugin_exclusions is not None:
            raise ValueError("source_plugin_excludes requires a derived production Run, not an explicit run_yaml")
        run = artifact("run_yaml", episode["run_yaml"])
    else:
        from .production import model_run

        # Do not bind/download the expert graph's discarded controller inputs.
        # The original production document remains byte-for-byte in admission.
        run = model_run(source_document, cfg, cache / "derived" / (sha256(source) + "-model.yaml"))
        refs["run_yaml"] = dict(uri=str(run), local=str(run), sha256=sha256(run), derived_from=refs["source_yaml"])
    from .production import bind_environment_outputs

    scoped_run, environment_outputs = bind_environment_outputs(
        run, episode_id=episode["id"], output_directory=cfg["output_directory"],
        config_base=base, cache_directory=cache / "derived",
    )
    if environment_outputs is not None:
        refs["run_yaml"] = dict(uri=str(scoped_run), local=str(scoped_run), sha256=sha256(scoped_run),
                                derived_from=refs["run_yaml"])
        run = scoped_run
    run, project, native_binding = bind_source(run, cfg)
    from .rpl_runtime import validate_camera_mount_bindings, validate_joint_target_bindings

    joint_target_bindings = validate_joint_target_bindings(source_document, project, cfg, source_path=source)
    camera_mount_bindings = validate_camera_mount_bindings(source_document, project, cfg, source_path=source)
    from .flip_box import source_identity
    from .fruit import source_identity as fruit_identity

    geometry_inputs = None
    if source_identity(source_document, refs["source_yaml"]["uri"]) is not None:
        # The named physical flip rule needs object poses, not expert gripper
        # frames, solver inputs or action-library targets.
        robots, read_goal, robot_references = {}, None, {}
    elif fruit_identity(source_document, refs["source_yaml"]["uri"]) is not None:
        from .fruit_geometry import compile_geometry_inputs

        geometry_inputs = compile_geometry_inputs(
            source_document, project=project, source_path=source,
            asset_library=native_binding["asset_library"] if native_binding else cfg.get("asset_library"),
        )
        robots, read_goal, robot_references = {}, None, {}
    else:
        robots = {key: artifact("robot:" + key, value) for key, value in episode.get("robot_manifests", {}).items()}
        robots, read_goal, robot_references = semantic_inputs(
            source_document, project, robots, source_path=source,
            asset_library=native_binding["asset_library"] if native_binding else cfg.get("asset_library"),
            **({"source_resource_base": source_resource_base} if source_resource_base is not None else {}),
        )
    refs.update({"robot:" + key: value for key, value in robot_references.items()})
    if episode.get("evaluation_yaml"):
        rules_path = artifact("evaluation_yaml", episode["evaluation_yaml"])
        rules = load_document(rules_path)
        if rules.get("schema") == "atomic-task-evaluation/1":
            rules = dict(atomic_tasks=rules["atoms"])
        else:
            rules = rules.get("evaluation", rules)
        if not isinstance(rules.get("atomic_tasks", rules.get("semantic_tasks")), list):
            raise ValueError("evaluation_yaml must declare semantic_tasks, atomic_tasks or a compiled specification")
        if cfg.get("scoring", {}).get("decomposition") == "semantic_tasks" and "atomic_tasks" in rules:
            raise ValueError(
                "semantic_tasks mode cannot replace source tasks with atomic_tasks; use semantic_tasks bindings"
            )
        source_document["evaluation"] = rules
    from .source_actions import semantic_settings

    source_evaluation = semantic_settings(source_document)
    if cfg.get("scoring", {}).get("decomposition") == "semantic_tasks" and "atomic_tasks" in source_evaluation:
        raise ValueError("semantic_tasks mode compiles the source graph; use semantic_tasks for additional bindings")
    coffee_regions = []
    regions_by_cup = {}
    for atom in source_evaluation.get("semantic_tasks", []):
        if not isinstance(atom, dict) or atom.get("kind") != "coffee" or "cup_region" in atom:
            continue
        from copy import deepcopy
        from .coffee import compile_cup_region

        cup = atom.get("object_entity_id")
        if not isinstance(cup, str) or not cup:
            raise ValueError("Coffee requires an explicit object_entity_id before compiling its cup region")
        if cup not in regions_by_cup:
            regions_by_cup[cup] = compile_cup_region(
                source_document, project=project, source_path=source, cup_entity_id=cup,
                asset_library=native_binding["asset_library"] if native_binding else cfg.get("asset_library"),
            )
        atom["cup_region"] = deepcopy(regions_by_cup[cup])
        coffee_regions.append(dict(atomic_id=atom.get("id"), object_entity_id=cup,
                                   geometry_sha256=atom["cup_region"]["geometry_sha256"],
                                   source="core_bound_source_collision_geometry"))
    if profile == '2c':
        from .refrigerator_2c import bind_shelf
        bind_shelf(source_document, source=source, project=project)
    if profile == '2d':
        from .single_room import bind_microwave
        bind_microwave(source_document, robots, read_goal)
    spec = compile_spec(
        source_document,
        sample_id=episode["id"],
        duration_s=episode["duration_s"],
        robot_manifests=robots,
        grasp_overrides=cfg.get("scoring", {}).get("grasp_overrides"),
        place_overrides=cfg.get("scoring", {}).get("place_overrides"),
        read_goal=read_goal,
        source_uri=refs["source_yaml"]["uri"],
        geometry_inputs=geometry_inputs,
    )
    if profile is not None:
        from .single_room import finish_spec
        regions = None
        if profile == '2b':
            from .single_room_geometry import compile_2b_regions
            regions = compile_2b_regions(source_document, spec['atoms'], source=source, project=project)
        spec = finish_spec(spec, profile, container_regions=regions)
    namespace = episode.get("atomic_namespace")
    if namespace:
        if not isinstance(namespace, str) or not namespace.strip():
            raise ValueError("atomic_namespace must be a nonempty string")
        for atom in spec["atoms"]:
            atom["id"] = namespace + ":" + atom["id"]
            atom["after"] = [namespace + ":" + dep for dep in atom.get("after", [])]
            atom["label"] = namespace + " · " + atom["label"]
        for node in spec.get("source_action_audit", {}).get("nodes", []):
            node["atomic_ids"] = [namespace + ":" + key for key in node["atomic_ids"]]
    spec["provenance"].update(
        artifacts=refs, configuration=cfg["config_path"], configuration_sha256=cfg["config_sha256"]
    )
    if joint_target_bindings is not None:
        spec["provenance"]["rpl_source_joint_target_bindings"] = joint_target_bindings
    if camera_mount_bindings is not None:
        spec["provenance"]["rpl_source_camera_mount_bindings"] = camera_mount_bindings
    if environment_outputs is not None:
        spec["provenance"]["environment_outputs"] = environment_outputs
    if plugin_exclusions is not None:
        spec["provenance"]["source_plugin_exclusions"] = plugin_exclusions
    if source_resource_base is not None:
        spec["provenance"]["source_resource_base"] = str(source_resource_base)
    if read_goal is not None and getattr(read_goal, "resource_reads", None):
        spec["provenance"]["source_resource_reads"] = read_goal.resource_reads
    if coffee_regions:
        spec["provenance"]["compiled_coffee_regions"] = coffee_regions
    return dict(
        episode,
        project=project,
        native_binding=native_binding,
        run_yaml=str(run),
        source_yaml=str(source),
        evaluation_yaml=str(rules_path) if episode.get("evaluation_yaml") else None,
        initial_snapshot=str(initial) if initial else None,
        specification=spec,
        provenance=refs,
        **({"environment_output_bindings": environment_outputs} if environment_outputs is not None else {}),
    )
