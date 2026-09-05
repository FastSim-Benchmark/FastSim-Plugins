"""Offline Mission Blueprint validation with machine-readable diagnostics.

This command never prepares a physical execution unit, resolves pose resources,
loads a solver, opens FastSim services, or validates the surrounding Run plan.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from collections.abc import Callable, Mapping, Sequence
from pathlib import Path
from typing import cast

import yaml

from fastsim_plugin_mission.blueprint.codec import _StrictLoader
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError
from fastsim_plugin_mission.evaluation import EvaluationConfigurationError, EvaluationProgram

_MAX_DOCUMENT_BYTES = 8 * 1_048_576
_UNVERIFIED = (
    "fastsim_run_configuration",
    "scene_entity_and_joint_identity",
    "physical_capabilities_and_control_authority",
    "resource_conflicts_and_collision_safety",
    "external_pose_and_solver_resources",
    "execution_and_evaluation_results",
)


def _read_document(path: Path) -> object:
    try:
        with path.open("rb") as source:
            raw = source.read(_MAX_DOCUMENT_BYTES + 1)
    except OSError as error:
        raise BlueprintCompileError("DOCUMENT_READ_FAILED", "$", str(error)) from error
    if len(raw) > _MAX_DOCUMENT_BYTES:
        raise BlueprintCompileError("DOCUMENT_BUDGET_EXCEEDED", "$", "document must be at most eight MiB")
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError as error:
        raise BlueprintCompileError("DOCUMENT_ENCODING_INVALID", "$", "document must be UTF-8") from error
    return _parse_text(text)


def _parse_text(text: str) -> object:
    if type(text) is not str:
        raise BlueprintCompileError("DOCUMENT_ENCODING_INVALID", "$", "document must be UTF-8 text")
    try:
        size = len(text.encode("utf-8"))
    except UnicodeEncodeError as error:
        raise BlueprintCompileError("DOCUMENT_ENCODING_INVALID", "$", "document must be valid UTF-8 text") from error
    if size > _MAX_DOCUMENT_BYTES:
        raise BlueprintCompileError("DOCUMENT_BUDGET_EXCEEDED", "$", "document must be UTF-8 text of at most eight MiB")
    try:
        # The exact loader used by the Blueprint codec also handles a Scenario
        # envelope. Never replace this with yaml.safe_load: duplicate keys,
        # anchors, aliases and executable tags must retain the codec's policy.
        return yaml.load(text, Loader=_StrictLoader)
    except BlueprintCompileError:
        raise
    except (yaml.YAMLError, ValueError, RecursionError) as error:
        raise BlueprintCompileError("DOCUMENT_PARSE_FAILED", "$", str(error)) from error


def _mapping(value: object, path: str) -> Mapping[str, object]:
    if not isinstance(value, Mapping) or any(type(key) is not str for key in value):
        raise BlueprintCompileError("MAPPING_REQUIRED", path, "expected a string-keyed mapping")
    return cast(Mapping[str, object], value)


def _parts(document: object) -> tuple[object, object | None, str, str]:
    root = _mapping(document, "$")
    if root.get("schema") in ("mission-blueprint/1", "mission-blueprint/2"):
        return root, None, "$", "$"
    prefix = "$.scenario" if "scenario" in root else "$"
    scenario = _mapping(root.get("scenario", root), prefix)
    if "behavior" not in scenario:
        raise BlueprintCompileError(
            "BLUEPRINT_REQUIRED", prefix, "expected a Blueprint or scenario.behavior.task containing one"
        )
    behavior = _mapping(scenario["behavior"], f"{prefix}.behavior")
    if set(behavior) != {"task"}:
        raise BlueprintCompileError("BEHAVIOR_FIELDS_INVALID", f"{prefix}.behavior", "must contain exactly task")
    task_path = f"{prefix}.behavior.task"
    task = _mapping(behavior["task"], task_path)
    if task.get("schema") not in ("mission-blueprint/1", "mission-blueprint/2"):
        raise BlueprintCompileError("BLUEPRINT_REQUIRED", task_path, "task must use mission-blueprint/1 or /2")
    evaluation_prefix = f"{prefix}.evaluation"
    evaluation = _mapping(scenario["evaluation"], evaluation_prefix) if "evaluation" in scenario else None
    return task, evaluation, task_path, evaluation_prefix


def _digest(document: object) -> str:
    canonical = json.dumps(document, sort_keys=True, separators=(",", ":"), ensure_ascii=False, allow_nan=False)
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


def _validate(
    source: str,
    load: Callable[[], object],
    evaluation_load: Callable[[], object] | None = None,
    evaluation_source: str = "<evaluation>",
) -> dict[str, object]:
    diagnostic_source = source
    diagnostic_prefix = "$"
    result: dict[str, object] = {
        "schema": "mission-blueprint-validation/1",
        "valid": False,
        "source": source,
        "blueprint_digest": None,
        "evaluation_digest": None,
        "mission_digest": None,
        "diagnostics": [],
        "checks": {"scope": "offline_compilation", "physical_validation": False, "not_checked": list(_UNVERIFIED)},
    }
    try:
        document = load()
        task, evaluation, task_prefix, evaluation_prefix = _parts(document)
        if evaluation_load is not None:
            if evaluation is not None:
                raise BlueprintCompileError(
                    "EVALUATION_SOURCE_CONFLICT",
                    evaluation_prefix,
                    "choose embedded evaluation or --evaluation; implicit replacement is not supported",
                )
            diagnostic_source = evaluation_source
            evaluation = _mapping(evaluation_load(), "$")
            evaluation_prefix = "$"
        program: EvaluationProgram | None = None
        evaluation_document: object = None
        if evaluation is not None:
            diagnostic_prefix = evaluation_prefix
            program = EvaluationProgram.from_document(evaluation)
            evaluation_document = program.to_document()
        descriptors: dict[str, Mapping[str, object]] = (
            {}
            if program is None
            else {
                metric_id: {
                    "value_type": "boolean" if spec.kind == "attachment" else "number",
                    "has_pass": spec.kind == "attachment" or spec.tolerance is not None,
                    "has_score": spec.score is not None,
                }
                for metric_id, spec in program.metrics.items()
            }
        )
        diagnostic_source = source
        diagnostic_prefix = task_prefix
        blueprint = compile_blueprint(task, metric_descriptors=descriptors)
        result.update(
            {
                "valid": True,
                "name": blueprint.name,
                "node_count": len(blueprint.nodes) + sum(len(graph.nodes) for graph in blueprint.subgraphs.values()),
                "execution_unit_count": len(blueprint.leaves),
                "metric_count": 0 if program is None else len(program.metrics),
                "blueprint_digest": blueprint.digest,
                "evaluation_digest": None if program is None else _digest(evaluation_document),
                "mission_digest": _digest({"blueprint": blueprint.digest, "evaluation": evaluation_document}),
            }
        )
    except (BlueprintCompileError, EvaluationConfigurationError) as error:
        location = diagnostic_prefix + error.path.removeprefix("$")
        result["diagnostics"] = [
            {
                "severity": "error",
                "code": error.code,
                "path": location,
                "message": str(error).removeprefix(f"{error.path}: "),
                "source": diagnostic_source,
            }
        ]
    return result


def validate_file(path: str | Path, *, evaluation_path: str | Path | None = None) -> dict[str, object]:
    """Return a portable validation report; all verification scope is explicit."""
    return _validate(
        str(path),
        lambda: _read_document(Path(path)),
        None if evaluation_path is None else lambda: _read_document(Path(evaluation_path)),
        str(evaluation_path),
    )


def validate_text(text: str, *, evaluation_text: str | None = None) -> dict[str, object]:
    """Validate editor text with the exact offline contract and no temporary files."""
    return _validate(
        "<editor>",
        lambda: _parse_text(text),
        None if evaluation_text is None else lambda: _parse_text(evaluation_text),
    )


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description="Validate Mission Blueprint authoring without running a simulator.")
    commands = parser.add_subparsers(dest="command", required=True)
    validate = commands.add_parser("validate", help="validate a Blueprint, Scenario, or Run document")
    validate.add_argument("document", type=Path)
    validate.add_argument("--evaluation", type=Path, help="separate mission-evaluation/1 document")
    validate.add_argument("--json", action="store_true", help="emit one machine-readable JSON report on stdout")
    arguments = parser.parse_args(argv)
    report = validate_file(arguments.document, evaluation_path=arguments.evaluation)
    if arguments.json:
        print(json.dumps(report, ensure_ascii=False, sort_keys=True, allow_nan=False))
    else:
        if report["valid"]:
            print(f"Valid Mission Blueprint: {report['name']}")
            print(f"Blueprint SHA-256: {report['blueprint_digest']}")
            if report["evaluation_digest"] is not None:
                print(f"Evaluation SHA-256: {report['evaluation_digest']}")
            print(f"Mission SHA-256: {report['mission_digest']}")
        else:
            for diagnostic in cast(list[dict[str, object]], report["diagnostics"]):
                print(f"{diagnostic['code']} {diagnostic['source']}:{diagnostic['path']}: {diagnostic['message']}")
        print(
            "Offline compilation only. Physical capabilities, resources and the FastSim Run configuration "
            "were not validated."
        )
    return 0 if report["valid"] else 1


if __name__ == "__main__":
    raise SystemExit(main())


__all__ = ["main", "validate_file", "validate_text"]
