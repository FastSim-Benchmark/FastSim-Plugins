"""Prepare a reviewable, visual-only glove Run from explicit user calibration.

The optional preparation tool uses OpenUSD from the simulator environment. It
does not install packages, open the serial device, or modify the source asset.
Generated .yaml files use JSON syntax, which is a YAML-compatible representation.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from collections.abc import Mapping, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import Any, cast

from fastsim_control_source_spi import ObservationView
from fastsim_teleop_driver_spi import DeviceFrame

from .catalog import component_index
from .driver import CHANNELS, driver_factory
from .mapping import GLOVE_AXES, mapping_factory

_CALIBRATION_SCHEMA = "capture-glove-calibration/1"
_ROBOT_ID = "robot://fastsim/capture-glove-visual"
_VERSION = "0.1.0"
_CALIBRATION_FIELDS = {"schema", "confirmed", "source_sha256", "sensor_zero_degrees", "mapping", "notes"}
_DISPLAY_NOTE = (
    "Visual-only display copy: collisions and gravity disabled. Acceleration drive gains "
    "(stiffness 400, damping 40, maxForce 1000000) are visualization estimates, "
    "not measured hardware parameters or validated native tracking. The source provisional "
    "physxJoint:maxJointVelocity cap is removed; the engine default is not a hardware velocity rating."
)


@dataclass(frozen=True, slots=True)
class _Asset:
    stage: Any
    source_sha256: str
    joint_names: tuple[str, ...]
    joint_paths: tuple[str, ...]
    body_names: tuple[str, ...]
    body_paths: tuple[str, ...]
    anchor_path: str
    anchor_targets: tuple[tuple[str, ...], tuple[str, ...]]


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def _usd_modules() -> tuple[Any, Any, Any]:
    try:
        from pxr import Sdf, Usd, UsdPhysics  # type: ignore[import-untyped]
    except ImportError as error:
        raise RuntimeError("glove preparation requires OpenUSD in the simulator Python environment") from error
    return Sdf, Usd, UsdPhysics


def _read_asset(path: Path) -> _Asset:
    _, usd, physics = _usd_modules()
    source_hash = _sha256(path)
    source = usd.Stage.Open(str(path))
    if source is None:
        raise ValueError("source USD could not be opened")
    stage = usd.Stage.Open(source.Flatten())
    if not stage.GetDefaultPrim():
        raise ValueError("source USD requires a default prim")
    if stage.GetMetadata("metersPerUnit") != 1.0 or stage.GetMetadata("upAxis") != "Z":
        raise ValueError("source USD must explicitly use metersPerUnit=1 and Z up-axis")
    if any(attribute.GetTimeSamples() for prim in stage.Traverse() for attribute in prim.GetAttributes()):
        raise ValueError("prepare requires the original static USD; animated time samples are not supported")
    joints = tuple(prim for prim in stage.Traverse() if prim.IsA(physics.RevoluteJoint))
    bodies = tuple(prim for prim in stage.Traverse() if prim.HasAPI(physics.RigidBodyAPI))
    anchors = tuple(prim for prim in stage.Traverse() if prim.IsA(physics.FixedJoint))
    roots = tuple(prim for prim in stage.Traverse() if prim.HasAPI(physics.ArticulationRootAPI))
    if len(joints) != 29 or len(bodies) != 30:
        raise ValueError("capture glove preparation requires exactly 29 revolute joints and 30 rigid bodies")
    if len(anchors) != 1 or len(roots) != 1 or anchors[0] != roots[0] or anchors[0].GetName() != "world_anchor":
        raise ValueError("capture glove preparation requires one world_anchor FixedJoint articulation root")
    if any(physics.RigidBodyAPI(prim).GetRigidBodyEnabledAttr().Get() is not True for prim in bodies):
        raise ValueError("source USD rigid bodies must be enabled; offline animation copies are not supported")
    if any(physics.Joint(prim).GetJointEnabledAttr().Get() is not True for prim in (*joints, *anchors)):
        raise ValueError(
            "source USD joints and world anchor must be enabled; offline animation copies are not supported"
        )
    joint_names = tuple(prim.GetName() for prim in joints)
    body_names = tuple(prim.GetName() for prim in bodies)
    if len(set(joint_names)) != 29 or len(set(body_names)) != 30:
        raise ValueError("source USD joint and rigid-body names must be unique")
    anchor = physics.FixedJoint(anchors[0])
    targets = (
        tuple(str(path) for path in anchor.GetBody0Rel().GetTargets()),
        tuple(str(path) for path in anchor.GetBody1Rel().GetTargets()),
    )
    if not targets[1]:
        raise ValueError("world_anchor must retain an explicit body1 relationship")
    _require_self_contained(stage)
    if _sha256(path) != source_hash:
        raise ValueError("source USD changed while it was being read")
    return _Asset(
        stage,
        source_hash,
        joint_names,
        tuple(str(prim.GetPath()) for prim in joints),
        body_names,
        tuple(str(prim.GetPath()) for prim in bodies),
        str(anchors[0].GetPath()),
        targets,
    )


def _require_self_contained(stage: Any) -> None:
    sdf, _, _ = _usd_modules()
    for prim in stage.Traverse():
        for attribute in prim.GetAttributes():
            kind = attribute.GetTypeName()
            if kind not in (sdf.ValueTypeNames.Asset, sdf.ValueTypeNames.AssetArray):
                continue
            for time in (None, *attribute.GetTimeSamples()):
                value = attribute.Get() if time is None else attribute.Get(time)
                paths = value if kind == sdf.ValueTypeNames.AssetArray and value is not None else (value,)
                if any(item is not None and item.path for item in paths):
                    raise ValueError(
                        "display preparation requires self-contained USD; "
                        f"external asset reference at {attribute.GetPath()}"
                    )


def _write_json(path: Path, value: object) -> None:
    with path.open("x", encoding="utf-8") as stream:
        json.dump(value, stream, indent=2, ensure_ascii=False, allow_nan=False)
        stream.write("\n")


def calibration_template(usd: str | Path, output: str | Path) -> Path:
    """Write calibration placeholders using the confirmed tip-to-palm finger numbering."""
    asset = _read_asset(Path(usd).resolve(strict=True))
    channels: dict[str, object] = {}
    for axis in GLOVE_AXES:
        group, number = axis.removeprefix("axis.")[:-1], axis[-1]
        group = "little" if group == "pinky" else group
        joint_number = int(number) if group == "wrist" else 6 - int(number)
        channels[axis] = {"joint_name": f"{group}_j{joint_number}", "sign": None, "model_zero_rad": None}
    candidates = {cast(dict[str, object], channel)["joint_name"] for channel in channels.values()}
    if candidates | {"little_j1"} != set(asset.joint_names):
        raise ValueError("USD names do not match the capture glove name-based mapping candidates")
    template = {
        "schema": _CALIBRATION_SCHEMA,
        "confirmed": False,
        "source_sha256": asset.source_sha256,
        "sensor_zero_degrees": [None] * 28,
        "mapping": {
            "binding_role": "robot",
            "resource_group": "glove",
            "joint_names": list(asset.joint_names),
            "channels": channels,
            "unobserved": {"joint_name": "little_j1", "position_rad": None},
            "limits_rad": dict.fromkeys(asset.joint_names),
            "hold_s": 0.05,
        },
        "notes": [
            "Finger channels follow user-confirmed tip-to-palm numbering; USD finger joints run palm-to-tip.",
            "Pinky1-4 map to little_j5-j2, leaving little_j1 unobserved; wrist numbering is unchanged.",
            "These joint-name candidates are not hardware calibration of signs, zeros, limits, or missing-joint pose.",
            "The user-confirmed physical reference pose is completely straight/unbent.",
            "Encoder baselines and model assembly zeros still require calibration; do not assume raw sensor zero is 0.",
            "sensor_zero_degrees follows Driver.CHANNELS protocol order, not sorted GLOVE_AXES: " + ", ".join(CHANNELS),
            "Measure all 28 sensor zeros, signs, model zeros, the unobserved joint position, and all 29 limits.",
            "Set confirmed to true only after reviewing those explicit values and channel correspondences.",
            _DISPLAY_NOTE,
        ],
    }
    destination = Path(output)
    destination.parent.mkdir(parents=True, exist_ok=True)
    _write_json(destination, template)
    return destination


def _validated_calibration(path: Path, asset: _Asset) -> tuple[dict[str, object], Mapping[str, object]]:
    raw = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(raw, dict) or set(raw) != _CALIBRATION_FIELDS:
        raise ValueError("calibration must contain exactly the fields emitted by template")
    if raw["schema"] != _CALIBRATION_SCHEMA:
        raise ValueError("unsupported capture glove calibration schema")
    if raw["confirmed"] is not True:
        raise ValueError("calibration must be explicitly confirmed=true before preparation")
    if raw["source_sha256"] != asset.source_sha256:
        raise ValueError("calibration source_sha256 differs from the source USD")
    if not isinstance(raw["notes"], list) or any(type(note) is not str for note in raw["notes"]):
        raise ValueError("calibration notes must remain a list of strings")
    config = raw["mapping"]
    if not isinstance(config, Mapping):
        raise ValueError("calibration mapping must be an object")
    mapping = mapping_factory().create(config)
    try:
        if config["joint_names"] != list(asset.joint_names):
            raise ValueError("mapping joint_names must retain the source USD traversal order")
        frame = DeviceFrame("calibration.validation", 1, 1, 1, True, 1.0, {axis: 0.0 for axis in GLOVE_AXES})
        observation = ObservationView("calibration.validation", 1, 0, 0.0, 1, 1, "calibration.validation", {})
        batch = mapping.map_frame(frame, observation)
        if batch is None:
            raise ValueError("calibration mapping did not produce initial joint positions")
        initial = dict(zip(asset.joint_names, batch.intents[0].frames[0].values, strict=True))
    finally:
        mapping.close()
    return cast(dict[str, object], raw), initial


def prepare(
    usd: str | Path,
    calibration: str | Path,
    port: str,
    baud_rate: int,
    output: str | Path,
) -> Path:
    """Create a new visual-only asset/configuration directory after strict calibration validation."""
    destination = Path(output).resolve()
    if destination.exists() or destination.is_symlink():
        raise FileExistsError("prepare output directory already exists; overwriting is not permitted")
    source_path = Path(usd).resolve(strict=True)
    asset = _read_asset(source_path)
    raw, initial = _validated_calibration(Path(calibration), asset)
    driver_config: dict[str, object] = {
        "device_id": "capture.glove",
        "port": port,
        "baud_rate": baud_rate,
        "sensor_zero_degrees": raw["sensor_zero_degrees"],
        "enable_file": str(destination / "enable"),
        "max_line_bytes": 4096,
        "max_output_hz": 20.0,
    }
    # Factory construction validates configuration; it does not open the serial
    # port or allocate a task. No live DeviceFrame is synthesized by preparation.
    driver_factory().create(driver_config)
    project = _project_config(destination)
    config = cast(Mapping[str, object], raw["mapping"])
    _configure_display(asset, config, initial)
    if _sha256(source_path) != asset.source_sha256:
        raise ValueError("source USD changed during preparation")
    destination.mkdir(parents=True, exist_ok=False)
    (destination / "assets").mkdir()
    (destination / "components").mkdir()
    (destination / ".fastsim").mkdir()
    model_path = destination / "assets" / "capture_glove_visual.usdc"
    if not asset.stage.GetRootLayer().Export(str(model_path)):
        raise RuntimeError("display USD export failed")
    robot = {
        "schema": "fastsim-component/1",
        "id": _ROBOT_ID,
        "version": _VERSION,
        "kind": "robot",
        "semantics": {
            "joints": list(asset.joint_names),
            "links": list(asset.body_names),
            "groups": {"glove": list(asset.joint_names)},
            "joint_units": dict.fromkeys(asset.joint_names, "rad"),
        },
        "variants": {
            "isaaclab": {
                "resources": {
                    "model": {
                        "uri": "../assets/capture_glove_visual.usdc",
                        "sha256": _sha256(model_path),
                        "role": "simulation",
                        "format": "model/vnd.usd",
                    }
                }
            }
        },
    }
    robot_path = destination / "components" / "glove.yaml"
    _write_json(robot_path, robot)
    _write_json(
        destination / "components" / "index.yaml",
        {
            "schema": "fastsim-registry-index/1",
            "components": {
                _ROBOT_ID: {
                    "stable": _VERSION,
                    "releases": {_VERSION: {"manifest": "glove.yaml", "sha256": _sha256(robot_path)}},
                }
            },
        },
    )
    _write_json(
        destination / ".fastsim" / "project.yaml",
        project,
    )
    _write_json(destination / "run.yaml", _run_config(driver_config, config, initial))
    _write_json(destination / "calibration.json", raw)
    _write_json(
        destination / "preparation.json",
        {
            "schema": "capture-glove-display-preparation/1",
            "source_sha256": asset.source_sha256,
            "display_sha256": _sha256(model_path),
            "visual_only": True,
            "native_tracking_validated": False,
            "source_provisional_velocity_cap_removed": True,
            "rigid_bodies": 30,
            "revolute_joints": 29,
            "world_anchor": asset.anchor_path,
            "world_anchor_targets": asset.anchor_targets,
            "initial_positions_rad": initial,
            "note": _DISPLAY_NOTE,
        },
    )
    (destination / "enable").write_text("released\n", encoding="ascii")
    return destination


def _project_config(destination: Path) -> dict[str, object]:
    try:
        from fastsim_plugin_teleop.catalog import component_index as host_index  # type: ignore[import-untyped]
    except ImportError as error:
        raise RuntimeError("glove preparation requires the installed FastSim Teleop Host") from error
    catalogs = (
        ("teleop-host", Path(host_index()).resolve(strict=True)),
        ("capture-glove-extensions", component_index().resolve(strict=True)),
    )
    return {
        "schema": "fastsim-project/1",
        "installed_packages": False,
        "offline": True,
        "registries": [
            {"name": "capture-glove-visual", "path": "components/index.yaml"},
            *({"name": name, "path": os.path.relpath(index, destination)} for name, index in catalogs),
        ],
        "trusted_roots": list(dict.fromkeys(os.path.relpath(index.parent, destination) for _, index in catalogs)),
    }


def _configure_display(asset: _Asset, config: Mapping[str, object], initial: Mapping[str, object]) -> None:
    sdf, _, physics = _usd_modules()
    limits = cast(Mapping[str, Sequence[float]], config["limits_rad"])
    for name, path in zip(asset.joint_names, asset.joint_paths, strict=True):
        prim = asset.stage.GetPrimAtPath(path)
        joint = physics.RevoluteJoint(prim)
        lower, upper = limits[name]
        joint.CreateLowerLimitAttr(math.degrees(lower))
        joint.CreateUpperLimitAttr(math.degrees(upper))
        prim.RemoveProperty("physxJoint:maxJointVelocity")
        prim.CreateAttribute("calibration:limitsStatus", sdf.ValueTypeNames.String).Set(
            "configured_visualization_range"
        )
        drive = physics.DriveAPI.Apply(prim, "angular")
        drive.CreateTypeAttr("acceleration")
        drive.CreateStiffnessAttr(400.0)
        drive.CreateDampingAttr(40.0)
        drive.CreateMaxForceAttr(1_000_000.0)
        drive.CreateTargetPositionAttr(math.degrees(cast(float, initial[name])))
        drive.CreateTargetVelocityAttr(0.0)
    for prim in asset.stage.Traverse():
        if prim.HasAPI(physics.CollisionAPI):
            physics.CollisionAPI(prim).CreateCollisionEnabledAttr(False)
        if prim.IsA(physics.Joint):
            physics.Joint(prim).CreateCollisionEnabledAttr(False)
        if prim.HasAPI(physics.ArticulationRootAPI):
            prim.CreateAttribute("physxArticulation:enabledSelfCollisions", sdf.ValueTypeNames.Bool, custom=False).Set(
                False
            )
        if prim.HasAPI(physics.RigidBodyAPI):
            # PhysX's extension schema is only available after native startup;
            # author its existing USD API/attribute without importing the SDK.
            prim.AddAppliedSchema("PhysxRigidBodyAPI")
            prim.CreateAttribute("physxRigidBody:disableGravity", sdf.ValueTypeNames.Bool, custom=False).Set(True)
    layer = asset.stage.GetRootLayer()
    layer.documentation = _DISPLAY_NOTE
    layer.customLayerData = {
        **layer.customLayerData,
        "captureGloveDisplay": {
            "sourceSha256": asset.source_sha256,
            "visualOnly": True,
            "nativeTrackingValidated": False,
        },
    }


def _run_config(
    driver_config: Mapping[str, object], mapping_config: Mapping[str, object], initial: Mapping[str, object]
) -> dict[str, object]:
    return {
        "schema": "fastsim/2",
        "name": "capture-glove-live-visual",
        "backend": "isaaclab",
        "runtime": {"launch_profile": "visible", "physics_hz": 120, "control_hz": 60},
        "scenario": {
            "scene": {
                "robots": {
                    "glove": {
                        "use": _ROBOT_ID,
                        "pose": {"xyz_m": [0.0, 0.0, 0.3], "quat_xyzw": [0.0, 0.0, 0.0, 1.0]},
                        "initial_state": {
                            "joints": {name: {"position": value, "velocity": 0.0} for name, value in initial.items()}
                        },
                    }
                }
            }
        },
        "control": {"default_robot": "glove", "precedence": ["operator"]},
        "plugins": {
            "operator": {
                "use": "plugin://fastsim/teleop@0.2.8",
                "bindings": {"robot": "glove"},
                "config": {
                    "device": {"use": "teleop-driver://fastsim/capture-glove-serial", "config": dict(driver_config)},
                    "mapping": {"use": "teleop-mapping://fastsim/capture-glove-joints", "config": dict(mapping_config)},
                    "deadman": {"signal": "button.deadman", "neutral_epsilon": 0.5, "watchdog_ms": 150},
                    "queues": {"device_frames": 8},
                    "observations": {"mode": "explicit", "channels": {"joints": "robot.joint_position"}},
                    "runtime": {
                        "operation_timeout_s": 5.0,
                        "cleanup_timeout_s": 5.0,
                        "heartbeat_interval_s": 0.1,
                        "task_shutdown_timeout_s": 2.0,
                    },
                },
            }
        },
    }


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    template = commands.add_parser("template", help="write unconfirmed calibration placeholders")
    template.add_argument("--usd", required=True, type=Path)
    template.add_argument("--output", required=True, type=Path)
    ready = commands.add_parser("prepare", help="prepare a visual-only Run using confirmed explicit calibration")
    ready.add_argument("--usd", required=True, type=Path)
    ready.add_argument("--calibration", required=True, type=Path)
    ready.add_argument("--port", required=True)
    ready.add_argument("--baud-rate", required=True, type=int)
    ready.add_argument("--output", required=True, type=Path)
    args = parser.parse_args(argv)
    if args.command == "template":
        result = calibration_template(args.usd, args.output)
    else:
        result = prepare(args.usd, args.calibration, args.port, args.baud_rate, args.output)
    print(result)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
