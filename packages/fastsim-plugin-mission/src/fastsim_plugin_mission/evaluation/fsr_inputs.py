"""Admit pinned FSR controls without robot names, axis names or task templates."""

from __future__ import annotations

import hashlib
import inspect
import math
from pathlib import Path

from .artifacts import plain, write_json


def resource_cover(axes, groups):
    """Find disjoint declared resources covering exactly the recorded axes."""
    axes = frozenset(axes)
    candidates = sorted(
        ((name, tuple(values)) for name, values in groups.items() if values and set(values) <= axes),
        key=lambda item: (-len(item[1]), item[0]),
    )

    def search(remaining):
        if not remaining:
            return []
        pivot = min(remaining)
        for name, values in candidates:
            group = frozenset(values)
            if pivot not in group or not group <= remaining:
                continue
            rest = search(remaining - group)
            if rest is not None:
                return [(name, values), *rest]
        return None

    result = search(axes)
    if result is None:
        raise ValueError("Recorded axes have no disjoint resource cover in the robot component")
    return result


def admit_controls(fsr, expected_sha256, robot_manifest, output, *, source_initial_positions=None):
    from fastsim_recording_format import FSRReader, FSRTypedReader, resolve_terminal_branch

    fsr, output = Path(fsr), Path(output)
    output.mkdir(parents=True, exist_ok=True)
    with fsr.open("rb") as stream:
        actual = hashlib.file_digest(stream, "sha256").hexdigest()
    if actual != expected_sha256:
        raise ValueError("FSR differs from the pinned input SHA256")
    with fsr.open("rb") as stream:
        options = {"validation": "finalized"} if "validation" in inspect.signature(FSRReader).parameters else {}
        reader = FSRReader(stream, **options)
        typed = FSRTypedReader.from_validated_reader(reader)
        branch = resolve_terminal_branch(reader)
        available = getattr(reader, "streams", None)
        refs = ([r for r in reader.iter_records("render.state") if branch.contains(r.record_sequence)]
                if available is None or "render.state" in available else [])
        initial = plain(typed.read(refs[0]).decoded) if refs else None
        manifest = plain(reader.manifest)
        units, robots = {}, set()
        for ref in reader.iter_records("control.authored"):
            if not branch.contains(ref.record_sequence):
                continue
            for track in typed.read(ref).decoded["tracks"]:
                robots.add(track["resource"]["entity_id"])
                for frame in track["frames"]:
                    for axis, unit in zip(frame["axes"], frame["units"], strict=True):
                        if axis in units and units[axis] != unit:
                            raise ValueError("Recorded axis changes units")
                        units[axis] = unit
        if len(robots) != 1:
            raise ValueError("This mock policy binding requires one robot per FSR")
        if not units:
            raise ValueError("FSR has no authored joint controls")
        robot = next(iter(robots))
        if not robot.startswith("robots."):
            raise ValueError("Mock inference only returns robot commands")
        if initial is not None:
            art = next(a for a in initial["articulations"] if a["entity_id"] == robot)
            initial_positions = dict(zip(art["joint_names"], art["joint_positions"], strict=True))
            initial_units = dict(zip(art["joint_names"], art["joint_position_units"], strict=True))
            initial_source = "recorded_render_robot_joints"
        else:
            # Headless-physics recordings legitimately omit render.state.
            # Only explicitly authored robot joints may seed the command tape;
            # object poses and physical attachments are never restored here.
            if not isinstance(source_initial_positions, dict) or not set(units) <= set(source_initial_positions):
                raise ValueError("Headless FSR requires source initial positions for every controlled joint")
            initial_positions = dict(source_initial_positions)
            initial_units = dict(robot_manifest.get("semantics", {}).get("joint_units", {}))
            initial_source = "source_yaml_robot_initial_joints"
        if any(type(initial_positions.get(axis)) not in (int, float)
               or not math.isfinite(initial_positions[axis]) for axis in units):
            raise ValueError("Initial controlled joint positions must be finite numbers")
        if any(initial_units.get(axis) != unit for axis, unit in units.items()):
            raise ValueError("Control units differ from recorded physical articulation units")
        applied_times = []
        for ref in reader.iter_records("control.applied"):
            if branch.contains(ref.record_sequence):
                stamp = typed.read(ref).decoded.get("apply_sim_time_s")
                if type(stamp) not in (int, float) or not math.isfinite(stamp) or stamp < 0:
                    raise ValueError("Applied control time must be finite and nonnegative")
                if applied_times and stamp < applied_times[-1]:
                    raise ValueError("Applied control timeline regressed")
                applied_times.append(stamp)
        if not applied_times:
            raise ValueError("FSR has no applied control timeline")
        channels = {}
        for channel in manifest["observations"]:
            name = channel.get("provenance", {}).get("joint_name")
            if channel["entity_id"] == robot and channel["schema"] == "robot.joint-position-axis@1" and name in units:
                if name in channels:
                    raise ValueError("Ambiguous recorded joint observation")
                channels[name] = channel["key"]
        if set(channels) != set(units):
            raise ValueError("Recorded control axes lack corresponding observation channels")
        cover = resource_cover(units, robot_manifest["semantics"]["groups"])
        targets = {
            "target_" + str(i): dict(resource_group=group, axes=list(names), units=[units[n] for n in names])
            for i, (group, names) in enumerate(cover)
        }
        policy = dict(
            robot_entity_id=robot,
            axes=sorted(units),
            initial_positions=initial_positions,
            targets=targets,
            channels=channels,
            physics_hz=manifest["rates"]["physics_hz"],
            seed=manifest.get("seed"),
            duration_s=applied_times[-1],
            initial_positions_source=initial_source,
            recorded_render_duration_s=refs[-1].sim_time_s if refs else None,
            fsr=str(fsr.resolve()),
            sha256=actual,
        )
        if initial is not None:
            write_json(output / "snapshot.json", initial)
        elif (output / "snapshot.json").exists():
            raise ValueError("Headless FSR admission cannot reuse a stale render snapshot")
        write_json(output / "fsr-manifest.json", manifest)
        write_json(output / "fsr-footer.json", plain(reader.footer))
        write_json(output / "control-binding.json", policy)
        return policy
