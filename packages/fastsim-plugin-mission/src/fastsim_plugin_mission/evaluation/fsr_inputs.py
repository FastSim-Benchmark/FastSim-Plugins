"""Admit pinned FSR controls without robot names, axis names or task templates."""

from __future__ import annotations

import hashlib
import inspect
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


def admit_controls(fsr, expected_sha256, robot_manifest, output):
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
        refs = [r for r in reader.iter_records("render.state") if branch.contains(r.record_sequence)]
        if not refs:
            raise ValueError("FSR needs initial render state for mock inference")
        initial = plain(typed.read(refs[0]).decoded)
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
        art = next(a for a in initial["articulations"] if a["entity_id"] == robot)
        initial_positions = dict(zip(art["joint_names"], art["joint_positions"], strict=True))
        initial_units = dict(zip(art["joint_names"], art["joint_position_units"], strict=True))
        if any(initial_units.get(axis) != unit for axis, unit in units.items()):
            raise ValueError("Control units differ from recorded physical articulation units")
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
            duration_s=refs[-1].sim_time_s,
            fsr=str(fsr.resolve()),
            sha256=actual,
        )
        write_json(output / "snapshot.json", initial)
        write_json(output / "fsr-manifest.json", manifest)
        write_json(output / "fsr-footer.json", plain(reader.footer))
        write_json(output / "control-binding.json", policy)
        return policy
