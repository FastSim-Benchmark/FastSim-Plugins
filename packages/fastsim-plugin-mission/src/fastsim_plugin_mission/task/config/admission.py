"""Task-scoped freezing of inline, local, and remote pose candidates."""

from __future__ import annotations

import hashlib
import json
from collections.abc import Callable, Sequence
from dataclasses import dataclass
from pathlib import Path
from typing import cast
from urllib.parse import urlparse
from urllib.request import urlopen

import yaml

from fastsim_plugin_mission.task.actions import validate_task
from fastsim_plugin_mission.task.config.codec import load_task
from fastsim_plugin_mission.task.config.models import TaskConfig
from fastsim_plugin_mission.task.errors import AdmissionError, ConfigurationError
from fastsim_plugin_mission.task.motions.models import (
    MotionConfig,
    MultiPoseMotion,
    PoseMotion,
    RevoluteDoorMotion,
    motion_pose_target,
)
from fastsim_plugin_mission.task.pose.codec import decode_pose_entry
from fastsim_plugin_mission.task.pose.models import PoseEntry, PoseSource, PoseTarget
from fastsim_plugin_mission.task.result import Err, Ok, Result

RemotePoseLoader = Callable[[str], str | bytes]


@dataclass(frozen=True, slots=True)
class AdmittedPoseSet:
    action_name: str
    motion_name: str
    source: PoseSource
    origin: str
    entries: tuple[PoseEntry, ...]
    sha256: str
    ee: str | None = None

    def __post_init__(self) -> None:
        if not self.entries:
            raise ValueError("AdmittedPoseSet entries must not be empty")
        if len(self.sha256) != 64:
            raise ValueError("AdmittedPoseSet sha256 must be a hexadecimal SHA-256")
        if self.ee is not None and (not isinstance(self.ee, str) or not self.ee or self.ee != self.ee.strip()):
            raise ValueError("AdmittedPoseSet ee must be an exact non-empty end effector name")
        if self.ee is not None and len(self.entries) != 1:
            raise ValueError("MultiPoseMotion requires exactly one final pose candidate per end effector")


@dataclass(frozen=True, slots=True)
class AdmittedPoseBinding:
    action_name: str
    index: int
    motions: tuple[str, ...]
    candidate_names: tuple[str, ...]

    def __post_init__(self) -> None:
        if not self.candidate_names:
            raise ValueError("AdmittedPoseBinding candidate_names must not be empty")


@dataclass(frozen=True, slots=True)
class AdmittedTask:
    """Immutable Task plus its Task-local frozen pose data."""

    task: TaskConfig
    pose_sets: tuple[AdmittedPoseSet, ...]
    pose_bindings: tuple[AdmittedPoseBinding, ...]

    def __post_init__(self) -> None:
        expected = {
            (action.name, motion.name, ee)
            for action in self.task.actions
            for motion in action.motion_list
            for ee in _motion_pose_targets(motion)
        }
        actual = {(item.action_name, item.motion_name, item.ee) for item in self.pose_sets}
        if actual != expected:
            raise ValueError(
                "AdmittedTask pose_sets must contain exactly one entry per Motion pose target"
            )
        if len(actual) != len(self.pose_sets):
            raise ValueError("AdmittedTask pose_sets contains duplicate Motion keys")

    def candidates_for(
        self,
        action_name: str,
        motion_name: str,
        *,
        ee: str | None = None,
    ) -> Result[tuple[PoseEntry, ...], AdmissionError]:
        for pose_set in self.pose_sets:
            if (
                pose_set.action_name == action_name
                and pose_set.motion_name == motion_name
                and pose_set.ee == ee
            ):
                return Ok(pose_set.entries)
        return Err(
            AdmissionError(
                f"no admitted pose candidates for Action {action_name!r}, "
                f"Motion {motion_name!r}, end effector {ee!r}"
            )
        )

    def binding_for_motion(
        self,
        action_name: str,
        motion_name: str,
    ) -> AdmittedPoseBinding | None:
        for binding in self.pose_bindings:
            if binding.action_name == action_name and motion_name in binding.motions:
                return binding
        return None


def _default_remote_loader(url: str) -> bytes:
    parsed = urlparse(url)
    if parsed.scheme not in {"http", "https"} or not parsed.netloc:
        raise AdmissionError(f"remote pose URL must use http or https: {url!r}")
    with urlopen(url, timeout=10.0) as response:
        payload = cast(bytes, response.read(10 * 1024 * 1024 + 1))
    if len(payload) > 10 * 1024 * 1024:
        raise AdmissionError(f"remote pose payload exceeds 10 MiB: {url!r}")
    return payload


def _parse_external_entries(payload: str | bytes, *, origin: str) -> tuple[PoseEntry, ...]:
    if isinstance(payload, bytes):
        try:
            text = payload.decode("utf-8")
        except UnicodeDecodeError as error:
            raise AdmissionError(f"pose source is not UTF-8: {origin}") from error
    elif isinstance(payload, str):
        text = payload
    else:
        raise AdmissionError(
            f"pose loader for {origin} returned {type(payload).__name__}, expected str or bytes"
        )
    try:
        value = yaml.safe_load(text)
    except yaml.YAMLError as error:
        raise AdmissionError(f"cannot parse pose source {origin}: {error}") from error
    if isinstance(value, (str, bytes, bytearray)) or not isinstance(value, Sequence):
        raise AdmissionError(f"pose source {origin} must contain a PoseEntry array")
    entries: list[PoseEntry] = []
    for index, raw_entry in enumerate(value):
        try:
            entries.append(decode_pose_entry(raw_entry, f"{origin}[{index}]"))
        except ConfigurationError as error:
            raise AdmissionError(str(error)) from error
    if not entries:
        raise AdmissionError(f"pose source {origin} must not be empty")
    names = [entry.name for entry in entries]
    if len(names) != len(set(names)):
        raise AdmissionError(f"pose source {origin} has duplicate PoseEntry names")
    return tuple(entries)


def _entries_digest(entries: tuple[PoseEntry, ...]) -> str:
    canonical = [
        {
            "name": entry.name,
            "position": list(entry.position),
            "quaternion": list(entry.quaternion),
        }
        for entry in entries
    ]
    payload = json.dumps(
        canonical,
        ensure_ascii=False,
        sort_keys=True,
        separators=(",", ":"),
    ).encode("utf-8")
    return hashlib.sha256(payload).hexdigest()


def _motion_pose_targets(motion: MotionConfig) -> dict[str | None, PoseTarget]:
    if isinstance(motion, MultiPoseMotion):
        return {ee: target for ee, target in motion.targets.items()}
    target = motion_pose_target(motion)
    return {None: target} if target is not None else {}


def _admit_pose_target(
    target: PoseTarget,
    *,
    action_name: str,
    motion_name: str,
    ee: str | None = None,
    base_path: str | Path | None = None,
    remote_loader: RemotePoseLoader | None = None,
) -> AdmittedPoseSet:
    """Freeze a Motion's shared PoseTarget independently of an Action recipe."""

    if type(action_name) is not str or not action_name.strip():
        raise AdmissionError("pose admission requires a non-empty execution unit name")
    base = Path(base_path).resolve() if base_path is not None else None
    load_remote = remote_loader or _default_remote_loader
    pose = target.pose
    if pose.source is PoseSource.INLINE:
        assert isinstance(pose.data, tuple)
        entries = pose.data
        origin = "<inline>"
    elif pose.source is PoseSource.LOCAL:
        assert isinstance(pose.data, str)
        source_path = Path(pose.data).expanduser()
        if not source_path.is_absolute():
            if base is None:
                raise AdmissionError(f"relative local pose path {pose.data!r} requires base_path")
            source_path = base / source_path
        source_path = source_path.resolve()
        try:
            local_payload = source_path.read_bytes()
        except OSError as error:
            raise AdmissionError(f"cannot read local pose source {source_path}: {error}") from error
        origin = str(source_path)
        entries = _parse_external_entries(local_payload, origin=origin)
    else:
        assert isinstance(pose.data, str)
        origin = pose.data
        try:
            remote_payload = load_remote(origin)
        except AdmissionError:
            raise
        except Exception as error:
            raise AdmissionError(
                f"cannot load remote pose source {origin}: {type(error).__name__}: {error}"
            ) from error
        entries = _parse_external_entries(remote_payload, origin=origin)
    if ee is not None and len(entries) != 1:
        raise AdmissionError("MultiPoseMotion requires exactly one final pose candidate per end effector")
    return AdmittedPoseSet(
        action_name=action_name,
        motion_name=motion_name,
        source=pose.source,
        origin=origin,
        entries=entries,
        sha256=_entries_digest(entries),
        ee=ee,
    )


def _admit_pose_motion(
    motion: PoseMotion | MultiPoseMotion | RevoluteDoorMotion,
    *,
    action_name: str,
    ee: str | None = None,
    base_path: str | Path | None = None,
    remote_loader: RemotePoseLoader | None = None,
) -> AdmittedPoseSet:
    target = _motion_pose_targets(motion).get(ee)
    if target is None:
        raise AdmissionError("pose admission requires a Motion with a PoseTarget for the selected end effector")
    return _admit_pose_target(target, action_name=action_name, motion_name=motion.name, ee=ee,
                              base_path=base_path, remote_loader=remote_loader)


def _admit_motion_pose_sets(
    motion: MotionConfig,
    *,
    action_name: str,
    base_path: str | Path | None = None,
    remote_loader: RemotePoseLoader | None = None,
) -> tuple[AdmittedPoseSet, ...]:
    return tuple(_admit_pose_target(target, action_name=action_name, motion_name=motion.name, ee=ee,
                                   base_path=base_path, remote_loader=remote_loader)
                 for ee, target in _motion_pose_targets(motion).items())


def admit_motion_pose_sets(
    motion: MotionConfig,
    *,
    action_name: str,
    base_path: str | Path | None = None,
    remote_loader: RemotePoseLoader | None = None,
) -> Result[tuple[AdmittedPoseSet, ...], AdmissionError]:
    """Freeze all targets without combining or pairing Cartesian candidates."""
    try:
        return Ok(_admit_motion_pose_sets(motion, action_name=action_name, base_path=base_path,
                                         remote_loader=remote_loader))
    except AdmissionError as error:
        return Err(error)


def admit_pose_motion(
    motion: PoseMotion | MultiPoseMotion | RevoluteDoorMotion,
    *,
    action_name: str,
    ee: str | None = None,
    base_path: str | Path | None = None,
    remote_loader: RemotePoseLoader | None = None,
) -> Result[AdmittedPoseSet, AdmissionError]:
    """Freeze a standalone or recipe-owned PoseMotion through the same source boundary."""

    try:
        return Ok(_admit_pose_motion(motion, action_name=action_name, ee=ee,
                                    base_path=base_path, remote_loader=remote_loader))
    except AdmissionError as error:
        return Err(error)


def _admit_task(
    task: TaskConfig,
    *,
    base_path: str | Path | None = None,
    remote_loader: RemotePoseLoader | None = None,
) -> AdmittedTask:
    """Validate recipes and freeze every pose source without resolving frames."""

    validate_task(task)
    pose_sets: list[AdmittedPoseSet] = []

    for action in task.actions:
        for motion in action.motion_list:
            pose_sets.extend(
                _admit_motion_pose_sets(
                    motion,
                    action_name=action.name,
                    base_path=base_path,
                    remote_loader=remote_loader,
                )
            )

    lookup = {
        (item.action_name, item.motion_name): item.entries for item in pose_sets if item.ee is None
    }
    admitted_bindings: list[AdmittedPoseBinding] = []
    for action in task.actions:
        if action.special is None:
            continue
        for index, binding in enumerate(action.special.pose_bindings):
            candidate_sets = [
                {entry.name for entry in lookup[(action.name, motion_name)]}
                for motion_name in binding.motions
            ]
            common = set.intersection(*candidate_sets)
            first_entries = lookup[(action.name, binding.motions[0])]
            ordered_common = tuple(
                entry.name for entry in first_entries if entry.name in common
            )
            if not ordered_common:
                raise AdmissionError(
                    f"Action {action.name!r} pose binding {index} has no common "
                    "PoseEntry candidate name"
                )
            admitted_bindings.append(
                AdmittedPoseBinding(
                    action_name=action.name,
                    index=index,
                    motions=binding.motions,
                    candidate_names=ordered_common,
                )
            )

    return AdmittedTask(
        task=task,
        pose_sets=tuple(pose_sets),
        pose_bindings=tuple(admitted_bindings),
    )


def admit_task(
    task: TaskConfig,
    *,
    base_path: str | Path | None = None,
    remote_loader: RemotePoseLoader | None = None,
) -> Result[AdmittedTask, AdmissionError | ConfigurationError]:
    """Validate and freeze a Task while keeping every failure explicit."""

    try:
        return Ok(
            _admit_task(
                task,
                base_path=base_path,
                remote_loader=remote_loader,
            )
        )
    except (AdmissionError, ConfigurationError) as error:
        return Err(error)


def load_and_admit_task(
    path: str | Path,
    *,
    remote_loader: RemotePoseLoader | None = None,
) -> Result[AdmittedTask, AdmissionError | ConfigurationError]:
    source = Path(path).resolve()
    loaded = load_task(source)
    match loaded:
        case Err(error):
            return Err(error)
        case Ok(task):
            return admit_task(
                task,
                base_path=source.parent,
                remote_loader=remote_loader,
            )
