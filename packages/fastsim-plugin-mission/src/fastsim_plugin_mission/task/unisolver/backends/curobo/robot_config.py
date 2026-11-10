from __future__ import annotations

import copy
import math
from collections.abc import Mapping, MutableMapping
from pathlib import Path
from typing import Any
from xml.etree import ElementTree

import yaml

from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


def _local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _resolved_urdf_overlay_joints(
    kinematics: Mapping[str, Any],
    *,
    config_dir: Path | None,
) -> tuple[Path, frozenset[str]]:
    raw_path = kinematics.get("urdf_path")
    if not isinstance(raw_path, (str, Path)) or not str(raw_path):
        raise ConfigurationError("locked joints outside robot cspace require a resolved robot_cfg.kinematics.urdf_path")
    urdf_path = Path(raw_path).expanduser()
    if not urdf_path.is_absolute():
        if config_dir is None:
            raise ConfigurationError(
                "locked joints outside robot cspace require an absolute urdf_path for mapping configs"
            )
        urdf_path = config_dir / urdf_path
    urdf_path = urdf_path.resolve()
    if not urdf_path.is_file():
        raise ConfigurationError(f"cuRobo robot URDF does not exist: {urdf_path}")

    try:
        root = ElementTree.parse(urdf_path).getroot()
    except (ElementTree.ParseError, OSError) as exc:
        raise ConfigurationError(f"failed to parse cuRobo robot URDF: {urdf_path}") from exc
    if not isinstance(root.tag, str) or _local_name(root.tag) != "robot":
        raise ConfigurationError(f"cuRobo robot URDF root must be <robot>: {urdf_path}")

    base_link = kinematics.get("base_link")
    if not isinstance(base_link, str) or not base_link:
        raise ConfigurationError("locked joints outside robot cspace require robot_cfg.kinematics.base_link")

    joints_by_parent: dict[str, list[tuple[str, str, str, bool]]] = {}
    seen_names: set[str] = set()
    for element in root.iter():
        if not isinstance(element.tag, str) or _local_name(element.tag) != "joint":
            continue
        name = element.get("name", "")
        joint_type = element.get("type", "")
        parent = next(
            (
                child.get("link", "")
                for child in element
                if isinstance(child.tag, str) and _local_name(child.tag) == "parent"
            ),
            "",
        )
        child_link = next(
            (
                child.get("link", "")
                for child in element
                if isinstance(child.tag, str) and _local_name(child.tag) == "child"
            ),
            "",
        )
        mimic = any(isinstance(child.tag, str) and _local_name(child.tag) == "mimic" for child in element)
        if not name or not joint_type or not parent or not child_link:
            raise ConfigurationError(f"cuRobo robot URDF contains an incomplete joint: {urdf_path}")
        if name in seen_names:
            raise ConfigurationError(f"cuRobo robot URDF contains duplicate joint name {name!r}: {urdf_path}")
        seen_names.add(name)
        joints_by_parent.setdefault(parent, []).append((name, joint_type, child_link, mimic))

    reachable_links = {base_link}
    pending = [base_link]
    eligible: set[str] = set()
    while pending:
        parent = pending.pop()
        for name, joint_type, child_link, mimic in joints_by_parent.get(parent, ()):
            if joint_type != "fixed" and not mimic:
                eligible.add(name)
            if child_link not in reachable_links:
                reachable_links.add(child_link)
                pending.append(child_link)
    return urdf_path, frozenset(eligible)


def load_robot_config(config: CuroboConfig) -> dict[str, Any]:
    source = config.robot_config
    config_dir: Path | None = None
    if isinstance(source, Mapping):
        result = copy.deepcopy(dict(source))
    else:
        path = Path(source).expanduser().resolve()
        if not path.is_file():
            raise ConfigurationError(f"cuRobo robot config does not exist: {path}")
        config_dir = path.parent
        with path.open("r", encoding="utf-8") as stream:
            loaded = yaml.safe_load(stream)
        if not isinstance(loaded, dict):
            raise ConfigurationError("cuRobo robot config must contain a mapping")
        result = loaded

    try:
        kinematics = result["robot_cfg"]["kinematics"]
    except (KeyError, TypeError) as exc:
        raise ConfigurationError("cuRobo robot config requires robot_cfg.kinematics") from exc

    if config_dir is not None:
        for key in ("urdf_path", "asset_root_path"):
            value = kinematics.get(key)
            if value and not Path(value).is_absolute():
                kinematics[key] = str((config_dir / value).resolve())

    extra_links = kinematics.get("extra_links")
    capacity_anchors = {
        value.get("parent_link_name")
        for name, value in (extra_links.items() if isinstance(extra_links, Mapping) else ())
        if isinstance(value, Mapping) and (name == "attached_object" or name.startswith("attached_object_"))
    }
    if set(config.attached_object_sphere_capacity_overrides) - capacity_anchors:
        raise ConfigurationError("sphere capacity overrides must name declared payload anchors")
    for slot in extra_links if isinstance(extra_links, Mapping) else ():
        if slot != "attached_object" and not slot.startswith("attached_object_"):
            continue
        allocations = kinematics.setdefault("extra_collision_spheres", {})
        if not isinstance(allocations, MutableMapping):
            raise ConfigurationError("robot_cfg.kinematics.extra_collision_spheres must be a mapping")
        anchor = extra_links[slot].get("parent_link_name")
        allocations[slot] = config.attached_object_sphere_capacity_overrides.get(
            anchor, config.attached_object_sphere_budget,
        )
        collision_links = kinematics.get("collision_link_names")
        if collision_links is not None:
            if not isinstance(collision_links, list):
                raise ConfigurationError("robot_cfg.kinematics.collision_link_names must be a list")
            if slot not in collision_links:
                collision_links.append(slot)
        attached_link = extra_links[slot]
        if isinstance(attached_link, Mapping):
            raw_tool_frames = kinematics.get("tool_frames", ())
            if not isinstance(raw_tool_frames, (list, tuple)) or any(
                not isinstance(item, str) or not item for item in raw_tool_frames
            ):
                raise ConfigurationError("robot_cfg.kinematics.tool_frames must be a string list")
            tool_frames = list(raw_tool_frames)
            parent_link = attached_link.get("parent_link_name")
            for link_name in (parent_link, slot):
                if isinstance(link_name, str) and link_name and link_name not in tool_frames:
                    tool_frames.append(link_name)
            kinematics["tool_frames"] = tool_frames

    cspace_names = tuple(kinematics.get("cspace", {}).get("joint_names", ()))
    outside_cspace = sorted(set(config.locked_joints) - set(cspace_names))
    if outside_cspace:
        urdf_path, eligible = _resolved_urdf_overlay_joints(
            kinematics,
            config_dir=config_dir,
        )
        rejected = sorted(set(outside_cspace) - eligible)
        if rejected:
            raise ConfigurationError(
                "locked joints outside robot cspace must be independent movable joints "
                f"reachable from base_link in {urdf_path}: {rejected}"
            )
    kinematics.setdefault("lock_joints", {}).update(config.locked_joints)
    return result


def robot_config_with_locked_joint_positions(
    robot_config: Mapping[str, Any],
    positions: tuple[tuple[str, float], ...],
) -> dict[str, Any]:
    """Copy a resolved config and replace only its existing lock values.

    The YAML/config overlay continues to declare which joints are excluded from
    optimization.  A coherent simulator capture supplies the values used to
    build their fixed cuRobo transforms.  Changing the name set here would also
    change the solver DOF/layout, so that remains a configuration operation.
    """

    if type(positions) is not tuple:
        raise TypeError("positions must be an exact tuple")
    normalized: list[tuple[str, float]] = []
    for item in positions:
        if type(item) is not tuple or len(item) != 2:
            raise TypeError("positions must contain exact (name, value) tuples")
        name, raw_value = item
        if type(name) is not str or not name or name != name.strip():
            raise ValueError("locked joint names must be non-empty exact text")
        if type(raw_value) is not float:
            raise TypeError("locked joint positions must be exact float values")
        value = raw_value
        if not math.isfinite(value):
            raise ValueError("locked joint positions must be finite")
        normalized.append((name, value))
    canonical = tuple(normalized)
    if canonical != tuple(sorted(canonical)) or len({name for name, _ in canonical}) != len(canonical):
        raise ValueError("locked joint positions must be unique and sorted by name")

    candidate = copy.deepcopy(dict(robot_config))
    try:
        kinematics = candidate["robot_cfg"]["kinematics"]
        current = kinematics.get("lock_joints", {})
    except (KeyError, TypeError) as exc:
        raise ConfigurationError("cuRobo robot config requires robot_cfg.kinematics") from exc
    if not isinstance(current, Mapping):
        raise ConfigurationError("robot_cfg.kinematics.lock_joints must be a mapping")
    current_names = tuple(sorted(str(name) for name in current))
    requested_names = tuple(name for name, _ in canonical)
    if requested_names != current_names:
        missing = tuple(name for name in current_names if name not in requested_names)
        unexpected = tuple(name for name in requested_names if name not in current_names)
        raise ConfigurationError(
            "runtime locked-joint state must preserve the configured name set: "
            f"missing={missing!r}, unexpected={unexpected!r}"
        )
    requested = dict(canonical)
    kinematics["lock_joints"] = {
        str(name): requested[str(name)]
        for name in current
    }
    return candidate
