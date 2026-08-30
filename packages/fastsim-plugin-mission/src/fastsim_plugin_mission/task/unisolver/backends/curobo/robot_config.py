from __future__ import annotations

import copy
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
    if isinstance(extra_links, Mapping) and "attached_object" in extra_links:
        allocations = kinematics.setdefault("extra_collision_spheres", {})
        if not isinstance(allocations, MutableMapping):
            raise ConfigurationError("robot_cfg.kinematics.extra_collision_spheres must be a mapping")
        allocations["attached_object"] = config.attached_object_sphere_budget
        attached_link = extra_links["attached_object"]
        if isinstance(attached_link, Mapping):
            raw_tool_frames = kinematics.get("tool_frames", ())
            if not isinstance(raw_tool_frames, (list, tuple)) or any(
                not isinstance(item, str) or not item for item in raw_tool_frames
            ):
                raise ConfigurationError("robot_cfg.kinematics.tool_frames must be a string list")
            tool_frames = list(raw_tool_frames)
            parent_link = attached_link.get("parent_link_name")
            for link_name in (parent_link, "attached_object"):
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
