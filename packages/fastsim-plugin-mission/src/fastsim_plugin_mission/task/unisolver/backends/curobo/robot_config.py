from __future__ import annotations

import copy
from collections.abc import Mapping
from pathlib import Path
from typing import Any

import yaml

from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError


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
        raise ConfigurationError(
            "cuRobo robot config requires robot_cfg.kinematics"
        ) from exc

    if config_dir is not None:
        for key in ("urdf_path", "asset_root_path"):
            value = kinematics.get(key)
            if value and not Path(value).is_absolute():
                kinematics[key] = str((config_dir / value).resolve())

    cspace_names = tuple(kinematics.get("cspace", {}).get("joint_names", ()))
    unknown = sorted(set(config.locked_joints) - set(cspace_names))
    if unknown:
        raise ConfigurationError(
            f"locked joints are outside robot cspace: {unknown}; available={list(cspace_names)}"
        )
    kinematics.setdefault("lock_joints", {}).update(config.locked_joints)
    return result
