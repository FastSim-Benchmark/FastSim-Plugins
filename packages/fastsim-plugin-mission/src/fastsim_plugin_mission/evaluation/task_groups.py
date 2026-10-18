"""Split and run task families as independent batches; never pool their scores."""

from __future__ import annotations

import copy
import fcntl
import hashlib
import re
from pathlib import Path
from urllib.parse import unquote, urlparse

import yaml

from .artifacts import atomic_bytes, read_json, write_json
from .batch import run_batch
from .batch_config import load_config


def _reference(value, base):
    def absolute(path):
        parsed = urlparse(str(path))
        if parsed.scheme not in {"", "file"}:
            return path
        return str((base / unquote(parsed.path)).resolve())

    if isinstance(value, str):
        return absolute(value)
    result = copy.deepcopy(value)
    for key in ("local", "uri"):
        if key in result:
            result[key] = absolute(result[key])
    return result


def split_groups(config_path, output, *, field="task_family"):
    cfg = load_config(config_path)
    base, root = Path(cfg["config_path"]).parent, Path(output).resolve()
    buckets = {}
    for episode in cfg["episodes"]:
        key = episode.get(field)
        if not isinstance(key, str) or not key.strip():
            raise ValueError("Every episode needs a nonempty grouping field: " + field)
        buckets.setdefault(key, []).append(copy.deepcopy(episode))
    root.mkdir(parents=True, exist_ok=True)
    (root / "group-configs").mkdir(exist_ok=True)
    groups, writes, folders = [], [], set()
    for key, episodes in buckets.items():
        folder = (
            key
            if re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}", key)
            else "group-" + hashlib.sha256(key.encode()).hexdigest()[:16]
        )
        if folder in folders:
            raise ValueError("Task group output folder collision")
        folders.add(folder)
        child = copy.deepcopy(cfg)
        for name in ("config_path", "config_sha256"):
            child.pop(name, None)
        for episode in episodes:
            for name in ("source_yaml", "run_yaml", "evaluation_yaml", "initial_snapshot", "fsr"):
                if episode.get(name) is not None:
                    episode[name] = _reference(episode[name], base)
            episode["robot_manifests"] = {
                name: _reference(ref, base) for name, ref in episode.get("robot_manifests", {}).items()
            }
            if episode.get("asset_root"):
                episode["asset_root"] = str((base / episode["asset_root"]).resolve())
        child.update(episodes=episodes, output_directory=str(root / folder))
        child["display"] = dict(child.get("display", {}))
        child["display"]["title"] = (
            child["display"].get("title", "Mission Evaluation") + f" · {key} · {len(episodes)}条"
        )
        path = root / "group-configs" / (folder + ".yaml")
        writes.append((path, yaml.safe_dump(child, sort_keys=False, allow_unicode=True).encode()))
        groups.append(dict(task=key, planned_count=len(episodes), config=str(path), output=str(root / folder)))
    manifest = dict(
        schema="mission-task-groups/1",
        group_by=field,
        source_configuration=cfg["config_path"],
        source_sha256=cfg["config_sha256"],
        groups=groups,
        pooled_scoring=False,
    )
    previous = read_json(root / "groups-manifest.json")
    if previous is not None and previous != manifest:
        raise ValueError("Group directory already belongs to a different configuration")
    for path, data in writes:
        atomic_bytes(path, data)
    write_json(root / "groups-manifest.json", manifest)
    return manifest


def run_groups(config_path, output, *, field="task_family", only=None, resume=False):
    manifest = split_groups(config_path, output, field=field)
    root = Path(output).resolve()
    selected = set(only) if only else {g["task"] for g in manifest["groups"]}
    unknown = selected - {g["task"] for g in manifest["groups"]}
    if unknown:
        raise ValueError(
            "Requested task groups are absent from the source configuration: " + ", ".join(sorted(unknown))
        )
    with (root / "group-runner.lock").open("w") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        status = dict(
            status="running",
            selected_groups=sorted(selected),
            groups=read_json(root / "groups-status.json", {}).get("groups", {}),
        )
        try:
            for group in manifest["groups"]:
                if group["task"] not in selected:
                    continue
                status["active_group"] = group["task"]
                write_json(root / "groups-status.json", status)
                print("TASK_GROUP_START", group["task"], group["planned_count"], flush=True)
                result = run_batch(group["config"], resume=resume)
                status["groups"][group["task"]] = dict(
                    output=group["output"],
                    planned_count=result["planned_count"],
                    completed_count=result["completed_count"],
                    mean_score=result["mean_score"],
                    success_rate=result["success_rate"],
                )
                write_json(root / "groups-status.json", status)
                print("TASK_GROUP_COMPLETE", group["task"], result["mean_score"], result["success_rate"], flush=True)
            status.update(status="complete", active_group=None)
            write_json(root / "groups-status.json", status)
        except BaseException as error:
            status.update(status="stopped_for_diagnosis", error=repr(error))
            write_json(root / "groups-status.json", status)
            raise
    return status
