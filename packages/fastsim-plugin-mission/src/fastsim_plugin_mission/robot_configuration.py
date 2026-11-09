"""Three-layer robot assets, compiled before native solver construction.

The URDF owns topology and planning-model position/velocity bounds. Robot assets own
named chains, defaults and costs; solver assets own native tuning/geometry;
solve profiles own the selected coordinates, frames, locks and motion limits.
"""

from __future__ import annotations

import hashlib
import math
from collections.abc import Callable, Mapping
from dataclasses import dataclass
from itertools import pairwise
from pathlib import Path
from typing import Any
from xml.etree import ElementTree as ET

import yaml

from fastsim_plugin_mission.task.errors import ConfigurationError

AssetResolver = Callable[[str, Path | None], Path]
LAYERS = frozenset({"robot", "solver", "profile"})


def _snapshot(value: Any) -> Any:
    """Detach asset containers, including the runtime's frozen mappings/tuples."""
    if isinstance(value, Mapping):
        return {key: _snapshot(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_snapshot(item) for item in value]
    return value


def _object(value: object, path: str, allowed: set[str] | None = None) -> dict[str, Any]:
    if not isinstance(value, Mapping) or any(not isinstance(k, str) or not k for k in value):
        raise ConfigurationError(path, "expected an object with nonempty string keys")
    result = dict(value)
    if allowed is not None and (unknown := set(result) - allowed):
        raise ConfigurationError(path, f"unknown fields: {sorted(unknown)}")
    return result


def _text(value: object, path: str) -> str:
    if not isinstance(value, str) or not value or value != value.strip():
        raise ConfigurationError(path, "expected nonempty exact text")
    return value


def _number(value: object, path: str, *, positive: bool = False) -> float:
    if isinstance(value, bool) or not isinstance(value, (float, int)) or not math.isfinite(value):
        raise ConfigurationError(path, "expected a finite number")
    if positive and value <= 0:
        raise ConfigurationError(path, "expected a positive number")
    return float(value)


def _local_path(value: str, directory: Path | None) -> Path:
    if "://" in value:
        raise ConfigurationError(value, "resolve asset URIs before loading robot configuration")
    path = Path(value).expanduser()
    if not path.is_absolute():
        if directory is None:
            raise ConfigurationError(value, "top-level asset references must be absolute paths")
        path = directory / path
    return path.resolve()


def _composed_profile(document: Mapping[str, Any], selector: str, robot: Mapping[str, Any]) -> dict[str, Any]:
    library = _object(document, "profile", {"schema", "layouts", "speed_modes", "profiles"})
    entries = _object(library.get("profiles"), "profiles")
    if selector not in entries:
        raise ConfigurationError("profile", f"unknown profile {selector!r}")
    selection = _object(entries[selector], selector, {"layout", "speed_mode", "stationary_tolerance"})
    layout_name = _text(selection.get("layout"), f"{selector}.layout")
    speed_name = _text(selection.get("speed_mode"), f"{selector}.speed_mode")
    layouts = _object(library.get("layouts"), "layouts")
    speeds = _object(library.get("speed_modes"), "speed_modes")
    if layout_name not in layouts or speed_name not in speeds:
        raise ConfigurationError(selector, "unknown layout or speed_mode")
    layout = _object(layouts[layout_name], f"layouts.{layout_name}", {"joints", "lock_joints", "base_link", "ee"})
    active = set(_joint_names(layout.get("joints"), f"layouts.{layout_name}.joints"))
    known = set(_object(robot.get("joints"), "robot.joints"))
    speed = _object(speeds[speed_name], f"speed_modes.{speed_name}", {"velocity", "acceleration", "jerk"})
    limits: dict[str, Any] = {}
    for quantity, raw in speed.items():
        values = _object(raw, f"speed_modes.{speed_name}.{quantity}")
        if set(values) - known:
            raise ConfigurationError(speed_name, f"unknown joints in {quantity}")
        for joint, value in values.items():
            _number(value, f"{speed_name}.{quantity}.{joint}", positive=True)
        limits[quantity] = {name: value for name, value in values.items() if name in active}
    if "stationary_tolerance" in selection:
        limits["stationary_tolerance"] = selection["stationary_tolerance"]
    return {"schema": "fastsim-solve-profile/2", **layout, "limits": limits}


def load_solver_assets(
    value: object,
    *,
    resolver: AssetResolver = _local_path,
    resolve_urdf: bool = True,
) -> dict[str, Any]:
    """Snapshot three file references (or inline objects) without creating a solver.

    ``profile.yaml#name`` selects one entry in a profile library. A solver
    fragment selects a shallow native-config variant in that solver asset.
    Resolvers are supplied by launchers, which own URI policy and asset fetching.
    """
    declaration = _object(value, "solver assets", set(LAYERS))
    if set(declaration) != LAYERS:
        raise ConfigurationError("solver assets", "requires exactly robot, solver and profile")
    result: dict[str, Any] = {}
    for layer in ("robot", "solver", "profile"):
        source = declaration[layer]
        directory = None
        selector = ""
        if isinstance(source, str):
            reference, _, selector = source.partition("#")
            path = resolver(reference, None)
            directory = path.parent
            try:
                source = yaml.safe_load(path.read_text(encoding="utf-8"))
            except (OSError, UnicodeError, yaml.YAMLError) as error:
                raise ConfigurationError(layer, f"cannot read {path}: {error}") from error
        document = _snapshot(_object(source, layer))
        if layer == "profile" and document.get("schema") == "fastsim-solve-profiles/3":
            if not selector:
                raise ConfigurationError(layer, "composed profile libraries require a named fragment")
            document = _composed_profile(document, selector, result["robot"])
        elif layer == "profile" and selector:
            library = _object(document, layer, {"schema", "profiles"})
            if library.get("schema") not in {"fastsim-solve-profiles/1", "fastsim-solve-profiles/2"}:
                raise ConfigurationError(layer, "expected fastsim-solve-profiles/1 or /2")
            entries = _object(library.get("profiles"), "profiles")
            if selector not in entries:
                raise ConfigurationError(layer, f"unknown profile {selector!r}")
            version = library["schema"].rsplit("/", 1)[1]
            document = {"schema": f"fastsim-solve-profile/{version}", **_object(entries[selector], selector)}
        elif layer == "solver":
            variants = _object(document.pop("variants", {}), "solver.variants")
            if selector:
                if selector not in variants:
                    raise ConfigurationError(layer, f"unknown solver variant {selector!r}")
                document["config"] = {
                    **_object(document.get("config", {}), "solver.config"),
                    **_object(variants[selector], f"solver.variants.{selector}"),
                }
        elif selector:
            raise ConfigurationError(layer, "fragments are only supported for solver/profile assets")
        if layer == "robot" and resolve_urdf:
            document["urdf"] = str(resolver(_text(document.get("urdf"), "robot.urdf"), directory))
        result[layer] = document
    return result


@dataclass(frozen=True)
class CompiledRobotSolver:
    backend: str
    role: str
    config: Mapping[str, Any]
    robot_key: str
    trajectory_limits: Mapping[str, Any] | None = None
    robot_reference_link: str | None = None


@dataclass(frozen=True)
class _Joint:
    parent: str
    child: str
    unit: str
    lower: float | None
    upper: float | None
    velocity: float


def _read_urdf(
    path: Path, expected: str,
) -> tuple[dict[str, _Joint], dict[str, str], set[str], dict[str, tuple[str, float, float]]]:
    try:
        payload = path.read_bytes()
        if hashlib.sha256(payload).hexdigest() != expected:
            raise ConfigurationError("robot.urdf_sha256", "URDF content digest mismatch")
        root = ET.fromstring(payload)
    except (OSError, ET.ParseError) as error:
        raise ConfigurationError("robot.urdf", str(error)) from error
    if root.tag != "robot":
        raise ConfigurationError("robot.urdf", "expected a URDF robot element")
    links = {e.attrib["name"] for e in root.findall("link")}
    parents: dict[str, str] = {}
    joints = {}
    mimics = {}
    seen = set()
    for element in root.findall("joint"):
        name = _text(element.get("name"), "URDF joint name")
        parent, child = element.find("parent"), element.find("child")
        if parent is None or child is None:
            raise ConfigurationError(name, "URDF joint requires parent and child")
        p, c = parent.get("link", ""), child.get("link", "")
        if name in seen or c in parents or p not in links or c not in links:
            raise ConfigurationError(name, "invalid or duplicate URDF topology")
        seen.add(name)
        parents[c] = p
        kind = element.get("type")
        mimic = element.find("mimic")
        if mimic is not None:
            try:
                mimics[name] = (
                    _text(mimic.get("joint"), name),
                    _number(float(mimic.get("multiplier", "1")), name),
                    _number(float(mimic.get("offset", "0")), name),
                )
            except ValueError as error:
                raise ConfigurationError(name, "invalid URDF mimic rule") from error
        if kind == "fixed" or mimic is not None:
            continue
        if kind not in {"revolute", "continuous", "prismatic"}:
            raise ConfigurationError(name, "only independent scalar joints are supported")
        limit = element.find("limit")
        if limit is None:
            raise ConfigurationError(name, "URDF requires a velocity limit")
        try:
            velocity = _number(float(limit.attrib["velocity"]), name, positive=True)
            lower = None if kind == "continuous" else _number(float(limit.attrib["lower"]), name)
            upper = None if kind == "continuous" else _number(float(limit.attrib["upper"]), name)
        except (KeyError, ValueError) as error:
            raise ConfigurationError(name, "invalid URDF position/velocity limits") from error
        if lower is not None and upper is not None and lower > upper:
            raise ConfigurationError(name, "inverted URDF position limits")
        joints[name] = _Joint(p, c, "m" if kind == "prismatic" else "rad", lower, upper, velocity)
    if len(links - set(parents)) != 1:
        raise ConfigurationError("robot.urdf", "expected one connected link tree")
    for link in links:
        visited = set()
        while link in parents:
            if link in visited:
                raise ConfigurationError("robot.urdf", "cyclic link tree")
            visited.add(link)
            link = parents[link]
    for name in mimics:
        target = name
        visited = set()
        while target in mimics:
            if target in visited:
                raise ConfigurationError(name, "cyclic URDF mimic rules")
            visited.add(target)
            target = mimics[target][0]
        if target not in joints:
            raise ConfigurationError(name, "URDF mimic must resolve to an independent joint")
    return joints, parents, links, mimics


def _position(value: object, name: str, joint: _Joint) -> float:
    number = _number(value, name)
    if (joint.lower is not None and number < joint.lower) or (joint.upper is not None and number > joint.upper):
        raise ConfigurationError(name, "position exceeds URDF bounds")
    return number


def _limits(
    raw: object,
    chains: Mapping[str, tuple[str, ...]],
    active: tuple[str, ...],
    quantity: str,
) -> dict[str, float]:
    result: dict[str, float] = {}
    for selector, value in _object(raw, f"profile.limits.{quantity}").items():
        names = chains.get(selector, (selector,))
        if set(names) - set(active):
            raise ConfigurationError(quantity, f"limit selector {selector!r} includes inactive/unknown joints")
        for name in names:
            if name in result:
                raise ConfigurationError(quantity, f"overlapping limit selectors for {name}")
            result[name] = _number(value, f"{quantity}.{selector}", positive=True)
    return result


def _curobo_payload_slots(
    kinematics: dict[str, Any], attachments: dict[str, Any], *,
    links: set[str], below: Callable[[str], bool], budget: object, capacities: object = None,
) -> tuple[str, ...]:
    """Compile robot-wide payload topology before pruning inactive joint paths."""
    path = "solver.kinematics"
    slots = _object(kinematics.get("extra_links", {}), f"{path}.extra_links")
    anchors: dict[str, str] = {}
    identity = [0, 0, 0, 1, 0, 0, 0]
    for name, raw in slots.items():
        slot_path = f"{path}.extra_links.{name}"
        if (name != "attached_object" and not name.startswith("attached_object_")) or name in links:
            raise ConfigurationError(
                slot_path, "only distinct attached_object or attached_object_* payload slots allowed"
            )
        slot = _object(raw, slot_path, {
            "link_name", "parent_link_name", "joint_name", "joint_type", "fixed_transform",
        })
        anchor = _text(slot.get("parent_link_name"), slot_path)
        transform = slot.get("fixed_transform")
        if (slot.get("link_name") != name or slot.get("joint_type") != "FIXED"
                or not isinstance(transform, list) or len(transform) != 7
                or [_number(value, slot_path) for value in transform] != identity):
            raise ConfigurationError(slot_path, "payload slot must be an identity FIXED link with its declared name")
        _text(slot.get("joint_name"), slot_path)
        if anchor not in links or not below(anchor):
            raise ConfigurationError(slot_path, "payload anchor must be a URDF link descending from base_link")
        if anchor in anchors:
            raise ConfigurationError(slot_path, "each payload anchor requires exactly one collision slot")
        anchors[anchor] = name
        slots[name] = slot
    contacts: dict[str, list[str]] = {}
    for anchor, ignored in attachments.items():
        if anchor not in links or not below(anchor):
            raise ConfigurationError(
                "solver.attachments", "payload anchor must be a URDF link descending from base_link"
            )
        if (not isinstance(ignored, list) or any(not isinstance(name, str) or name not in links for name in ignored)
                or len(set(ignored)) != len(ignored) or any(not below(name) for name in ignored)):
            raise ConfigurationError("solver.attachments", "expected an anchor-to-unique-contact-link list mapping")
        contacts[anchor] = ignored
    for anchor in sorted(contacts):
        if anchor in anchors:
            continue
        name = "attached_object" if len(set(contacts) | set(anchors)) == 1 else f"attached_object_{anchor}"
        if name in slots or name in links:
            raise ConfigurationError("solver.attachments", f"generated payload slot {name!r} conflicts with a link")
        slots[name] = {
            "parent_link_name": anchor, "link_name": name, "joint_type": "FIXED",
            "fixed_transform": identity.copy(), "joint_name": f"{name}_joint",
        }
        anchors[anchor] = name
    joint_names = [slot["joint_name"] for slot in slots.values()]
    if len(set(joint_names)) != len(joint_names):
        raise ConfigurationError(path, "payload slot joint names must be unique")
    allocations = _object(kinematics.get("extra_collision_spheres", {}), f"{path}.extra_collision_spheres")
    if set(allocations) - set(slots):
        raise ConfigurationError(path, "extra_collision_spheres must name declared payload slots")
    if slots and (type(budget) is not int or budget < 1):
        raise ConfigurationError("solver.config.attached_object_sphere_budget", "expected a positive integer")
    capacities = _object(
        {} if capacities is None else capacities, "solver.config.attached_object_sphere_capacity_overrides",
    )
    if set(capacities) - set(anchors):
        raise ConfigurationError(path, "sphere capacity overrides must name declared payload anchors")
    for capacity in capacities.values():
        if type(capacity) is not int or type(budget) is not int or not 1 <= capacity <= budget:
            raise ConfigurationError(path, "payload anchor capacity must be positive and within the sphere budget")
    for name, capacity in allocations.items():
        if type(capacity) is not int or capacity != capacities.get(slots[name]["parent_link_name"], budget):
            raise ConfigurationError(path, f"payload slot {name!r} capacity must equal its configured anchor capacity")
    if not slots:
        return ()
    spheres = _object(kinematics.get("collision_spheres", {}), f"{path}.collision_spheres")
    ignores = _object(kinematics.get("self_collision_ignore", {}), f"{path}.self_collision_ignore")
    collision_links = kinematics.setdefault("collision_link_names", [])
    if not isinstance(collision_links, list):
        raise ConfigurationError(path, "collision_link_names must be a list")
    for anchor, name in anchors.items():
        if spheres.get(name, []) != []:
            raise ConfigurationError(
                path, "payload slot spheres are populated from captured geometry, not static proxies"
            )
        ignored = ignores.get(name, [])
        if (not isinstance(ignored, list)
                or any(not isinstance(contact, str) or contact not in links for contact in ignored)):
            raise ConfigurationError(path, "payload contact exclusions must name URDF links, not other payload slots")
        ignores[name] = list(dict.fromkeys((*ignored, *contacts.get(anchor, []))))
        spheres[name] = []
        allocations[name] = capacities.get(anchor, budget)
        if name not in collision_links:
            collision_links.append(name)
    kinematics.update(extra_links=slots, extra_collision_spheres=allocations,
                      collision_spheres=spheres, self_collision_ignore=ignores)
    return tuple(anchors)


def compile_solver_assets(value: object) -> CompiledRobotSolver:
    """Validate and adapt a frozen three-layer declaration to one native backend."""
    assets = load_solver_assets(value)
    captured_locks = assets["profile"].get("schema") == "fastsim-solve-profile/2"
    if captured_locks:
        assets = _compile_explicit_joint_assets(assets)
    robot = _object(assets["robot"], "robot", {
        "schema", "id", "urdf", "urdf_sha256", "joints", "chains", "effectors", "reference_link",
    })
    solver = _object(assets["solver"], "solver", {"schema", "backend", "config", "kinematics", "attachments"})
    profile = _object(assets["profile"], "profile", {"schema", "chain", "base_link", "ee", "lock_joints", "limits"})
    for document, label, schema in (
        (robot, "robot", "fastsim-robot/1"),
        (solver, "solver", "fastsim-solver/1"),
        (profile, "profile", "fastsim-solve-profile/1"),
    ):
        if document.get("schema") != schema:
            raise ConfigurationError(label, f"expected {schema}")
    identity = _text(robot.get("id"), "robot.id")
    digest = _text(robot.get("urdf_sha256"), "robot.urdf_sha256")
    urdf = Path(robot["urdf"])
    joints, parents, links, mimics = _read_urdf(urdf, digest)
    raw_joints = _object(robot.get("joints"), "robot.joints")
    if set(raw_joints) != set(joints):
        raise ConfigurationError("robot.joints", "must name every independent movable URDF joint exactly once")
    defaults, weights = {}, {}
    for name, raw in raw_joints.items():
        item = _object(raw, f"robot.joints.{name}", {"default", "weight"})
        defaults[name] = _position(item.get("default", 0.0), name, joints[name])
        weights[name] = _number(item.get("weight", 1.0), f"{name}.weight", positive=True)
    chains = {}
    for name, raw in _object(robot.get("chains"), "robot.chains").items():
        if (
            not isinstance(raw, (list, tuple))
            or not raw
            or any(not isinstance(n, str) for n in raw)
            or len(set(raw)) != len(raw)
            or set(raw) - set(joints)
            or name in joints
        ):
            raise ConfigurationError(
                f"robot.chains.{name}", "expected unique known joints; chain names must not be joints"
            )
        chains[name] = tuple(raw)
    chain = _text(profile.get("chain"), "profile.chain")
    if chain not in chains:
        raise ConfigurationError("profile.chain", f"unknown chain {chain!r}")
    explicit_locks = _object(profile.get("lock_joints", {}), "profile.lock_joints")
    if set(explicit_locks) - set(joints):
        raise ConfigurationError("profile.lock_joints", "unknown or mimic joint")
    locks = {n: defaults[n] for n in joints if n not in chains[chain]}
    locks.update({n: _position(v, n, joints[n]) for n, v in explicit_locks.items()})
    active = tuple(n for n in chains[chain] if n not in locks)
    if not active:
        raise ConfigurationError("profile.chain", "at least one joint must remain active")
    base, ee = (_text(profile.get(k), f"profile.{k}") for k in ("base_link", "ee"))
    if base not in links or ee not in links:
        raise ConfigurationError("profile", "base_link and ee must be URDF links")

    def below(link: str) -> bool:
        while link != base and link in parents:
            link = parents[link]
        return link == base

    if not below(ee) or any(not below(joints[n].parent) for n in active):
        raise ConfigurationError("profile", "EE and active joints must descend from base_link")
    raw_limits = _object(
        profile.get("limits", {}), "profile.limits", {"velocity", "acceleration", "jerk", "stationary_tolerance"}
    )
    limits = {q: _limits(raw_limits.get(q, {}), chains, active, q) for q in ("velocity", "acceleration", "jerk")}
    for name in active:
        limits["velocity"].setdefault(name, joints[name].velocity)
        if limits["velocity"][name] > joints[name].velocity:
            raise ConfigurationError(f"profile.limits.velocity.{name}", "cannot exceed the URDF velocity limit")
    backend = _text(solver.get("backend"), "solver.backend")
    if backend not in {"curobo", "lula", "fastsim_navigation", "wholebody_qp"}:
        raise ConfigurationError("solver.backend", f"unsupported backend {backend!r}")
    if backend == "wholebody_qp":
        if limits["acceleration"] or limits["jerk"]:
            raise ConfigurationError("profile.limits", "wholebody_qp has no hard acceleration/jerk limit API")
    else:
        for quantity in ("acceleration", "jerk"):
            if set(limits[quantity]) != set(active):
                raise ConfigurationError(f"profile.limits.{quantity}", "requires every active joint")
    reference = robot.get("reference_link")
    if reference is not None or backend == "wholebody_qp":
        reference = _text(reference, "robot.reference_link")
        if reference not in links:
            raise ConfigurationError("robot.reference_link", "must name a URDF link")
    config = _object(solver.get("config", {}), "solver.config")
    reserved = {
        "robot_config",
        "locked_joints",
        "physical_hold_positions",
        "robot_description_path",
        "robot_description",
        "urdf_path",
        "end_effector_frame",
        "robot_root_frame",
        "cspace_velocity_limits",
        "cspace_acceleration_limits",
        "cspace_jerk_limits",
        "joint_weights",
        "tool_frame",
        "reference_link",
        "world_filter_link",
        "joint_motion",
        "joint_velocity_limits",
        "held_joints",
        "held_joint_targets",
        "effectors",
    }
    if set(config) & reserved:
        raise ConfigurationError("solver.config", "robot/profile fields belong in their own layers")
    vectors = {q: [values[n] for n in active] for q, values in limits.items() if values}
    if backend != "curobo" and ("kinematics" in solver or "attachments" in solver):
        raise ConfigurationError("solver", "kinematics/attachments are curobo-only fields")
    trajectory = None
    if backend == "curobo":
        kinematics = _object(
            solver.get("kinematics"),
            "solver.kinematics",
            {
                "collision_link_names",
                "collision_spheres",
                "collision_sphere_buffer",
                "self_collision_ignore",
                "self_collision_buffer",
                "mesh_link_names",
                "load_meshes",
                "use_global_cumul",
                "extra_links",
                "extra_collision_spheres",
            },
        )
        kinematics.setdefault("self_collision_buffer", {})
        kinematics.setdefault("self_collision_ignore", {})
        kinematics.update(
            {
                "format_version": 2.0,
                "urdf_path": str(urdf),
                "asset_root_path": str(urdf.parent),
                "base_link": base,
                "tool_frames": [ee],
                "lock_joints": {n: v for n, v in locks.items() if below(joints[n].parent)},
                "cspace": {
                    "joint_names": list(active),
                    "default_joint_position": [defaults[n] for n in active],
                    "null_space_weight": [weights[n] for n in active],
                    "cspace_distance_weight": [weights[n] for n in active],
                    "velocity_scale": [1.0 for n in active],
                    "max_acceleration": vectors["acceleration"],
                    "max_jerk": vectors["jerk"],
                },
            }
        )
        attachment_anchors = _curobo_payload_slots(
            kinematics, _object(solver.get("attachments", {}), "solver.attachments"),
            links=links, below=below, budget=config.get("attached_object_sphere_budget", 16),
            capacities=config.get("attached_object_sphere_capacity_overrides", {}),
        )
        # cuRobo constructs only the paths needed by tools/collision/mesh links.
        # Locks outside that reduced tree (e.g. wheels represented by chassis
        # spheres) have no native coordinate and must not be sent as cuRobo locks.
        slots = kinematics.get("extra_links", {})
        retained_links = {ee, *attachment_anchors,
                          *(name for name in kinematics.get("collision_link_names", []) if name not in slots),
                          *kinematics.get("mesh_link_names", [])}
        for link in tuple(retained_links):
            if link not in links or not below(link):
                raise ConfigurationError("solver.kinematics", "collision/mesh links must descend from base_link")
            while link != base and link in parents:
                link = parents[link]
                retained_links.add(link)
        kinematics["lock_joints"] = {
            n: v for n, v in locks.items() if joints[n].child in retained_links and below(joints[n].parent)
        }
        config["physical_hold_positions"] = dict(locks)
        config["robot_config"] = {"robot_cfg": {"kinematics": kinematics}}
        config["joint_velocity_limits"] = limits["velocity"]
        role = "arm"
    elif backend == "lula":
        # Lula ignores URDF mimic attributes whose leader is outside c-space.
        # Give those followers explicit fixed rules derived from the same lock.
        lula_locks = dict(locks)
        pending = dict(mimics)
        while pending:
            ready = {n: rule for n, rule in pending.items() if rule[0] in lula_locks}
            if not ready:
                break  # The remaining mimic leaders are active c-space coordinates.
            for name, (leader, multiplier, offset) in ready.items():
                lula_locks[name] = _number(lula_locks[leader] * multiplier + offset, name)
                del pending[name]
        config.update(
            {
                "robot_description_path": None,
                "urdf_path": str(urdf),
                "end_effector_frame": ee,
                "robot_root_frame": base,
                "robot_description": {
                    "api_version": 1.0,
                    "cspace": list(active),
                    "default_q": [defaults[n] for n in active],
                    "acceleration_limits": vectors["acceleration"],
                    "jerk_limits": vectors["jerk"],
                    "cspace_to_urdf_rules": [{"name": n, "rule": "fixed", "value": v} for n, v in lula_locks.items()],
                    "collision_spheres": [],
                },
                **{f"cspace_{q}_limits": tuple(vectors[q]) for q in vectors},
            }
        )
        if captured_locks or locks:
            config["capture_lock_joints"] = tuple(locks)
            config["joint_weights"] = {name: weights[name] for name in active}
        role = "arm"
    elif backend == "wholebody_qp":
        config.update(
            {
                "urdf_path": str(urdf),
                "tool_frame": ee,
                "effectors": _object(robot.get("effectors", {}), "robot.effectors"),
                "joint_motion": {n: {"weight": weights[n], "speed_limit": limits["velocity"][n]} for n in active},
                "held_joints": tuple(locks),
                "held_joint_targets": {} if captured_locks else locks,
            }
        )
        role = "wholebody"
    else:
        if len(active) != 3 or tuple(joints[n].unit for n in active) != ("m", "m", "rad"):
            raise ConfigurationError("profile.chain", "navigation requires ordered planar x/y/yaw coordinates")
        if (ee != joints[active[-1]].child
                or any(joints[second].parent != joints[first].child for first, second in pairwise(active))):
            raise ConfigurationError("profile", "navigation EE must be the final link of the consecutive x/y/yaw chain")
        tolerance = _number(raw_limits.get("stationary_tolerance", 0.001), "stationary_tolerance")
        if tolerance < 0 or any(tolerance > limits["velocity"][n] for n in active):
            raise ConfigurationError("stationary_tolerance", "must be within [0, velocity] for every joint")
        trajectory = {
            "joints": {
                n: {
                    "position_unit": joints[n].unit,
                    "max_velocity": limits["velocity"][n],
                    "max_acceleration": limits["acceleration"][n],
                    "max_jerk": limits["jerk"][n],
                    # These are unwrapped world-navigation coordinates, not
                    # the arm planner's local virtual-base search window.
                    # The runtime owns physical travel-limit admission.
                    "stationary_velocity_tolerance": tolerance,
                }
                for n in active
            }
        }
        role = "navigation"
    if backend != "fastsim_navigation" and "stationary_tolerance" in raw_limits:
        raise ConfigurationError(
            "profile.limits", "stationary_tolerance is only used by navigation time parameterization"
        )
    return CompiledRobotSolver(backend, role, config, f"{identity}:{digest}", trajectory, reference)


def _joint_names(value: object, path: str) -> tuple[str, ...]:
    if not isinstance(value, (list, tuple)):
        raise ConfigurationError(path, "expected an explicit list of joint names")
    names = tuple(_text(name, path) for name in value)
    if len(set(names)) != len(names):
        raise ConfigurationError(path, "duplicate joint names")
    return names


def _compile_explicit_joint_assets(assets: dict[str, Any]) -> dict[str, Any]:
    """Validate the complete v2 inventory before lowering to native model inputs.

    Defaults below are construction seeds only. Runtime planners bind named
    locks from their coherent planning capture; QP retains its initial state.
    """
    robot = _object(assets["robot"], "robot", {
        "schema", "id", "urdf", "urdf_sha256", "joints", "fixed_joints", "mimic_joints", "effectors", "reference_link",
    })
    if robot.get("schema") != "fastsim-robot/2":
        raise ConfigurationError("robot.schema", "explicit profiles require fastsim-robot/2")
    path = Path(robot["urdf"])
    joints, _, _, mimics = _read_urdf(path, _text(robot.get("urdf_sha256"), "robot.urdf_sha256"))
    fixed = {item.get("name") for item in ET.parse(path).getroot().findall("joint") if item.get("type") == "fixed"}
    if set(_joint_names(robot.get("fixed_joints"), "robot.fixed_joints")) != fixed:
        raise ConfigurationError("robot.fixed_joints", "must name every fixed URDF joint exactly once")
    raw_mimics = _object(robot.get("mimic_joints"), "robot.mimic_joints")
    if set(raw_mimics) != set(mimics):
        raise ConfigurationError("robot.mimic_joints", "must name every mimic URDF joint exactly once")
    for name, (leader, multiplier, offset) in mimics.items():
        rule = _object(raw_mimics[name], name, {"joint", "multiplier", "offset"})
        declared = (
            rule.get("joint"), _number(rule.get("multiplier"), f"{name}.multiplier"),
            _number(rule.get("offset"), f"{name}.offset"),
        )
        if declared != (leader, multiplier, offset):
            raise ConfigurationError(name, "mimic declaration differs from URDF")
    raw_joints = _object(robot.get("joints"), "robot.joints")
    if set(raw_joints) != set(joints):
        raise ConfigurationError("robot.joints", "must name every independent movable URDF joint exactly once")
    for name, value in raw_joints.items():
        if set(_object(value, name)) != {"default", "weight"}:
            raise ConfigurationError(name, "explicit joints require default and weight")
    profile = _object(assets["profile"], "profile", {
        "schema", "joints", "base_link", "ee", "lock_joints", "limits",
    })
    active = _joint_names(profile.get("joints"), "profile.joints")
    locked = _joint_names(profile.get("lock_joints"), "profile.lock_joints")
    if not active or set(active) & set(locked) or set(active) | set(locked) != set(joints):
        raise ConfigurationError("profile", "active and locked names must partition every independent joint")
    limits = _object(profile.get("limits"), "profile.limits")
    required = ("velocity",) if assets["solver"].get("backend") == "wholebody_qp" else (
        "velocity", "acceleration", "jerk",
    )
    for quantity in required:
        if set(_object(limits.get(quantity), f"profile.limits.{quantity}")) != set(active):
            raise ConfigurationError(quantity, "must explicitly name every active joint; group selectors are forbidden")
    return {
        "robot": {
            "schema": "fastsim-robot/1", "id": robot["id"], "urdf": robot["urdf"],
            "urdf_sha256": robot["urdf_sha256"], "joints": robot["joints"], "chains": {"selected": list(active)},
            "effectors": robot.get("effectors", {}),
            **({"reference_link": robot["reference_link"]} if "reference_link" in robot else {}),
        },
        "solver": assets["solver"],
        "profile": {
            "schema": "fastsim-solve-profile/1", "chain": "selected", "base_link": profile["base_link"],
            "ee": profile["ee"], "limits": limits,
            "lock_joints": {name: raw_joints[name]["default"] for name in locked},
        },
    }


__all__ = ["CompiledRobotSolver", "compile_solver_assets", "load_solver_assets"]
