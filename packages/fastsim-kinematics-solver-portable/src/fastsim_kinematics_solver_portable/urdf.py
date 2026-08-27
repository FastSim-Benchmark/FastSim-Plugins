"""Small, strict URDF tree parser used by the portable serial-chain solver."""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass

from fastsim_kinematics_solver_spi import JointType, KinematicsModelError

_SUPPORTED_TYPES = {item.value: item for item in JointType}


@dataclass(frozen=True, slots=True)
class UrdfJoint:
    name: str
    joint_type: JointType
    parent_link: str
    child_link: str
    origin_xyz_m: tuple[float, float, float]
    origin_rpy_rad: tuple[float, float, float]
    axis_xyz: tuple[float, float, float]
    lower: float | None
    upper: float | None

    @property
    def unit(self) -> str | None:
        if self.joint_type in {JointType.REVOLUTE, JointType.CONTINUOUS}:
            return "rad"
        if self.joint_type is JointType.PRISMATIC:
            return "m"
        return None


@dataclass(frozen=True, slots=True)
class SerialChain:
    base_link: str
    tip_link: str
    joints: tuple[UrdfJoint, ...]

    @property
    def active_joints(self) -> tuple[UrdfJoint, ...]:
        return tuple(joint for joint in self.joints if joint.joint_type is not JointType.FIXED)

    @property
    def active_joint_ids(self) -> tuple[str, ...]:
        return tuple(joint.name for joint in self.active_joints)

    @property
    def active_joint_units(self) -> tuple[str, ...]:
        return tuple(joint.unit for joint in self.active_joints if joint.unit is not None)

    @property
    def conservative_reach_m(self) -> float:
        reach = sum(math.sqrt(sum(value * value for value in joint.origin_xyz_m)) for joint in self.joints)
        for joint in self.active_joints:
            if joint.joint_type is JointType.PRISMATIC:
                assert joint.lower is not None and joint.upper is not None
                reach += max(abs(joint.lower), abs(joint.upper))
        return reach


@dataclass(frozen=True, slots=True)
class UrdfRobotModel:
    name: str
    links: frozenset[str]
    joints: tuple[UrdfJoint, ...]

    def select_chain(self, base_link: str, tip_link: str) -> SerialChain:
        if base_link not in self.links:
            raise KinematicsModelError(f"base link {base_link!r} does not exist in URDF")
        if tip_link not in self.links:
            raise KinematicsModelError(f"tip link {tip_link!r} does not exist in URDF")
        if base_link == tip_link:
            return SerialChain(base_link=base_link, tip_link=tip_link, joints=())
        by_child = {joint.child_link: joint for joint in self.joints}
        reverse: list[UrdfJoint] = []
        visited: set[str] = set()
        link = tip_link
        while link != base_link:
            if link in visited:
                raise KinematicsModelError("URDF contains a closed kinematic chain")
            visited.add(link)
            joint = by_child.get(link)
            if joint is None:
                raise KinematicsModelError(f"no directed chain exists from {base_link!r} to {tip_link!r}")
            reverse.append(joint)
            link = joint.parent_link
        return SerialChain(base_link=base_link, tip_link=tip_link, joints=tuple(reversed(reverse)))


def parse_urdf(content: str) -> UrdfRobotModel:
    """Parse the tree and joint fields required for deterministic serial-chain kinematics."""

    if type(content) is not str or not content.strip():
        raise KinematicsModelError("URDF content must be a non-empty string")
    try:
        root = ET.fromstring(content)
    except ET.ParseError as error:
        raise KinematicsModelError(f"URDF XML is invalid: {error}") from error
    if root.tag != "robot":
        raise KinematicsModelError("URDF root element must be <robot>")
    name = _required_attribute(root, "name", "robot")
    link_names: list[str] = []
    for element in root.findall("link"):
        link_name = _required_attribute(element, "name", "link")
        if link_name in link_names:
            raise KinematicsModelError(f"URDF contains duplicate link {link_name!r}")
        link_names.append(link_name)
    if not link_names:
        raise KinematicsModelError("URDF must contain at least one link")
    links = frozenset(link_names)
    joints: list[UrdfJoint] = []
    joint_names: set[str] = set()
    child_links: set[str] = set()
    for element in root.findall("joint"):
        joint = _parse_joint(element, links)
        if joint.name in joint_names:
            raise KinematicsModelError(f"URDF contains duplicate joint {joint.name!r}")
        if joint.child_link in child_links:
            raise KinematicsModelError(f"URDF link {joint.child_link!r} has more than one parent joint")
        joint_names.add(joint.name)
        child_links.add(joint.child_link)
        joints.append(joint)
    _validate_acyclic(links, joints)
    return UrdfRobotModel(name=name, links=links, joints=tuple(joints))


def _parse_joint(element: ET.Element, links: frozenset[str]) -> UrdfJoint:
    name = _required_attribute(element, "name", "joint")
    type_name = _required_attribute(element, "type", f"joint {name!r}")
    joint_type = _SUPPORTED_TYPES.get(type_name)
    if joint_type is None:
        raise KinematicsModelError(
            f"joint {name!r} uses unsupported type {type_name!r}; supported: fixed, revolute, continuous, prismatic"
        )
    if element.find("mimic") is not None:
        raise KinematicsModelError(f"joint {name!r} uses unsupported mimic semantics")
    parent_element = element.find("parent")
    child_element = element.find("child")
    if parent_element is None or child_element is None:
        raise KinematicsModelError(f"joint {name!r} requires parent and child elements")
    parent = _required_attribute(parent_element, "link", f"joint {name!r} parent")
    child = _required_attribute(child_element, "link", f"joint {name!r} child")
    if parent not in links or child not in links:
        raise KinematicsModelError(f"joint {name!r} references an unknown parent or child link")
    if parent == child:
        raise KinematicsModelError(f"joint {name!r} cannot connect a link to itself")
    origin = element.find("origin")
    origin_xyz = _vector_attribute(origin, "xyz", (0.0, 0.0, 0.0), f"joint {name!r} origin xyz")
    origin_rpy = _vector_attribute(origin, "rpy", (0.0, 0.0, 0.0), f"joint {name!r} origin rpy")
    axis = (1.0, 0.0, 0.0)
    lower: float | None = None
    upper: float | None = None
    if joint_type is not JointType.FIXED:
        axis = _vector_attribute(element.find("axis"), "xyz", axis, f"joint {name!r} axis")
        norm = math.sqrt(sum(value * value for value in axis))
        if norm < 1e-12:
            raise KinematicsModelError(f"joint {name!r} axis must have non-zero norm")
        axis = tuple(value / norm for value in axis)  # type: ignore[assignment]
    if joint_type in {JointType.REVOLUTE, JointType.PRISMATIC}:
        limit = element.find("limit")
        if limit is None or "lower" not in limit.attrib or "upper" not in limit.attrib:
            raise KinematicsModelError(f"joint {name!r} requires finite lower and upper limits")
        lower = _finite_text(limit.attrib["lower"], f"joint {name!r} lower limit")
        upper = _finite_text(limit.attrib["upper"], f"joint {name!r} upper limit")
        if lower > upper:
            raise KinematicsModelError(f"joint {name!r} lower limit exceeds upper limit")
    return UrdfJoint(
        name=name,
        joint_type=joint_type,
        parent_link=parent,
        child_link=child,
        origin_xyz_m=origin_xyz,
        origin_rpy_rad=origin_rpy,
        axis_xyz=axis,
        lower=lower,
        upper=upper,
    )


def _validate_acyclic(links: frozenset[str], joints: list[UrdfJoint]) -> None:
    by_child = {joint.child_link: joint.parent_link for joint in joints}
    for start in links:
        visited: set[str] = set()
        current = start
        while current in by_child:
            if current in visited:
                raise KinematicsModelError("URDF contains a closed kinematic chain")
            visited.add(current)
            current = by_child[current]


def _required_attribute(element: ET.Element, name: str, label: str) -> str:
    value = element.attrib.get(name)
    if value is None or not value.strip():
        raise KinematicsModelError(f"{label} requires non-empty {name!r}")
    return value.strip()


def _vector_attribute(
    element: ET.Element | None,
    name: str,
    default: tuple[float, float, float],
    label: str,
) -> tuple[float, float, float]:
    if element is None or name not in element.attrib:
        return default
    parts = element.attrib[name].split()
    if len(parts) != 3:
        raise KinematicsModelError(f"{label} must contain exactly three numbers")
    values = tuple(_finite_text(part, label) for part in parts)
    return values  # type: ignore[return-value]


def _finite_text(value: str, label: str) -> float:
    try:
        result = float(value)
    except ValueError as error:
        raise KinematicsModelError(f"{label} must be numeric") from error
    if not math.isfinite(result):
        raise KinematicsModelError(f"{label} must be finite")
    return result


__all__ = ("SerialChain", "UrdfJoint", "UrdfRobotModel", "parse_urdf")
