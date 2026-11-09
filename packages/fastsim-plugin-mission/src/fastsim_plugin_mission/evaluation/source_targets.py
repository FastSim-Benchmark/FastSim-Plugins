"""Deterministic source-plan target reconstruction, never runtime evidence.

Only the authored Run, native typed Motions and source robot descriptors/URDFs
are read. No solver, simulator, policy prediction or recorded final state is
consulted. Unknown source states remain unknown until explicitly overwritten.
"""

from __future__ import annotations

import hashlib
import json
import math
import posixpath
import xml.etree.ElementTree as ET
from collections.abc import Mapping
from contextlib import suppress
from dataclasses import dataclass, field
from urllib.parse import urlsplit, urlunsplit

import yaml

from ..task.motions.models import (
    CuroboAttachmentMotion,
    FluidMotion,
    JointMotion,
    MultiPoseMotion,
    NavigationMotion,
    PhysicalAttachmentMotion,
    PoseMotion,
)
from ..task.pose.models import PoseEntry, PoseTarget
from ..task.unisolver.core.models import Transform


def _xyz(raw):
    result = tuple(float(x) for x in raw)
    if len(result) != 3 or not all(math.isfinite(x) for x in result):
        raise ValueError("Source transform needs three finite coordinates")
    return result


def _axis_rotation(axis, angle):
    x, y, z = _xyz(axis)
    norm = math.sqrt(x * x + y * y + z * z)
    if norm <= 1e-12 or not math.isfinite(angle):
        raise ValueError("Source joint axis/angle is invalid")
    s = math.sin(angle / 2) / norm
    return Transform(quaternion=(math.cos(angle / 2), x * s, y * s, z * s))


def _origin(element):
    if element is None:
        return Transform()
    xyz = _xyz(element.get("xyz", "0 0 0").split())
    roll, pitch, yaw = _xyz(element.get("rpy", "0 0 0").split())
    rotation = _axis_rotation((0, 0, 1), yaw).compose(_axis_rotation((0, 1, 0), pitch))
    rotation = rotation.compose(_axis_rotation((1, 0, 0), roll))
    return Transform(xyz, rotation.quaternion)


def _scene_pose(raw):
    raw = raw or {}
    x, y, z, w = raw.get("quat_xyzw", (0, 0, 0, 1))
    return Transform(tuple(raw.get("xyz_m", (0, 0, 0))), (w, x, y, z))


def _entry(raw):
    if hasattr(raw, "position"):
        return Transform(raw.position, raw.quaternion)
    value = PoseEntry(raw.get("name", "goal"), tuple(raw["position"]), tuple(raw["quaternion"]))
    return Transform(value.position, value.quaternion)


def _output_pose(value):
    w, x, y, z = value.quaternion
    return dict(xyz_m=list(value.position), quat_xyzw=[x, y, z, w])


def _logical_uri(uri, base_uri):
    if urlsplit(uri).scheme:
        return uri
    parsed = urlsplit(base_uri)
    path = posixpath.normpath(posixpath.join(posixpath.dirname(parsed.path), uri))
    return urlunsplit((parsed.scheme, parsed.netloc, path, "", ""))


class SourceURDF:
    """Strict tree FK in URDF metres; root pose is supplied separately."""

    def __init__(self, text):
        root = ET.fromstring(text)
        if root.tag != "robot":
            raise ValueError("Expected an authored URDF robot")
        links = [node.get("name") for node in root.findall("link")]
        if not links or None in links or len(set(links)) != len(links):
            raise ValueError("Source URDF links must be unique")
        self.links = set(links)
        self.joints = {}
        self.parents = {}
        for node in root.findall("joint"):
            name = node.get("name")
            parent, child = node.find("parent"), node.find("child")
            if not name or name in self.joints or parent is None or child is None:
                raise ValueError("Source URDF joints must have unique names and endpoints")
            a, b = parent.get("link"), child.get("link")
            if a not in self.links or b not in self.links or b in self.parents:
                raise ValueError("Source URDF must be a single-parent link tree")
            axis = node.find("axis")
            mimic = node.find("mimic")
            record = dict(
                name=name,
                kind=node.get("type"),
                parent=a,
                child=b,
                origin=_origin(node.find("origin")),
                axis=_xyz((axis.get("xyz", "1 0 0") if axis is not None else "1 0 0").split()),
                mimic=dict(mimic.attrib) if mimic is not None else None,
            )
            if record["kind"] not in {"fixed", "revolute", "continuous", "prismatic"}:
                raise ValueError("Unsupported source URDF joint type: " + str(record["kind"]))
            self.joints[name] = record
            self.parents[b] = record
        roots = self.links - set(self.parents)
        if len(roots) != 1:
            raise ValueError("Source URDF needs exactly one root link")
        self.root = roots.pop()
        for link in self.links:
            self.chain(link)

    def chain(self, link):
        if link not in self.links:
            raise ValueError("Unknown source URDF frame: " + str(link))
        result, seen = [], set()
        while link in self.parents:
            if link in seen:
                raise ValueError("Source URDF contains a cycle")
            seen.add(link)
            joint = self.parents[link]
            result.append(joint)
            link = joint["parent"]
        if link != self.root:
            raise ValueError("Source URDF is disconnected")
        return tuple(reversed(result))

    def joint_value(self, name, positions, seen=()):
        if name in seen:
            raise ValueError("Source URDF mimic contains a cycle")
        joint = self.joints[name]
        if joint["mimic"]:
            mimic = joint["mimic"]
            source = mimic["joint"]
            if source not in self.joints:
                raise ValueError("Source URDF mimic names an unknown joint")
            value = self.joint_value(source, positions, (*seen, name))
            return value * float(mimic.get("multiplier", 1)) + float(mimic.get("offset", 0))
        value = positions.get(name)
        if value is None or not math.isfinite(value):
            raise ValueError("Source joint state is unknown: " + name)
        return value

    def pose(self, link, positions):
        result = Transform()
        for joint in self.chain(link):
            result = result.compose(joint["origin"])
            if joint["kind"] == "fixed":
                continue
            value = self.joint_value(joint["name"], positions)
            if joint["kind"] == "prismatic":
                axis = joint["axis"]
                norm = math.sqrt(sum(x * x for x in axis))
                if norm <= 1e-12:
                    raise ValueError("Source prismatic axis is invalid")
                step = Transform(tuple(x * value / norm for x in axis))
            else:
                step = _axis_rotation(joint["axis"], value)
            result = result.compose(step)
        return result


@dataclass
class _State:
    positions: dict = field(default_factory=dict)
    overrides: dict = field(default_factory=dict)

    def clone(self):
        return _State(dict(self.positions), dict(self.overrides))


class SourceTargetResolver:
    """Resolve explicit object targets first, otherwise a source rigid grasp."""

    def __init__(self, source, tape, read_resource=None, read_goal=None, *, robot_manifests=None):
        self.source, self.tape = source, tuple(tape)
        self.read_resource, self.read_goal = read_resource, read_goal
        self.robot_manifests = robot_manifests or {}
        self.config = source.get("plugins", {}).get("mission", {})
        self.scene = source["scenario"]["scene"]
        self.models = {}
        self.model_aliases = {}
        self.object_timeline = {}
        self.static_frames = {}
        self.source_sha256 = hashlib.sha256(
            json.dumps(source, sort_keys=True, separators=(",", ":"), ensure_ascii=False).encode()
        ).hexdigest()
        ordinals = [item.ordinal for item in self.tape]
        if ordinals != sorted(set(ordinals)):
            raise ValueError("Source motion tape ordinals must be unique and ordered")

    def _read(self, uri, *, base_uri=None):
        if self.read_resource is None:
            raise ValueError("Source kinematics requires the native resource reader")
        value = self.read_resource(uri, base_uri=base_uri)
        if not isinstance(value, Mapping) or not isinstance(value.get("text"), str):
            raise ValueError("Native resource reader must return uri/sha256/text")
        actual = hashlib.sha256(value["text"].encode()).hexdigest()
        if actual != value.get("sha256"):
            raise ValueError("Source resource SHA256 mismatch: " + uri)
        return dict(value)

    def _entity(self, alias):
        name = self.config.get("bindings", {}).get(alias, alias)
        if name.startswith("robots."):
            name = name[7:]
        if name not in self.scene["robots"]:
            raise ValueError("Unbound source robot: " + alias)
        return name

    def _model(self, alias):
        entity = self._entity(alias)
        if alias in self.model_aliases:
            return self.model_aliases[alias]
        robot_cfg = self.config.get("config", {}).get("robots", {}).get(alias)
        if not robot_cfg or not robot_cfg.get("model"):
            raise ValueError("Source robot has no authored kinematic descriptor: " + alias)
        descriptor = self._read(robot_cfg["model"])
        model = yaml.safe_load(descriptor["text"])
        if model.get("schema") != "fastsim-robot/2":
            raise ValueError("Source kinematic descriptor must use fastsim-robot/2")
        resource = self._read(model["urdf"], base_uri=descriptor.get("uri", robot_cfg["model"]))
        if not model.get("urdf_sha256") or resource["sha256"] != model["urdf_sha256"]:
            raise ValueError("Source URDF differs from its descriptor SHA256")
        tree = SourceURDF(resource["text"])
        native = self.robot_manifests.get("robots." + entity, self.robot_manifests.get(entity))
        native_initial = None
        if isinstance(native, Mapping):
            native_initial = native.get("initial_state", native.get("defaults", {}).get("initial_state"))
        if native_initial is not None:
            # Core initializes undeclared positions of declared native joints
            # to zero. Planner-model defaults are a different configuration.
            positions = {name: 0.0 for name in native.get("semantics", {}).get("joints", ())}
            default_source = "native_component_defaults_and_zero_for_undeclared_positions"
            for name, value in native_initial.get("joints", {}).items():
                positions[name] = float(value.get("position", 0) if isinstance(value, Mapping) else value)
        else:
            positions = {
                name: float(value["default"])
                for name, value in model.get("joints", {}).items()
                if isinstance(value, Mapping) and "default" in value
            }
            default_source = "source_robot_descriptor_defaults_fallback"
        defaults = dict(positions)
        authored = self.scene["robots"][entity]
        for name, value in authored.get("initial_state", {}).get("joints", {}).items():
            positions[name] = float(value.get("position", 0) if isinstance(value, Mapping) else value)
        if any(not math.isfinite(value) for value in positions.values()):
            raise ValueError("Source initial joint positions must be finite")
        result = dict(
            tree=tree,
            root=_scene_pose(authored.get("pose")),
            initial=positions,
            reference_link=model.get("reference_link", tree.root),
            provenance=dict(
                robot_entity_id="robots." + entity,
                robot_descriptor_uri=robot_cfg["model"],
                robot_descriptor_resolved_local_path=descriptor.get("local_uri", descriptor.get("uri")),
                robot_descriptor_sha256=descriptor["sha256"],
                urdf_uri=_logical_uri(model["urdf"], robot_cfg["model"]),
                urdf_resolved_local_path=resource.get("local_uri", resource.get("uri")),
                urdf_sha256=resource["sha256"],
                urdf_root_link=tree.root,
                planning_reference_link=model.get("reference_link", tree.root),
                root_composition="scenario robot entity pose composed with full URDF root-to-link chain",
                initial_state="native/source defaults overridden by authored Run initial_state",
                initial_state_default_source=default_source,
                default_joint_positions=defaults,
                source_initial_joint_positions=dict(positions),
            ),
        )
        existing = self.models.get(entity)
        if existing is not None and (
            existing["tree"].root != tree.root
            or existing["tree"].links != tree.links
            or existing["tree"].joints != tree.joints
            or existing["initial"] != positions
            or existing["reference_link"] != result["reference_link"]
        ):
            raise ValueError("Aliases of one source robot disagree on kinematics or initial state")
        if existing is not None and existing["provenance"]["urdf_sha256"] != resource["sha256"]:
            result["provenance"]["alias_kinematic_equivalence"] = (
                "Exact parsed root, links, joint topology, types, origins, axes and mimic rules; "
                "identical initial state and reference link. Planning limits do not alter FK."
            )
        self.models[entity] = result
        self.model_aliases[alias] = result
        return result

    def resolve_gripper_frame(self, alias, joint, *, declared_frames=()):
        """Bind an authored opening joint to one native EE through source URDF.

        A component's EE owner and the commanded joint's parent must belong to
        the same rigid link body. The named EE must also be rigidly attached to
        that owner in the source URDF. Joint limits, labels and left/right
        naming conventions never define either the EE or the opening value.
        """
        entity = self._entity(alias)
        native = self.robot_manifests.get("robots." + entity, self.robot_manifests.get(entity, {}))
        entries = native.get("semantics", {}).get("planning_frames", {}).get("entries", {})
        if not entries:
            raise ValueError("Gripper EE binding needs native robot planning frames; "
                             "provide evaluation.gripper_bindings")
        model = self._model(alias)
        tree = model["tree"]
        command = tree.joints.get(joint)
        if command is None or command["kind"] == "fixed":
            raise ValueError("Authored opening joint is not a movable source URDF joint: " + joint)

        def rigid_body(link):
            result, pending = set(), [link]
            while pending:
                current = pending.pop()
                if current in result:
                    continue
                result.add(current)
                for edge in tree.joints.values():
                    if edge["kind"] != "fixed":
                        continue
                    if edge["parent"] == current:
                        pending.append(edge["child"])
                    elif edge["child"] == current:
                        pending.append(edge["parent"])
            return result

        body = rigid_body(command["parent"])
        declared = set(declared_frames)
        matches = []
        for frame, declaration in entries.items():
            owner = declaration.get("owner_link")
            if (declaration.get("kind", "ee") != "ee" or owner not in tree.links
                    or frame not in tree.links or owner not in body or frame not in body
                    or (declared and frame not in declared)):
                continue
            matches.append((frame, owner))
        if len(matches) != 1:
            raise ValueError("Source URDF and native owners need exactly one gripper EE for " + joint
                             + "; candidates=" + repr(sorted(frame for frame, _owner in matches))
                             + "; provide evaluation.gripper_bindings")
        frame, owner = matches[0]
        provenance = model["provenance"]
        return frame, dict(
            method="native_ee_owner_and_source_urdf_rigid_body", robot_entity_id="robots." + entity,
            joint=joint, joint_parent_link=command["parent"], ee_frame=frame, ee_owner_link=owner,
            robot_descriptor_uri=provenance["robot_descriptor_uri"],
            robot_descriptor_sha256=provenance["robot_descriptor_sha256"],
            urdf_uri=provenance["urdf_uri"], urdf_sha256=provenance["urdf_sha256"],
            source_declared_frames=sorted(declared),
        )

    def _world_ee(self, alias, ee, state):
        values = self._world_ee_candidates(alias, ee, state)
        if len(values) != 1:
            raise ValueError("Source EE pose is ambiguous: " + ee)
        return values[0]

    def _world_ee_candidates(self, alias, ee, state):
        model = self._model(alias)
        if ee in state.overrides:
            pose = state.overrides[ee]
            if pose is None:
                raise ValueError("Source EE pose is ambiguous: " + ee)
            return pose if isinstance(pose, tuple) else (pose,)
        return (model["root"].compose(model["tree"].pose(ee, state.positions)),)

    def _object(self, alias, ordinal, held=None):
        if held and held[0] == alias:
            if held[1] is None:
                raise ValueError("Source held-object pose is ambiguous: " + alias)
            return held[1]
        values = [value for at, value in self.object_timeline.get(alias, ()) if at < ordinal]
        if values:
            if values[-1] is None:
                raise ValueError("Source object has an ambiguous earlier release: " + alias)
            return values[-1]
        for group in ("objects", "articulations"):
            if alias in self.scene.get(group, {}):
                return _scene_pose(self.scene[group][alias].get("pose"))
        raise ValueError("Unbound source object: " + alias)

    def _static_link(self, alias, link):
        reader = getattr(self.read_goal, "read_static_frame", None)
        if not callable(reader):
            raise ValueError("Source object-link frame requires the native static-frame semantic reader")
        identities = [group+"."+alias for group in ("objects", "articulations")
                      if alias in self.scene.get(group, {})]
        if len(identities) != 1:
            raise ValueError("Source static frame has an ambiguous entity")
        receipt = reader(identities[0], link)
        if (not isinstance(receipt, Mapping) or receipt.get("entity_id") != identities[0]
                or receipt.get("link") != link or receipt.get("live_physical_evidence") is not False):
            raise ValueError("Native source static-frame semantic identity differs")
        value = receipt["pose_world"]
        self.static_frames[(identities[0], link)] = dict(receipt)
        return _scene_pose(value)

    def _roots(self, target, alias, ee, state, ordinal, held=None):
        values = self._root_candidates(target, alias, ee, state, ordinal, held)
        if len(values) != 1:
            raise ValueError("Source Cartesian target must have one unambiguous candidate")
        return values[0]

    def _root_candidates(self, target, alias, ee, state, ordinal, held=None):
        data = target.pose.data
        if not isinstance(data, tuple):
            if self.read_goal is None:
                raise ValueError("External source target needs native goal reader")
            data = self.read_goal(data)
            if isinstance(data, Mapping):
                data = data.get("poses", data.get("data", data))
        if not isinstance(data, (tuple, list)) or not data:
            raise ValueError("Source Cartesian target has no authored candidates")
        frame = target.pose.frame.value
        if frame == "world":
            base = Transform()
        elif frame == "object":
            base = self._object(target.pose.object, ordinal, held)
        elif frame == "object_link":
            base = self._static_link(target.pose.object, target.pose.link)
        elif frame == "ee":
            return tuple(base.compose(_entry(value))
                         for base in self._world_ee_candidates(alias, ee, state) for value in data)
        elif frame == "robot":
            model = self._model(alias)
            base = model["root"].compose(model["tree"].pose(model["reference_link"], state.positions))
        else:
            raise ValueError("Source frame requires unavailable authored link pose: " + frame)
        return tuple(base.compose(_entry(value)) for value in data)

    def _pose_target(self, target, alias, ee, state, ordinal, held=None):
        values = self._pose_target_candidates(target, alias, ee, state, ordinal, held)
        if len(values) != 1:
            raise ValueError("Source Cartesian target has multiple relation variants")
        return values[0]

    def _pose_target_candidates(self, target, alias, ee, state, ordinal, held=None):
        from ..task.pose.evaluation import evaluate_target_chain

        def relations_for(relation):
            if relation.quaternion is not None:
                return (Transform(relation.position, relation.quaternion),)
            if relation.rotation_axis == "z":
                return tuple(Transform(relation.position, (
                    math.cos(math.pi * index / relation.samples), 0., 0.,
                    math.sin(math.pi * index / relation.samples),
                )) for index in range(relation.samples))
            raise ValueError("Source target relation needs a captured runtime binding")

        return evaluate_target_chain(
            target, self._root_candidates(target, alias, ee, state, ordinal, held), relations_for,
        )

    def _unlocked(self, motion, model):
        allnames = set(model["initial"])
        profile = self.config.get("config", {}).get("solvers", {}).get(motion.solver_profile, {})
        selection = profile.get("motion", {}).get("lock_joints", ())
        if motion.constraints is not None:
            selection = motion.constraints.values.get("lock_joints", selection)
        if isinstance(selection, Mapping):
            allowed = set(selection.get("except", ()))
            if allowed - allnames:
                raise ValueError("Source lock selection names unavailable joints")
            return allowed
        locked = set(selection)
        if locked - allnames:
            raise ValueError("Source lock selection names unavailable joints")
        return allnames - locked

    def _invalidate(self, state, tree, changed):
        for ee in list(state.overrides):
            if {item["name"] for item in tree.chain(ee)} & changed:
                del state.overrides[ee]

    def _advance(self, item, states, held=None):
        motion = item.motion
        alias = motion.robot
        entity, model = self._entity(alias), self._model(alias)
        state = states.setdefault(entity, _State(dict(model["initial"])))
        if isinstance(motion, JointMotion):
            values = dict(motion.joints)
            if motion.goalset is not None:
                goalset = motion.goalset
                if goalset.base is not None:
                    raise ValueError("Source world-base joint goal needs an explicit planar mapping")
                candidates = goalset.candidates or ({},)
                for name in goalset.joint_names():
                    if name in goalset.samples:
                        sample = goalset.samples[name]
                        current = state.positions.get(name)
                        samples = sample.values(current) if current is not None else ()
                    else:
                        samples = tuple(c[name] for c in candidates)
                    values[name] = (
                        samples[0] if samples and all(abs(v - samples[0]) <= 1e-10 for v in samples) else None
                    )
            changed = set(values) | set(motion.free_joints)
            if motion.unspecified_joints == "free":
                changed |= self._unlocked(motion, model)
                for name in changed - set(values):
                    values[name] = None
            for name in motion.free_joints:
                values[name] = None
            # A conditional adjustment and its bypass reach the same source
            # join. Their joint values cannot be serialized as if both paths
            # executed. Preserve unknown until a common goal overwrites it.
            conditional = set(getattr(item, "conditional_joints", ()))
            if conditional - set(values):
                raise ValueError("Conditional source joint merge names a joint outside its motion")
            values.update({name: None for name in conditional})
            if set(values) - set(state.positions):
                raise ValueError("Source joint goal names unavailable joints")
            retained_frames = set(state.overrides)
            self._invalidate(state, model["tree"], changed)
            state.positions.update(values)
            # A finite joint goalset declares alternatives, not simultaneously
            # unknown scalar joints. Preserve their FK poses without selecting
            # an IK branch or assuming a candidate was executed.
            if (motion.goalset is not None and motion.goalset.candidates
                    and not motion.goalset.samples and not conditional):
                if len(motion.goalset.candidates) > 256:
                    raise ValueError("Source finite joint goalset exceeds candidate limit")
                native = self.robot_manifests.get("robots." + entity, self.robot_manifests.get(entity, {}))
                retained_frames.update(native.get("semantics", {}).get("planning_frames", {}).get("entries", {}))
                retained_frames.update(self.config.get("config", {}).get("robots", {}).get(alias, {}).get("tool_frames", ()))
                for frame in sorted(retained_frames):
                    if frame not in model["tree"].links:
                        continue
                    candidates = []
                    for alternative in motion.goalset.candidates:
                        try:
                            pose = model["root"].compose(model["tree"].pose(
                                frame, {**state.positions, **alternative}))
                        except ValueError:
                            candidates = []
                            break
                        candidates.append(pose)
                    if candidates:
                        state.overrides[frame] = tuple(candidates)
        elif isinstance(motion, NavigationMotion):
            raise ValueError(
                "Source navigation changes the robot base; derived FK needs an explicit base-state mapping"
            )
        elif isinstance(motion, MultiPoseMotion):
            results = {}
            for ee, target in motion.targets.items():
                try:
                    values = self._pose_target_candidates(target, alias, ee, state, item.ordinal, held)
                    results[ee] = values[0] if len(values) == 1 else values
                except ValueError:
                    results[ee] = None
            changed = self._unlocked(motion, model)
            self._invalidate(state, model["tree"], changed)
            state.positions.update({name: None for name in changed})
            state.overrides.update(results)
        elif isinstance(motion, PoseMotion):
            try:
                values = self._pose_target_candidates(motion.target, alias, motion.ee, state, item.ordinal, held)
                result = values[0] if len(values) == 1 else values
            except ValueError:
                result = None
            changed = self._unlocked(motion, model)
            self._invalidate(state, model["tree"], changed)
            state.positions.update({name: None for name in changed})
            state.overrides[motion.ee] = result
        elif not isinstance(motion, (CuroboAttachmentMotion, PhysicalAttachmentMotion, FluidMotion)):
            raise ValueError("Source motion has no deterministic FK state transition: " + type(motion).__name__)

    def _explicit(self, target, object_alias, robot_alias, place, by_ordinal, close_ordinal, release_ordinal):
        prefix = []
        if target.name != "world_to_" + object_alias:
            # Production goals can author goal -> object -> captured EE. Only
            # the explicit static prefix up to that object boundary is an
            # object goal; the captured object-to-EE suffix is never scored.
            place_motion = by_ordinal[place].motion
            expected_ee = getattr(place_motion, "ee", None)
            boundaries = [index for index, relation in enumerate(target.trans)
                          if relation.from_object == object_alias
                          and expected_ee is not None and relation.to_link == expected_ee]
            if len(boundaries) != 1:
                raise ValueError("Explicit source target must name this object or bind its object-to-EE relation")
            prefix = list(target.trans[:boundaries[0]])
            if any(relation.quaternion is None or relation.from_object is not None
                   or relation.to_link is not None for relation in prefix):
                raise ValueError("Source object target prefix must contain explicit rigid transforms")
        frame = target.pose.frame.value
        if frame not in {"world", "object", "object_link"}:
            return None
        data = target.pose.data
        if not isinstance(data, tuple):
            if self.read_goal is None:
                raise ValueError("External source target needs native goal reader")
            data = self.read_goal(data)
            if isinstance(data, Mapping):
                data = data.get("poses", data.get("data", data))
        if not isinstance(data, (tuple, list)) or not data:
            raise ValueError("Explicit source object target has no candidates")
        def object_goal(value):
            pose = _entry(value)
            for relation in prefix:
                pose = pose.compose(Transform(relation.position, relation.quaternion))
            return pose

        poses = [_output_pose(object_goal(value)) for value in data]
        reference = None
        if frame in {"object", "object_link"}:
            names = [
                group + "." + target.pose.object
                for group in ("objects", "articulations")
                if target.pose.object in self.scene.get(group, {})
            ]
            if len(names) != 1:
                raise ValueError("Explicit source target has an unbound reference object")
            reference = names[0]
        first = poses[0]
        result = dict(
            goal_xyz_m=first["xyz_m"],
            goal_quat_xyzw=first["quat_xyzw"],
            goal_candidates=poses,
            goal_provenance=dict(
                derived=False,
                method="explicit_source_object_relation_target" if prefix or target.name != "world_to_" + object_alias
                else "explicit_source_object_target",
                source_document_semantic_sha256=self.source_sha256,
                source_pose_frame=frame,
                source_target_name=target.name,
                source_target_data_uri=target.pose.data if isinstance(target.pose.data, str) else None,
                source_reference_entity_id=reference,
                source_reference_link=target.pose.link,
                close_source_pointer=by_ordinal[close_ordinal].source_pointer,
                release_source_pointer=by_ordinal[release_ordinal].source_pointer,
                place_source_pointer=by_ordinal[place].source_pointer,
                object_target_policy=(
                    "Compose authored goal-to-object prefix; exclude captured object-to-EE suffix"
                    if target.name != "world_to_" + object_alias else
                    "Preserve authored root object candidates and reference frame; EE trans are not object goals"
                ),
                explicit_goal_to_object_prefix=[dict(name=relation.name, position=list(relation.position),
                    quaternion=list(relation.quaternion)) for relation in prefix],
            ),
        )
        # Internal source-state propagation is separate from the evaluation
        # target: the returned object/link reference remains live at scoring.
        world = None
        if len(data) == 1:
            if frame == "world":
                world = object_goal(data[0])
            elif frame == "object" and target.pose.object != object_alias:
                with suppress(ValueError):
                    world = self._object(target.pose.object, place).compose(object_goal(data[0]))
            elif frame == "object_link" and target.pose.object != object_alias:
                with suppress(ValueError):
                    world = self._static_link(target.pose.object, target.pose.link).compose(object_goal(data[0]))
        self.object_timeline.setdefault(object_alias, []).append((release_ordinal, world))
        if reference is not None:
            result["goal_reference_entity_id"] = reference
            if target.pose.link is not None:
                result["goal_reference_link"] = target.pose.link
        return result

    def resolve_cycle(
        self,
        *,
        object_alias,
        robot_alias,
        ee_frame,
        close_ordinal,
        release_ordinal,
        place_motion_ordinal=None,
        explicit_target: PoseTarget | None = None,
    ):
        by_ordinal = {item.ordinal: item for item in self.tape}
        if close_ordinal not in by_ordinal or release_ordinal not in by_ordinal:
            raise ValueError("Source grasp/release ordinals are missing")
        place = release_ordinal if place_motion_ordinal is None else place_motion_ordinal
        if not close_ordinal < place <= release_ordinal:
            raise ValueError("Source cycle ordering is invalid")
        if explicit_target is not None:
            explicit = self._explicit(
                explicit_target, object_alias, robot_alias, place, by_ordinal, close_ordinal, release_ordinal
            )
            if explicit is not None:
                return explicit
        states, grasp_ee, grasp_object, place_state, final_ee = {}, None, None, None, None
        final_candidates = ()
        model, entity = self._model(robot_alias), self._entity(robot_alias)
        steps, state_trace, close_state, used_place_state = [], [], None, None
        for item in self.tape:
            if item.ordinal > release_ordinal:
                break
            if self._entity(item.motion.robot) != entity:
                continue
            state = states.setdefault(entity, _State(dict(model["initial"])))
            held = None
            if grasp_ee is not None:
                held = (object_alias, None)
                with suppress(ValueError):
                    held = (
                        object_alias,
                        self._world_ee(robot_alias, ee_frame, state).compose(grasp_ee.inverse().compose(grasp_object)),
                    )
            if item.ordinal == close_ordinal:
                close_state = state.clone()
                try:
                    grasp_ee = self._world_ee(robot_alias, ee_frame, state)
                except ValueError:
                    if explicit_target is None:
                        raise
                grasp_object = self._object(object_alias, close_ordinal)
            if item.ordinal == place:
                place_state = state.clone()
                if place == release_ordinal and explicit_target is None:
                    final_candidates = self._world_ee_candidates(robot_alias, ee_frame, state)
                    final_ee = final_candidates[0] if len(final_candidates) == 1 else None
                    used_place_state = state.clone()
            before = dict(state.positions)
            self._advance(item, states, held)
            changed = {
                name: dict(before=before.get(name), after=value)
                for name, value in states[entity].positions.items()
                if before.get(name) != value
            }
            state_trace.append(
                dict(source_pointer=item.source_pointer, motion_ordinal=item.ordinal, overwritten_joint_states=changed)
            )
            steps.append(item.source_pointer)
            if item.ordinal == place and place != release_ordinal and explicit_target is None:
                final_candidates = self._world_ee_candidates(robot_alias, ee_frame, states[entity])
                final_ee = final_candidates[0] if len(final_candidates) == 1 else None
                used_place_state = states[entity].clone()
        if (grasp_ee is None and explicit_target is None) or grasp_object is None or place_state is None:
            raise ValueError("Source grasp/place state could not be reconstructed")
        if explicit_target is not None:
            if explicit_target.name != "world_to_" + object_alias:
                raise ValueError("Explicit source target must name this object, not an EE")
            goals = self._root_candidates(explicit_target, robot_alias, ee_frame, place_state, place)
            method, derived = "explicit_source_object_target", False
        else:
            if not final_candidates:
                raise ValueError("Source release EE pose is unknown")
            relation = grasp_ee.inverse().compose(grasp_object)
            goals = tuple(candidate.compose(relation) for candidate in final_candidates)
            method, derived = "source_urdf_fk_and_rigid_grasp", True
        self.object_timeline.setdefault(object_alias, []).append(
            (release_ordinal, goals[0] if len(goals) == 1 else None)
        )
        poses = [_output_pose(goal) for goal in goals]
        pose = poses[0]
        return dict(
            goal_xyz_m=pose["xyz_m"],
            goal_quat_xyzw=pose["quat_xyzw"],
            goal_candidates=poses,
            goal_provenance=dict(
                model["provenance"],
                derived=derived,
                method=method,
                source_document_semantic_sha256=self.source_sha256,
                close_source_pointer=by_ordinal[close_ordinal].source_pointer,
                release_source_pointer=by_ordinal[release_ordinal].source_pointer,
                place_source_pointer=by_ordinal[place].source_pointer,
                source_state_pointers=steps,
                assumption=(
                    "Authored source rigid object-to-EE relation is preserved until release; "
                    "no observed trajectory is used"
                )
                if derived
                else None,
                source_robot_root_pose=_output_pose(model["root"]),
                source_ee_frame=ee_frame,
                release_ee_source=(
                    "declared_cartesian"
                    if used_place_state is not None and ee_frame in used_place_state.overrides
                    else "fk"
                ),
                source_release_joint_positions=(used_place_state.positions if used_place_state is not None else None),
                source_release_ee=_output_pose(final_ee) if final_ee is not None else None,
                source_release_ee_candidates=[_output_pose(value) for value in final_candidates],
                source_goal_candidate_policy="preserve_all_authored_finite_candidates",
                source_grasp_ee_to_object=_output_pose(grasp_ee.inverse().compose(grasp_object))
                if grasp_ee is not None
                else None,
                source_grasp_object_to_ee=_output_pose(grasp_object.inverse().compose(grasp_ee))
                if grasp_ee is not None
                else None,
                source_close_joint_positions=close_state.positions if close_state is not None else None,
                source_place_input_joint_positions=place_state.positions,
                source_place_joint_positions=used_place_state.positions if used_place_state is not None else None,
                source_grasp_ee_method="source_pose_target"
                if close_state is not None and ee_frame in close_state.overrides
                else "source_urdf_fk",
                source_release_ee_method="source_pose_target"
                if used_place_state is not None and ee_frame in used_place_state.overrides
                else "source_urdf_fk",
                source_joint_state_trace=state_trace,
                source_static_frames=list(self.static_frames.values()),
                source_grasp_ee=_output_pose(grasp_ee) if grasp_ee is not None else None,
                source_grasp_object=_output_pose(grasp_object),
            ),
        )
