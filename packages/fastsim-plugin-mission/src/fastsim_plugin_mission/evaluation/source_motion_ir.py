"""Read-only, deterministic source Motion tape and manipulation-cycle analysis.

This internal preflight helper does not replace the installed evaluator. It
never infers an object goal from a joint target, executes IK/FK, or treats a
Motion label as an open/close operation. Missing authoring is an explicit issue.
"""

from __future__ import annotations

import math
from collections.abc import Mapping
from dataclasses import dataclass

from ..task.actions.authoring import compile_action
from ..task.motions.codec import encode_motion
from ..task.motions.models import CuroboAttachmentMotion, JointMotion, PhysicalAttachmentMotion, PoseMotion
from .source_actions import semantic_settings


@dataclass(frozen=True, slots=True)
class SourceMotion:
    ordinal: int
    node_id: str
    action_type: str
    motion_index: int
    robot_entity_id: str
    source_pointer: str
    motion: object
    conditional_joints: tuple[str, ...] = ()

    def to_document(self):
        return dict(
            ordinal=self.ordinal, node_id=self.node_id, action_type=self.action_type,
            motion_index=self.motion_index, robot_entity_id=self.robot_entity_id,
            source_pointer=self.source_pointer, motion=encode_motion(self.motion),
            conditional_joints=self.conditional_joints,
        )


@dataclass(frozen=True, slots=True)
class GripperBinding:
    robot_entity_id: str
    ee_frame: str
    joint: str
    open_position_m: float
    source_pointer: str
    command_tolerance_m: float = 1e-9
    ee_binding_provenance: dict | None = None

    @property
    def identity(self):
        return self.robot_entity_id, self.joint

    def __post_init__(self):
        for name in ("robot_entity_id", "ee_frame", "joint", "source_pointer"):
            if not isinstance(getattr(self, name), str) or not getattr(self, name).strip():
                raise ValueError("Gripper binding requires nonempty " + name)
        for name in ("open_position_m", "command_tolerance_m"):
            value = getattr(self, name)
            if type(value) not in (int, float) or not math.isfinite(value):
                raise ValueError("Gripper binding requires finite " + name)
        if self.command_tolerance_m < 0:
            raise ValueError("command_tolerance_m must be nonnegative")


def _owner(source, alias):
    name = source.get("plugins", {}).get("mission", {}).get("bindings", {}).get(alias, alias)
    if name not in source.get("scenario", {}).get("scene", {}).get("robots", {}):
        raise ValueError("Unbound source robot alias: " + str(alias))
    return "robots." + name


def flatten_source_motions(source):
    """Compile every Action once after validating the complete control DAG."""
    from .atomic_spec import reject_multi_pose_lowering
    from .source_control_dag import analyze_control_dag, declared_gripper_joints

    task = source["scenario"]["behavior"]["task"]
    nodes = {key: node for key, node in task.items()
             if isinstance(node, Mapping) and node.get("kind") == "action"}
    control = analyze_control_dag(task, robot_bindings=source.get("plugins", {}).get("mission", {}).get("bindings", {}),
                                  gripper_joints=declared_gripper_joints(source))
    ordered = control["action_order"]
    conditional = {key for decision in control["decisions"] for key in decision.get("conditional_action_nodes", ())}
    reject_multi_pose_lowering(nodes)
    result = []
    for key in ordered:
        pointer = "scenario.behavior.task." + key + ".action"
        action = nodes[key]["action"]
        compiled = compile_action(action, name=key, path=pointer)
        for index, motion in enumerate(compiled.motion_list):
            result.append(SourceMotion(
                len(result), key, action["type"], index, _owner(source, motion.robot),
                pointer + (".motions[" + str(index) + "]" if action["type"] == "custom"
                           else "#compiled_motions/" + str(index)), motion,
                tuple(sorted(motion.joints)) if key in conditional and isinstance(motion, JointMotion) else (),
            ))
    return tuple(result)


def declared_grippers(source, tape=None, *, robot_manifests=None, read_resource=None):
    """Read typed gripper.open, explicit bindings or the legacy open Motion slot.

    All declarations are gathered before scanning: a typed pick later in the
    same source can explicitly declare the opening reference for earlier custom
    operations of the same physical gripper. Defaults/URDF endpoints are not
    silently interpreted as opening commands. The legacy canonical ``open``
    slot remains supported; arbitrary labels do not define operation types.
    If that slot has no unique source EE, native frame owners and the authored
    URDF can prove the unique frame. They never supply an opening value.
    """
    bindings = {}

    def add(binding):
        old = bindings.get(binding.identity)
        if old and (old.ee_frame, old.open_position_m, old.command_tolerance_m) != (
            binding.ee_frame, binding.open_position_m, binding.command_tolerance_m,
        ):
            raise ValueError("Conflicting explicit gripper opening/frame declarations: " + str(binding.identity))
        bindings.setdefault(binding.identity, binding)

    task = source["scenario"]["behavior"]["task"]
    authored_releases = {}
    release_pointers = {}
    for release_key, node in task.items():
        if not isinstance(node, Mapping) or node.get("kind") != "action":
            continue
        action = node["action"]
        joints = action.get("joints", {})
        if action.get("type") == "release" and len(joints) == 1:
            joint, value = next(iter(joints.items()))
            identity = (_owner(source, action["robot"]), joint)
            authored_releases.setdefault(identity, set()).add(value)
            release_pointers.setdefault((*identity, value), "scenario.behavior.task." + release_key + ".action.joints." + joint)
    for key, node in task.items():
        if not isinstance(node, Mapping) or node.get("kind") != "action":
            continue
        action = node["action"]
        if action["type"] not in {"pick", "place", "pick_and_place"}:
            continue
        opening = action.get("gripper", {}).get("open", {})
        opening_pointer = "scenario.behavior.task." + key + ".action.gripper.open"
        if not opening and action["type"] == "pick":
            # A legal pick may author only close; an explicit release in the
            # same source provides the opening reference. Do not infer opening
            # from initial state, a joint limit, a motion label, or zero.
            closing = action.get("gripper", {}).get("close", {})
            if len(closing) == 1:
                joint = next(iter(closing))
                values = authored_releases.get((_owner(source, action["robot"]), joint), set())
                if len(values) > 1:
                    raise ValueError("Conflicting authored release opening references for " + joint)
                if len(values) == 1:
                    opening = {joint: next(iter(values))}
                    opening_pointer = release_pointers[(_owner(source, action["robot"]), joint, opening[joint])]
        if len(opening) != 1:
            raise ValueError("Typed manipulation requires one explicit gripper.open joint: " + key)
        joint, value = next(iter(opening.items()))
        released_values = authored_releases.get((_owner(source, action["robot"]), joint), set())
        if len(released_values) > 1 or (released_values and value not in released_values):
            raise ValueError("Conflicting explicit gripper.open and authored release for " + joint)
        add(GripperBinding(_owner(source, action["robot"]), action["ee"], joint, value,
                           opening_pointer))
    explicit = semantic_settings(source).get("gripper_bindings", [])
    if not isinstance(explicit, list):
        raise ValueError("evaluation.gripper_bindings must be a list")
    for index, value in enumerate(explicit):
        required = {"robot", "ee", "joint", "open_position_m"}
        if not isinstance(value, dict) or not required <= set(value) or set(value) - required - {"command_tolerance_m"}:
            raise ValueError("Invalid explicit evaluation.gripper_bindings entry")
        add(GripperBinding(
            _owner(source, value["robot"]), value["ee"], value["joint"], value["open_position_m"],
            "evaluation.gripper_bindings[" + str(index) + "]", value.get("command_tolerance_m", 1e-9),
        ))
    # Preserve the previous explicit custom interface: its canonical "open"
    # Motion slot is an authored opening reference, not a node-name guess. It
    # seeds a reference only; every later command is classified by its value.
    tape = flatten_source_motions(source) if tape is None else tape
    frame_resolver = None
    for event in tape:
        motion = event.motion
        if not (isinstance(motion, JointMotion) and motion.name == "open"
                and motion.solver_profile is None and len(motion.joints) == 1):
            continue
        joint, value = next(iter(motion.joints.items()))
        if (event.robot_entity_id, joint) in bindings:
            # Strong typed/explicit declarations already bind this joint to an
            # EE; a legacy label must not guess another EE or override them.
            continue
        frames = {e.motion.ee for e in tape if isinstance(e.motion, PoseMotion)
                  and e.motion.robot == motion.robot}
        frames.update(e.motion.link for e in tape
                      if isinstance(e.motion, (CuroboAttachmentMotion, PhysicalAttachmentMotion))
                      and e.motion.robot == motion.robot and e.motion.link is not None)
        provenance = None
        if len(frames) == 1:
            frame = next(iter(frames))
        else:
            if frame_resolver is None:
                from .source_targets import SourceTargetResolver

                frame_resolver = SourceTargetResolver(
                    source, tape, robot_manifests=robot_manifests, read_resource=read_resource,
                )
            frame, provenance = frame_resolver.resolve_gripper_frame(motion.robot, joint, declared_frames=frames)
        add(GripperBinding(event.robot_entity_id, frame, joint, value, event.source_pointer,
                           ee_binding_provenance=provenance))
    return tuple(bindings.values())


def analyze_manipulation_cycles(source, *, allow_derived_goals=False, robot_manifests=None, read_resource=None):
    """Discover grasp/release cycles and refuse missing semantic object goals.

    The result is an analysis, not an admitted evaluation spec. ``ready`` is
    false whenever any required binding/goal is unavailable. Call
    ``require_manipulation_cycles`` before consuming cycles as scoring atoms.
    """
    tape = flatten_source_motions(source)
    bindings = declared_grippers(source, tape, robot_manifests=robot_manifests, read_resource=read_resource)
    by_joint = {binding.identity: binding for binding in bindings}
    active, latest_hint, cycles, issues, auxiliary = {}, {}, [], [], []
    closed, epochs = {}, {}
    auxiliary_nodes = set(semantic_settings(source).get("auxiliary_nodes", []))
    explicit_effect_nodes = {
        node for atom in semantic_settings(source).get("semantic_tasks", [])
        if atom.get("kind") in {"button", "metrics", "coffee"} for node in atom.get("source_nodes", [])
    }
    objects = source["scenario"]["scene"].get("objects", {})

    def issue(code, event, detail):
        issues.append(dict(code=code, source_pointer=event.source_pointer, node_id=event.node_id, detail=detail))

    def matching(event, ee=None):
        frames = (robot_manifests or {}).get(event.robot_entity_id, {}).get("semantics", {}).get(
            "planning_frames", {}).get("entries", {})
        return [b for b in bindings if b.robot_entity_id == event.robot_entity_id
                and (ee is None or b.ee_frame == ee or frames.get(b.ee_frame, {}).get("owner_link") == ee)]

    for event in tape:
        motion = event.motion
        if event.node_id in explicit_effect_nodes:
            auxiliary.append(dict(source_pointer=event.source_pointer, reason="explicit_semantic_effect_binding"))
            continue
        if isinstance(motion, PoseMotion):
            if motion.grasp_object and not matching(event, motion.ee):
                issue("gripper_open_reference_missing", event,
                      "authored grasp_object needs an explicit typed open reference or gripper binding")
            for binding in matching(event, motion.ee):
                if motion.grasp_object:
                    if motion.grasp_object not in objects:
                        issue("unknown_grasp_object", event, motion.grasp_object)
                    latest_hint[binding.identity] = (motion.grasp_object, event)
                if binding.identity in active:
                    active[binding.identity]["last_pose_or_joint"] = event
            continue
        if isinstance(motion, (CuroboAttachmentMotion, PhysicalAttachmentMotion)):
            if motion.operation.value != "attach":
                auxiliary.append(dict(source_pointer=event.source_pointer, reason="attachment_detach_is_not_opening"))
                continue
            candidates = [b for b in matching(event, motion.link) if b.identity in active]
            if len(candidates) != 1:
                issue("attachment_gripper_binding_ambiguous", event,
                      "attach needs one closed gripper cycle with an explicit EE/open reference")
                continue
            cycle = active[candidates[0].identity]
            if motion.object not in objects:
                issue("unknown_attachment_object", event, motion.object)
            if cycle["object"] not in (None, motion.object):
                issue("conflicting_object_binding", event, "grasp and payload declare different objects")
            else:
                cycle["object"] = motion.object
                cycle["object_binding_sources"].append(event.source_pointer)
                cycle["object_binding_nodes"].append(event.node_id)
            continue
        if not isinstance(motion, JointMotion):
            continue
        commands = [(by_joint[(event.robot_entity_id, joint)], value) for joint, value in motion.joints.items()
                    if (event.robot_entity_id, joint) in by_joint]
        if not commands:
            for binding in matching(event):
                if binding.identity in active:
                    active[binding.identity]["last_pose_or_joint"] = event
            continue
        if len(commands) != len(motion.joints):
            if event.action_type == "move_to_joint_state":
                # Authored whole-body posture restoration may include a held
                # gripper coordinate. It is a production adjustment, not a new
                # grasp/release intent or a source of extra atomic tasks.
                for binding in matching(event):
                    if binding.identity in active:
                        active[binding.identity]["last_pose_or_joint"] = event
                auxiliary.append(dict(source_pointer=event.source_pointer, reason="whole_body_posture_adjustment"))
                continue
            issue("mixed_gripper_and_other_joint_command", event, "separate semantic opening from whole-body movement")
        for binding, value in commands:
            identity = binding.identity
            opening = (event.action_type == "release"
                       or abs(value-binding.open_position_m) <= binding.command_tolerance_m)
            if not opening:
                if not closed.get(identity, False):
                    epochs[identity] = epochs.get(identity, 0) + 1
                closed[identity] = True
                if event.node_id in auxiliary_nodes:
                    auxiliary.append(dict(
                        source_pointer=event.source_pointer, reason="explicit_auxiliary_gripper_command",
                    ))
                    continue
                if identity not in active:
                    hint, hint_event = latest_hint.pop(identity, (None, None))
                    active[identity] = dict(
                        close_event=event, object=hint,
                        object_binding_sources=[hint_event.source_pointer] if hint_event else [],
                        object_binding_nodes=[hint_event.node_id] if hint_event else [],
                        attempt_ordinal=epochs[identity],
                        last_pose_or_joint=None,
                    )
                else:
                    if active[identity]["object"] is None:
                        # Before an object is bound, retain the latest actual
                        # closing command, rather than mistaking a preceding
                        # pre-opening adjustment for the grasp itself.
                        active[identity]["close_event"] = event
                        hint, hint_event = latest_hint.pop(identity, (None, None))
                        if hint is not None:
                            active[identity]["object"] = hint
                            active[identity]["object_binding_sources"].append(hint_event.source_pointer)
                            active[identity]["object_binding_nodes"].append(hint_event.node_id)
                    auxiliary.append(dict(source_pointer=event.source_pointer, reason="closed_gripper_adjustment"))
                continue
            closed[identity] = False
            if identity not in active:
                auxiliary.append(dict(source_pointer=event.source_pointer, reason="empty_or_repeated_opening"))
                continue
            cycle = active.pop(identity)
            obj = cycle["object"]
            if obj is None:
                issue("grasp_object_binding_missing", cycle["close_event"], "no unique grasp_object/payload binding")
            last = cycle["last_pose_or_joint"]
            target = last.motion.target if last and isinstance(last.motion, PoseMotion) else None
            object_goal = target is not None and obj is not None and (
                target.name == "world_to_" + obj or any(t.from_object == obj for t in target.trans)
            )
            if not object_goal and not allow_derived_goals:
                issue("explicit_object_placement_goal_missing", event,
                      "last pre-opening pose/joint command does not declare an object goal; FK derivation is disabled")
            close = cycle["close_event"]
            cycles.append(dict(
                robot_entity_id=binding.robot_entity_id, ee_frame=binding.ee_frame, gripper_joint=binding.joint,
                robot_alias=close.motion.robot, close_ordinal=close.ordinal, release_ordinal=event.ordinal,
                place_motion_ordinal=last.ordinal if last else None,
                open_position_m=binding.open_position_m, open_reference_source=binding.source_pointer,
                release_position_m=value, close_position_m=close.motion.joints[binding.joint],
                attempt_ordinal=cycle["attempt_ordinal"],
                object_entity_id="objects."+obj if obj else None,
                grasp_source_pointer=close.source_pointer, grasp_node_id=close.node_id,
                release_source_pointer=event.source_pointer, release_node_id=event.node_id,
                object_binding_sources=cycle["object_binding_sources"],
                object_binding_nodes=cycle["object_binding_nodes"],
                place_goal_source_pointer=last.source_pointer if object_goal else None,
                place_goal_target=encode_motion(last.motion)["target"] if object_goal else None,
                goal_derived=None if not object_goal and allow_derived_goals else False,
            ))
    for cycle in active.values():
        issue("gripper_cycle_has_no_declared_opening", cycle["close_event"],
              "closed cycle did not reach its opening reference")
    return dict(
        schema="mission-source-motion-cycles/1", runtime_llm_required=False,
        ready=not issues, fk_derivation_enabled=allow_derived_goals, source_motion_count=len(tape),
        source_action_count=len({event.node_id for event in tape}),
        cycles=cycles, issues=issues, auxiliary_commands=auxiliary,
        bindings=[dict(robot_entity_id=b.robot_entity_id, ee_frame=b.ee_frame, joint=b.joint,
                       open_position_m=b.open_position_m, source_pointer=b.source_pointer,
                       command_tolerance_m=b.command_tolerance_m,
                       **({"ee_binding_provenance": b.ee_binding_provenance}
                          if b.ee_binding_provenance else {})) for b in bindings],
    )


def require_manipulation_cycles(source):
    result = analyze_manipulation_cycles(source)
    if not result["ready"]:
        raise ValueError("Source manipulation cycles are not evaluable: " + ", ".join(
            issue["code"] + " at " + issue["source_pointer"] for issue in result["issues"]))
    return result
