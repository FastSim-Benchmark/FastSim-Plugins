"""Standard Action goals lower to real Motion recipes; execution stays below them."""

from copy import deepcopy

import pytest

from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError, thaw_value
from fastsim_plugin_mission.task.actions.authoring import ACTION_FIELDS, compile_action
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind, PoseMotion, RevoluteDoorMotion
from fastsim_plugin_mission.task.motions.codec import decode_motion, encode_motion


def actor():
    return {
        "robot": "robot", "arm": "left", "solver_profile": "arm_solver",
        "gripper": {"arm": "left_gripper", "open": {"finger": 0.04}, "close": {"finger": 0.0}},
        "navigation": {"solver_profile": "nav"},
        "revolute": {"arm": "wholebody", "solver_profile": "door_qp", "contacts": {
            "fridge/hinge": {"geometry": "handle", "robot_frames": ["left_ee"]},
        }},
    }


def pose():
    return {"name": "world_to_ee", "pose": {
        "source": "inline", "frame": "object", "object": "cup", "data": [
            {"name": "candidate", "position": [0, 0, 0.1], "quaternion": [1, 0, 0, 0]},
        ],
    }, "trans": []}


def body(kind):
    fields = {
        "pose": pose(), "pick_pose": pose(), "place_pose": pose(),
        "position": [1.0, 2.0], "joints": {"elbow": 0.3},
        "joint": "fridge/hinge", "angle": 1.2,
        "motions": [{"name": "first", "kind": "joints", "arm": "left", "joints": {"elbow": 0.2}}],
    }
    return {"type": kind, **{key: fields[key] for key in ACTION_FIELDS[kind]}}


def graph(action=None):
    return {"schema": "mission-blueprint/3", "name": "minimal", "entry": "run", "actors": {"left": actor()},
            "run": {"kind": "action", "action": action or body("pick")}}


@pytest.mark.parametrize("kind,names", [
    ("move", ["move"]), ("pick", ["grasp", "close"]), ("place", ["place", "open"]),
    ("insert", ["insert"]), ("click", ["prepare", "approach", "press", "retreat"]),
    ("grasp", ["close"]), ("release", ["open"]), ("navigate", ["navigate"]),
    ("move_to_joint_state", ["move"]), ("revolute", ["revolute"]), ("custom", ["first"]),
    ("pick_and_place", ["grasp", "close", "place", "open"]),
])
def test_all_standard_actions_admit_as_ordered_motions(kind, names):
    admitted = admit_blueprint(compile_blueprint(graph(body(kind))))
    action = admitted.entries[0].unit
    assert [motion.name for motion in action.motion_list] == names
    assert action.robot == "robot"
    assert thaw_value(admitted.blueprint.document)["run"]["action"] == body(kind)


def test_pick_ends_after_close_and_preserves_pose_chain():
    value = body("pick")
    value["pose"]["trans"] = [{"name": "ee_to_tool", "position": [0.1, 0, 0], "quaternion": [1, 0, 0, 0]}]
    result = compile_action(value, name="pick", actor=actor(), path="$.action")
    grasp, close = result.motion_list
    assert isinstance(grasp, PoseMotion) and isinstance(close, JointMotion)
    assert grasp.target.result == "world_to_tool"
    assert grasp.arm == "left" and close.arm == "left_gripper"
    assert close.joints == {"finger": 0.0}


def test_place_uses_live_object_to_ee_transform_without_extra_object_parameter():
    value = body("place")
    value["pose"]["name"] = "world_to_cup"
    value["pose"]["trans"] = [{"name": "cup_to_ee", "from_object": "cup", "to_link": "ee"}]
    result = compile_action(value, name="place", actor=actor(), path="$.action")
    assert result.motion_list[0].target.trans[0].from_object == "cup"
    assert result.motion_list[1].joints == {"finger": 0.04}


def test_revolute_uses_absolute_joint_target_without_gripper_commands():
    result = compile_action(body("revolute"), name="turn", actor=actor(), path="$.action")
    assert len(result.motion_list) == 1
    motion = result.motion_list[0]
    assert isinstance(motion, RevoluteDoorMotion)
    assert (motion.door.object, motion.door.joint, motion.door.target_angle_rad) == ("fridge", "hinge", 1.2)
    assert motion.contact.geometry == "handle"


@pytest.mark.parametrize("kind", [
    "acquire", "restore_joint_state", "retreat", "safe_release", "pull", "push", "pull_revolute",
    "push_revolute", "pull_and_push_revolute", "twist", "pour", "fill",
    "physical_attachment", "curobo_attachment",
])
def test_removed_or_deferred_action_types_are_rejected(kind):
    with pytest.raises(BlueprintCompileError, match="unsupported Action type"):
        compile_blueprint(graph({"type": kind}))


@pytest.mark.parametrize("kind", tuple(ACTION_FIELDS))
def test_standard_body_rejects_non_core_parameters(kind):
    value = body(kind)
    value["lift_distance"] = 0.1
    with pytest.raises(ConfigurationError, match="unknown field"):
        compile_action(value, name="run", actor=actor(), path="$.action")


@pytest.mark.parametrize("kind", [key for key, fields in ACTION_FIELDS.items() if fields])
def test_core_parameters_are_required(kind):
    with pytest.raises(ConfigurationError, match="missing required"):
        compile_action({"type": kind}, name="run", actor=actor(), path="$.action")


@pytest.mark.parametrize("position", [[], [1], [1, 2, 3], [True, 0], [float("nan"), 0]])
def test_navigation_requires_two_finite_coordinates(position):
    with pytest.raises(ConfigurationError):
        compile_action({"type": "navigate", "position": position}, name="go", actor=actor(), path="$")


def test_missing_gripper_preset_is_not_invented():
    context = actor()
    del context["gripper"]
    with pytest.raises(ConfigurationError, match="gripper"):
        compile_action(body("pick"), name="pick", actor=context, path="$")


def test_custom_preserves_order_and_different_control_groups():
    value = body("custom")
    value["motions"].append({"name": "second", "kind": "joints", "arm": "right", "joints": {"wrist": 0.4}})
    unit = admit_blueprint(compile_blueprint(graph(value))).entries[0].unit
    assert [(motion.name, motion.arm) for motion in unit.motion_list] == [("first", "left"), ("second", "right")]


@pytest.mark.parametrize("mutation", ["empty", "duplicate", "nested_action"])
def test_custom_rejects_invalid_motion_sequences(mutation):
    value = body("custom")
    if mutation == "empty":
        value["motions"] = []
    elif mutation == "duplicate":
        value["motions"] *= 2
    else:
        value["motions"] = [{"type": "pick", "pose": pose()}]
    with pytest.raises(BlueprintCompileError):
        compile_blueprint(graph(value))


def test_actor_selection_is_required_when_ambiguous():
    value = graph()
    value["actors"]["right"] = deepcopy(actor())
    with pytest.raises(BlueprintCompileError, match="select one actor"):
        compile_blueprint(value)
    value["run"]["actor"] = "right"
    assert compile_blueprint(value).leaves[0].action.robot == "robot"


def test_runtime_binding_recompiles_core_pose_parameter_into_motion():
    value = graph()
    value["run"]["bindings"] = [{"path": ["pose", "pose", "data", 0, "position", 0], "type": "number", "value": 0.5}]
    admitted = admit_blueprint(compile_blueprint(value))
    node = admitted.blueprint.nodes["run"]
    config = thaw_value(node.config)
    config["action"]["pose"]["pose"]["data"][0]["position"][0] = 0.5
    rebound = admitted.for_node((), "run", config)[0]
    assert rebound.pose_sets[0].entries[0].position[0] == 0.5
    assert rebound.unit.motion_list[1] == admitted.entries[0].unit.motion_list[1]


def test_runtime_binding_cannot_change_revolute_joint_authority():
    value = graph(body("revolute"))
    value["run"]["bindings"] = [{"path": ["joint"], "type": "string", "value": "other/hinge"}]
    with pytest.raises(BlueprintCompileError, match="capability or resource"):
        compile_blueprint(value)


def test_actor_bindings_are_in_the_definition_digest():
    value = graph()
    before = compile_blueprint(value)
    value["actors"]["left"]["gripper"]["close"]["finger"] = 0.01
    after = compile_blueprint(value)
    assert before.digest != after.digest


def test_click_offset_preserves_an_authored_chain_with_the_same_relation_name():
    value = body("click")
    value["pose"]["trans"] = [
        {"name": "ee_to_click_approach", "position": [0, 0, 0.1], "quaternion": [1, 0, 0, 0]},
        {"name": "click_approach_to_ee", "position": [0, 0, -0.1], "quaternion": [1, 0, 0, 0]},
    ]
    unit = admit_blueprint(compile_blueprint(graph(value))).entries[0].unit
    _, approach, press, retreat = unit.motion_list
    assert approach.target.trans[:-1] == press.target.trans
    assert approach.target.trans[-1].position == (0, 0, -0.02)
    assert approach.target.result == "world_to_click_approach_1"
    assert retreat.target == approach.target


def test_grasp_intent_round_trips_with_the_motion_and_rejects_a_different_object():
    unit = compile_action(body("pick"), name="pick", actor=actor(), path="$")
    motion = unit.motion_list[0]
    encoded = encode_motion(motion)
    assert encoded["grasp_object"] == "cup"
    assert decode_motion(encoded, "$") == motion
    encoded["grasp_object"] = "other"
    with pytest.raises(ConfigurationError, match="grasp_object must match"):
        decode_motion(encoded, "$")


def test_grasp_intent_does_not_bypass_target_type_validation():
    with pytest.raises(TypeError, match="PoseMotion target must be a PoseTarget"):
        PoseMotion("grasp", MotionKind.POSE, "left", None, grasp_object="cup")


def test_place_has_end_contact_and_composition_only_changes_the_place_boundary():
    picked = compile_action(body("pick"), name="pick", actor=actor(), path="$")
    placed = compile_action(body("place"), name="place", actor=actor(), path="$")
    combined_body = {"type": "pick_and_place", "pick_pose": pose(), "place_pose": pose()}
    combined_body["place_pose"]["pose"]["data"][0]["name"] = "independent_destination"
    combined = compile_action(combined_body, name="combined", actor=actor(), path="$")
    assert placed.motion_list[0].allow_boundary_collision == "end"
    assert combined.motion_list[:2] == picked.motion_list
    assert combined.motion_list[2].allow_boundary_collision == "both"
    assert combined.motion_list[3] == placed.motion_list[1]
    assert combined.special is None
    assert set(combined_body) == {"type", "pick_pose", "place_pose"}


def test_runtime_binding_cannot_change_boundary_collision_permission():
    value = graph(body("custom"))
    motion = value["run"]["action"]["motions"][0]
    motion.update(solver_profile="arm_solver", allow_boundary_collision="none")
    value["run"]["bindings"] = [{"path": ["motions", 0, "allow_boundary_collision"],
                                   "type": "string", "value": "both"}]
    with pytest.raises(BlueprintCompileError, match="capability or resource"):
        compile_blueprint(value)
