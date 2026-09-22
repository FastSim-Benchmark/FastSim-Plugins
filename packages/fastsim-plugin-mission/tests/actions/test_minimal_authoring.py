"""Standard Action goals lower to real Motion recipes; execution stays below them."""

import pytest

from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError, thaw_value
from fastsim_plugin_mission.task.actions.authoring import ACTION_FIELDS, compile_action
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import JointMotion, MotionKind, PoseMotion, RevoluteDoorMotion
from fastsim_plugin_mission.task.motions.codec import decode_motion, encode_motion


def pose():
    return {"name": "world_to_ee", "pose": {
        "source": "inline", "frame": "object", "object": "cup", "data": [
            {"name": "candidate", "position": [0, 0, 0.1], "quaternion": [1, 0, 0, 0]},
        ],
    }, "trans": []}


def body(kind):
    fields = {
        "robot": "robot", "ee": "left", "solver_profile": "arm_solver",
        "gripper": {"open": {"finger": 0.04}, "close": {"finger": 0.0}},
        "contact": {"geometry": "handle", "robot_frames": ["left"]},
        "pose": pose(), "pick_pose": pose(), "place_pose": pose(),
        "position": [1.0, 2.0], "joints": {"elbow": 0.3},
        "joint": "fridge/hinge", "angle": 1.2,
        "directions": [[0, 0, -1]], "distance": {"minimum": 0.15, "maximum": 0.25, "count": 3},
        "motions": [{"name": "first", "kind": "joints", "robot": "robot", "joints": {"elbow": 0.2}}],
    }
    required = ACTION_FIELDS[kind] | ({"joints"} if kind == "move_to_joint_state" else set())
    return {"type": kind, "robot": "robot", "solver_profile": "arm_solver", **{key: fields[key] for key in required}}


def graph(action=None):
    return {"schema": "mission-blueprint/3", "name": "minimal", "entry": "run",
            "run": {"kind": "action", "action": action or body("pick")}}


@pytest.mark.parametrize("kind,names", [
    ("move", ["move"]), ("pick", ["grasp", "close"]), ("place", ["place", "open"]),
    ("insert", ["insert"]), ("click", ["prepare", "approach", "press", "retreat"]),
    ("grasp", ["close"]), ("release", ["open"]), ("navigate", ["navigate"]),
    ("move_to_joint_state", ["move"]), ("revolute", ["revolute"]), ("custom", ["first"]),
    ("pick_and_place", ["grasp", "close", "place", "open"]),
    ("retreat", ["retreat"]),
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
    result = compile_action(value, name="pick", path="$.action")
    grasp, close = result.motion_list
    assert isinstance(grasp, PoseMotion) and isinstance(close, JointMotion)
    assert grasp.target.result == "world_to_tool"
    assert grasp.ee == "left" and grasp.robot == close.robot == "robot"
    assert close.joints == {"finger": 0.0}


def test_place_uses_live_object_to_ee_transform_without_extra_object_parameter():
    value = body("place")
    value["pose"]["name"] = "world_to_cup"
    value["pose"]["trans"] = [{"name": "cup_to_ee", "from_object": "cup", "to_link": "ee"}]
    result = compile_action(value, name="place", path="$.action")
    assert result.motion_list[0].target.trans[0].from_object == "cup"
    assert result.motion_list[1].joints == {"finger": 0.04}


def test_revolute_uses_absolute_joint_target_without_gripper_commands():
    result = compile_action(body("revolute"), name="turn", path="$.action")
    assert len(result.motion_list) == 1
    motion = result.motion_list[0]
    assert isinstance(motion, RevoluteDoorMotion)
    assert (motion.door.object, motion.door.joint, motion.door.target_angle_rad) == ("fridge", "hinge", 1.2)
    assert motion.contact.geometry == "handle"


@pytest.mark.parametrize("kind", [
    "acquire", "restore_joint_state", "safe_release", "pull", "push", "pull_revolute",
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
        compile_action(value, name="run", path="$.action")


@pytest.mark.parametrize("kind", [key for key, fields in ACTION_FIELDS.items() if fields])
def test_core_parameters_are_required(kind):
    with pytest.raises(ConfigurationError, match="missing required"):
        compile_action({"type": kind}, name="run", path="$.action")


@pytest.mark.parametrize("position", [[], [1], [1, 2, 3], [True, 0], [float("nan"), 0]])
def test_navigation_requires_two_finite_coordinates(position):
    with pytest.raises(ConfigurationError):
        compile_action({"type": "navigate", "position": position}, name="go", path="$")


def test_missing_gripper_preset_is_not_invented():
    context = body("pick")
    del context["gripper"]
    with pytest.raises(ConfigurationError, match="gripper"):
        compile_action(context, name="pick", path="$")


def test_custom_preserves_order_and_different_control_groups():
    value = body("custom")
    value["motions"].append({"name": "second", "kind": "joints", "robot": "robot", "joints": {"wrist": 0.4}})
    unit = admit_blueprint(compile_blueprint(graph(value))).entries[0].unit
    assert [(motion.name, motion.robot) for motion in unit.motion_list] == [("first", "robot"), ("second", "robot")]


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


@pytest.mark.parametrize("scope", ["task", "node", "motion"])
def test_actor_and_arm_aliases_are_rejected(scope):
    value = graph(body("custom"))
    if scope == "task":
        value["actors"] = {"left": {"robot": "robot"}}
    elif scope == "node":
        value["run"]["actor"] = "left"
    else:
        value["run"]["action"]["motions"][0]["arm"] = "left"
    with pytest.raises(BlueprintCompileError):
        compile_blueprint(value)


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


def test_direct_gripper_goals_are_in_the_definition_digest():
    value = graph()
    before = compile_blueprint(value)
    value["run"]["action"]["gripper"]["close"]["finger"] = 0.01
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
    unit = compile_action(body("pick"), name="pick", path="$")
    motion = unit.motion_list[0]
    encoded = encode_motion(motion)
    assert encoded["grasp_object"] == "cup"
    assert decode_motion(encoded, "$") == motion
    encoded["grasp_object"] = "other"
    with pytest.raises(ConfigurationError, match="grasp_object must match"):
        decode_motion(encoded, "$")


def test_grasp_intent_does_not_bypass_target_type_validation():
    with pytest.raises(TypeError, match="PoseMotion target must be a PoseTarget"):
        PoseMotion("grasp", MotionKind.POSE, "robot", None, grasp_object="cup", ee="left")


def test_place_has_end_contact_and_composition_only_changes_the_place_boundary():
    picked = compile_action(body("pick"), name="pick", path="$")
    placed = compile_action(body("place"), name="place", path="$")
    combined_body = body("pick_and_place")
    combined_body["place_pose"]["pose"]["data"][0]["name"] = "independent_destination"
    combined = compile_action(combined_body, name="combined", path="$")
    assert placed.motion_list[0].allow_boundary_collision == "end"
    assert combined.motion_list[:2] == picked.motion_list
    assert combined.motion_list[2].allow_boundary_collision == "both"
    assert combined.motion_list[3] == placed.motion_list[1]
    assert combined.special is None
    assert set(combined_body) == {"type", "robot", "ee", "solver_profile", "gripper", "pick_pose", "place_pose"}


def test_runtime_binding_cannot_change_boundary_collision_permission():
    value = graph(body("custom"))
    motion = value["run"]["action"]["motions"][0]
    motion.update(solver_profile="arm_solver", allow_boundary_collision="none")
    value["run"]["bindings"] = [{"path": ["motions", 0, "allow_boundary_collision"],
                                   "type": "string", "value": "both"}]
    with pytest.raises(BlueprintCompileError, match="capability or resource"):
        compile_blueprint(value)


def test_custom_forwards_robot_profile_and_preserves_per_motion_solver():
    value = {"type": "custom", "robot": "robot", "solver_profile": "default", "motions": [
        {"name": "a", "kind": "joints", "joints": {"joint": 0.1}},
        {"name": "b", "kind": "joints", "joints": {"joint": 0.2}, "solver_profile": "other"},
    ]}
    action = compile_action(value, name="custom", path="$")
    assert [m.robot for m in action.motion_list] == ["robot", "robot"]
    assert [m.solver_profile for m in action.motion_list] == ["default", "other"]
    value["motions"][1]["robot"] = "other_robot"
    with pytest.raises(ConfigurationError, match="robot"):
        compile_action(value, name="custom", path="$")


def test_qp_primary_and_secondary_ee_are_explicit_and_independent_of_pose_names():
    raw = {"name": "door", "kind": "revolute_door", "robot": "robot", "ee": "right_ee",
           "solver_profile": "qp", "door": {"object": "door", "joint": "hinge", "target_angle_rad": 0.8},
           "contact": {"geometry": "handle", "robot_frames": ["finger"]},
           "secondary_ee": {"ee": "left_ee", "target": pose()}}
    motion = decode_motion(raw, "$")
    assert motion.ee == "right_ee" and motion.secondary_frame == "left_ee"
    assert motion.secondary_ee.name == "world_to_ee"
    assert decode_motion(encode_motion(motion), "$") == motion
    del raw["ee"]
    with pytest.raises(ConfigurationError, match="ee"):
        decode_motion(raw, "$")


def test_pick_bounded_close_keeps_pose_and_release_checks():
    value = body("pick")
    value["gripper"]["close_completion"] = "all_frames_applied"
    picked = compile_action(value, name="pick", path="$")
    assert picked.motion_list[1].completion == "all_frames_applied"
    place = body("place")
    place["gripper"]["close_completion"] = "all_frames_applied"
    assert compile_action(place, name="place", path="$").motion_list[1].completion == "controller_done"


def test_split_place_move_preserves_explicit_end_contact():
    value = body("move")
    value["allow_boundary_collision"] = "end"
    assert compile_action(value, name="place", path="$").motion_list[0].allow_boundary_collision == "end"
    assert compile_action(body("move"), name="approach", path="$").motion_list[0].allow_boundary_collision == "none"
