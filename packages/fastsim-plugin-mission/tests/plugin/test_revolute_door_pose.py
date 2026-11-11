"""Door secondary targets share Pose source admission and named transforms."""

import math
from copy import deepcopy
from dataclasses import replace
from types import SimpleNamespace as NS

import pytest
import yaml
from fastsim.api.frames import FrameKind
from fastsim.plugins import PluginContractError
from fastsim_plugin_mission_test_support.graphs import compile_recipe_graph as compile_blueprint

from fastsim_plugin_mission.blueprint.admission import admit_blueprint
from fastsim_plugin_mission.blueprint.model import BlueprintCompileError, thaw_value
from fastsim_plugin_mission.plugin import MissionPlugin
from fastsim_plugin_mission.task.motions import decode_motion
from fastsim_plugin_mission.task.result import Ok

from ..task.test_revolute_door_motion import document, secondary_document, state


def graph(secondary, bindings=()):
    motion = document()
    del motion["name"]
    motion["secondary_ee"] = secondary
    result = {
        "schema": "mission-blueprint/3", "name": "door-pose", "entry": "pull",
        "pull": {"kind": "action", "action": {
            "name": "pull", "type": "move", "robot": "robot", "motions": {"move": motion},
        }},
    }
    if bindings:
        result["pull"]["bindings"] = list(bindings)
    return result


@pytest.mark.parametrize("source", ["inline", "local", "remote"])
def test_secondary_pose_sources_freeze_and_survive_numeric_rebinding(tmp_path, source):
    secondary = secondary_document()
    entries = deepcopy(secondary["target"]["pose"]["data"])
    source_path = tmp_path / "poses.yaml"
    source_path.write_text(yaml.safe_dump(entries))
    reads = []

    def remote_loader(url):
        reads.append(url)
        return source_path.read_text()

    secondary["target"]["pose"]["source"] = source
    if source != "inline":
        secondary["target"]["pose"]["data"] = "poses.yaml" if source == "local" else "https://example.invalid/poses.yaml"
    binding = {"path": ["motions", "move", "door", "target_angle_rad"], "type": "number", "value": -0.3}
    compiled = compile_blueprint(graph(secondary, (binding,)))
    admitted = admit_blueprint(compiled, base_path=tmp_path, remote_loader=remote_loader)
    original = admitted.entries[0].pose_sets[0]
    assert original.entries[0].position == (0.3, 1, 0)
    source_path.write_text("not an array")
    config = thaw_value(compiled.nodes["pull"].config)
    config["action"]["motions"][0]["door"]["target_angle_rad"] = -0.3
    rebound = admitted.for_node((), "pull", config)[0]
    assert rebound.pose_sets[0] == original
    assert rebound.unit.motion_list[0].door.target_angle_rad == -0.3
    assert len(reads) == (1 if source == "remote" else 0)
    assert isinstance(rebound.candidates_for(rebound.unit.name, "move"), Ok)


def test_inline_secondary_coordinate_binding_reuses_pose_admission():
    path = ["motions", "move", "secondary_ee", "target", "pose", "data", 0, "position", 0]
    compiled = compile_blueprint(graph(secondary_document(), ({"path": path, "type": "number", "value": 0.6},)))
    admitted = admit_blueprint(compiled)
    config = thaw_value(compiled.nodes["pull"].config)
    config["action"]["motions"][0]["secondary_ee"]["target"]["pose"]["data"][0]["position"][0] = 0.6
    rebound = admitted.for_node((), "pull", config)[0]
    assert rebound.pose_sets[0].entries[0].position == (0.6, 1, 0)
    assert rebound.pose_sets[0].sha256 != admitted.entries[0].pose_sets[0].sha256


@pytest.mark.parametrize("payload", ["[]", "not an array", "[{name: invalid}]"])
def test_secondary_external_pose_sources_are_validated(payload):
    secondary = secondary_document()
    secondary["target"]["pose"].update(source="remote", data="https://example.invalid/poses.yaml")
    with pytest.raises(BlueprintCompileError, match=r"pose|PoseEntry|required"):
        admit_blueprint(compile_blueprint(graph(secondary)), remote_loader=lambda _url: payload)


@pytest.mark.parametrize("frame,offset", [("world", 0), ("robot", 10), ("ee", 20), ("object", 30), ("object_link", 40)])
def test_secondary_uses_common_frames_and_composes_orientation_in_the_pose_chain(frame, offset):
    np = pytest.importorskip("numpy")
    pin = pytest.importorskip("pinocchio")
    secondary = secondary_document((1, 0, 0), tool_frame="waypoint")
    secondary["target"]["pose"]["frame"] = frame
    secondary["target"]["pose"]["data"][0]["quaternion"] = [math.sqrt(0.5), 0, 0, math.sqrt(0.5)]
    secondary["target"]["trans"] = [{"name": "waypoint_to_left", "position": [1, 0, 0], "quaternion": [1, 0, 0, 0]}]
    if frame in ("object", "object_link"):
        secondary["target"]["pose"]["object"] = "cabinet"
    if frame == "object_link":
        secondary["target"]["pose"]["link"] = "shelf"
    motion = decode_motion({**document(), "secondary_ee": secondary}, "$")
    plugin = object.__new__(MissionPlugin)
    plugin._pose_entity_ids = {"cabinet": "cabinet-id"}

    def pose(x):
        return NS(frame_id="world", xyz_m=(x, 0, 0), quat_xyzw=(0, 0, 0, 1))

    view = NS(
        frame_catalog=NS(frames=(NS(frame_id="world", kind=FrameKind.WORLD),)),
        scene_catalog=NS(links=(NS(link_id="shelf-id", entity_id="cabinet-id", authored_name="shelf"),)),
        scene_state=NS(entity_states=(NS(entity_id="cabinet-id", pose=pose(30)),),
                       link_states=(NS(link_id="shelf-id", pose=pose(40)),)),
    )
    observed = replace(
        state(), world_from_model=pin.SE3(np.eye(3), np.array([10., 0, 0])),
        secondary_pose=pin.SE3(np.eye(3), np.array([20., 0, 0])),
    )
    target = motion.secondary_ee
    goals = plugin._captured_door_secondary_goals(view, NS(), target, target.pose.data, observed)
    assert len(goals) == 1 and goals[0].position == pytest.approx((offset + 1, 1, 0))
    assert target.result == "world_to_left"
    if frame == "object_link":
        view.scene_catalog.links = ()
        with pytest.raises(PluginContractError, match="unique"):
            plugin._captured_door_secondary_goals(view, NS(), target, target.pose.data, observed)


def test_secondary_sampled_chain_expands_all_candidates():
    secondary = secondary_document((0, 0, 0), "point")
    secondary["target"]["trans"] = [
        {"name": "point_to_sample", "position": [0, 0, 0], "rotation_axis": "z", "samples": 2},
        {"name": "sample_to_left", "position": [1, 0, 0], "quaternion": [1, 0, 0, 0]},
    ]
    target = decode_motion({**document(), "secondary_ee": secondary}, "$").secondary_ee
    plugin = object.__new__(MissionPlugin)
    goals = plugin._captured_door_secondary_goals(NS(), NS(), target, target.pose.data, NS())
    assert goals[0].position == pytest.approx((1, 0, 0))
    assert goals[1].position == pytest.approx((-1, 0, 0))


@pytest.mark.parametrize("carrying", [False, True])
def test_secondary_pose_objects_and_lookup_objects_are_reserved_with_the_door(carrying):
    secondary = secondary_document(tool_frame="payload")
    secondary["target"]["pose"].update(frame="object", object="cabinet")
    secondary["target"]["trans"] = [{"name": "payload_to_left", "from_object": "payload", "to_link": "left"}]
    authored = graph(secondary)
    if carrying:
        authored["pull"]["action"]["motions"]["move"]["robot_collision_exempt_objects"] = ["milk"]
    admitted = admit_blueprint(compile_blueprint(authored))
    aliases = ("cabinet", "door", "milk", "payload") if carrying else ("cabinet", "door", "payload")
    assert MissionPlugin._task_pose_aliases(admitted) == aliases
    plugin = object.__new__(MissionPlugin)
    plugin._pose_entity_ids = {key: key + "-id" for key in aliases}
    plugin._arm_profile_targets = {}
    plugin._solver_configuration = NS(solvers=(
        NS(key="door_qp", backend="wholebody_qp", robot_model=None, motion=None),
    ))
    plugin._task = admitted
    plugin._blueprint_motion_target = lambda _unit, _motion: NS(entity_id="robot", joint_ids=("joint",), group="body")
    resources = plugin._blueprint_resources(admitted.entries)
    assert {"object:cabinet-id", "object:door-id", "object:payload-id"} <= set(resources)
    assert ("object:milk-id" in resources) == carrying
