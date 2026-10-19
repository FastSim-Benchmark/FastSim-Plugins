"""A smaller proposal margin retains whole-tool and full-scene admission."""

from dataclasses import replace
from pathlib import Path

import pytest
from tests.task import test_serial_handoff as fixtures

from fastsim_plugin_mission.task.motions import door_entry_routes
from fastsim_plugin_mission.task.motions.serial_handoff import SerialDoorHandoff

np = pytest.importorskip("numpy")
wholebody = pytest.importorskip("fastsim_wholebody_qp")
scene = fixtures.scene
release_scene = fixtures.release_scene
serial_scene = fixtures.serial_scene


def rejection():
    """Synthetic failure at the private proof seam; the public bool is unchanged."""
    return {
        "reason": "collision", "geometry_frame": "left", "geometry_name": "left_shape",
        "obstacle_name": "panel", "segment_index": 0, "sample_index": 0, "sample_count": 1,
        "travelled_m": 0., "length_m": .1, "distance_m": .001, "gap_m": -.001, "clearance_m": .002,
        "sample_pose": {"translation": [0., 0., 0.]},
    }


@pytest.fixture
def proposal_case(serial_scene, tmp_path):
    backend, motion, observed = serial_scene
    path = tmp_path / "entry-whole-palm.urdf"
    path.write_text(Path(backend.config.urdf_path).read_text().replace("</robot>", """
      <link name="push_palm"><collision><geometry><sphere radius=".003"/></geometry></collision></link>
      <joint name="push_palm_fixed" type="fixed"><parent link="left"/><child link="push_palm"/>
        <origin xyz=".6 0 0"/></joint></robot>"""))
    robot = wholebody.RobotModel(path, tool_frames=(motion.ee, motion.secondary_frame))
    robot.update(robot.configuration(observed.positions))
    policy = SerialDoorHandoff(replace(backend.config, urdf_path=str(path)), motion, robot)
    return policy, observed


def find_routes(case):
    policy, observed = case
    return policy._clear_entry_routes(observed.obstacles[0], np.array([0., 0., 1.]),
                                      observed.hinge_pose, observed.hinge_axis, 1., observed.obstacles)


def proposals(policy, count, offset):
    result = []
    for index in range(count):
        pose = policy.robot.pose(policy.push.frame).copy()
        pose.translation[0] += offset+index*.01
        result.append((pose,))
    return tuple(result)


@pytest.mark.parametrize("clear_fallback", [True, False])
def test_fallback_is_generated_only_after_all_primary_routes_fail(proposal_case, monkeypatch, clear_fallback):
    policy, observed = proposal_case
    primary, fallback = proposals(policy, 2, .1), proposals(policy, 3, .2)
    margins, checks, geometry = [], [], []

    def generate(robot, frame, hand, panel, region, normal, hinge, axis, direction, margin, *, contact_geometry):
        margins.append(margin)
        geometry.append((tuple(hand), tuple(contact_geometry)))
        return primary if len(margins) == 1 else fallback

    def clear(robot, frame, hand, route, obstacles, threshold):
        checks.append((route, tuple(hand), tuple(obstacles), threshold))
        if clear_fallback and route is fallback[1]:
            return None
        return rejection()

    monkeypatch.setattr(door_entry_routes, "entry_routes", generate)
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", clear)
    result = find_routes(proposal_case)
    assert result == ((fallback[1],) if clear_fallback else ())
    assert len(margins) == 2 and margins[0] > .06
    assert margins[1] == policy.config.safe_distance+policy.config.alignment_tolerance_m
    assert len(checks) == 5 and all(item[3] == policy.config.safe_distance for item in checks)
    assert all(item[2] == observed.obstacles for item in checks)
    palm = next(item for item in policy.push_body_geometry
                if policy.robot.model.frames[item.parentFrame].name == "push_palm")
    for hand, contacts in geometry:
        assert hand == policy.push_body_geometry and any(item is palm for item in hand)
        assert contacts and all(item is not palm for item in contacts)
        assert {policy.robot.model.frames[item.parentFrame].name for item in contacts} == {"left"}
    assert all(item[1] == policy.push_body_geometry for item in checks)
    fact = policy.entry_route_proposal
    assert fact["fallback_used"] and fact["primary_clear_count"] == 0
    assert fact["primary_proposal_count"] == 2 and fact["selected_proposal_count"] == 3
    assert fact["selected_clear_count"] == int(clear_fallback)
    assert fact["selected_margin_m"] == margins[1]


def test_one_clear_primary_route_preserves_the_original_margin_and_order(proposal_case, monkeypatch):
    policy, _ = proposal_case
    routes = proposals(policy, 3, .1)
    calls = []

    def generate(*args, **kwargs):
        calls.append(args[-1])
        return routes

    monkeypatch.setattr(door_entry_routes, "entry_routes", generate)
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure",
                        lambda *args: rejection() if args[3] is routes[1] else None)
    assert find_routes(proposal_case) == (routes[0], routes[2])
    assert len(calls) == 1 and calls[0] > .06
    assert not policy.entry_route_proposal["fallback_used"]
    assert policy.entry_route_proposal["selected_margin_m"] == calls[0]
    assert policy.entry_route_proposal["selected_clear_count"] == 2


def test_equal_proposal_margins_do_not_generate_the_same_family_twice(serial_scene, monkeypatch):
    backend, motion, observed = serial_scene
    policy = SerialDoorHandoff(backend.config, motion, backend._robot)
    calls, thresholds = [], []

    def generate(*args, **kwargs):
        calls.append(args[-1])
        return proposals(policy, 2, .1)

    def refuse(*args):
        thresholds.append(args[-1])
        return rejection()

    monkeypatch.setattr(door_entry_routes, "entry_routes", generate)
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", refuse)
    assert find_routes((policy, observed)) == ()
    assert calls == [policy.config.safe_distance+policy.config.alignment_tolerance_m]
    assert thresholds == [policy.config.safe_distance]*2
    assert not policy.entry_route_proposal["fallback_used"]


def test_reduced_proposal_margin_cannot_override_real_near_scene_collision(proposal_case, monkeypatch):
    policy, observed = proposal_case
    pose = policy.robot.pose(policy.push.frame).copy()
    poses = []
    calls = []
    original = door_entry_routes._route_clear_failure

    def generate(*args, **kwargs):
        calls.append(args[-1])
        return ((pose,),)

    def checked(*args):
        poses.append(args[-1])
        return original(*args)

    # A fixed 1 mm gap violates the original 2 mm scene floor even when the
    # candidate itself asks for zero displacement and its proposal margin falls.
    collider = next(item for item in policy.push_body_geometry
                    if policy.robot.model.frames[item.parentFrame].name == "left")
    world = policy.robot.data.oMi[collider.parentJoint]*collider.placement
    obstacle_pose = world.copy()
    obstacle_pose.translation[0] += .007
    near = replace(observed.obstacles[1], pose=obstacle_pose, allowed_frames=frozenset())
    case = policy, replace(observed, obstacles=(observed.obstacles[0], near))
    monkeypatch.setattr(door_entry_routes, "entry_routes", generate)
    monkeypatch.setattr(door_entry_routes, "_route_clear_failure", checked)
    assert find_routes(case) == ()
    assert len(calls) == 2 and poses == [policy.config.safe_distance]*2
    assert policy.entry_route_proposal["fallback_used"]
    assert policy.entry_route_proposal["selected_clear_count"] == 0


def test_fallback_route_can_pass_the_same_real_whole_tool_scene_check(proposal_case, monkeypatch):
    policy, observed = proposal_case
    measured = policy.robot.pose(policy.push.frame)
    blocked, clear = measured.copy(), measured.copy()
    blocked.translation[0] += .005
    clear.translation[0] -= .01
    obstacle_pose = measured.copy()
    obstacle_pose.translation[0] += .01
    near = replace(observed.obstacles[1], pose=obstacle_pose, allowed_frames=frozenset())
    panel_pose = observed.obstacles[0].pose.copy()
    panel_pose.translation[1] += 2.
    observed = replace(observed, obstacles=(replace(observed.obstacles[0], pose=panel_pose), near))
    calls = []

    def generate(*args, **kwargs):
        calls.append(args[-1])
        return ((blocked if len(calls) == 1 else clear,),)

    monkeypatch.setattr(door_entry_routes, "entry_routes", generate)
    result = find_routes((policy, observed))
    assert result == ((clear,),) and len(calls) == 2
    assert policy.entry_route_proposal["primary_clear_count"] == 0
    assert policy.entry_route_proposal["selected_clear_count"] == 1
    assert policy.entry_route_proposal["fallback_used"]
