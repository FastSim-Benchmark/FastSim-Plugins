"""A clear measured jaw is not permission for a colliding next opening."""

import xml.etree.ElementTree as ET
from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task.test_incremental_release import blocker
from tests.task.test_incremental_release import scene as _scene

from fastsim_plugin_mission.task.motions.release_opening import ReleaseOpening

scene = _scene


def catalog(robot):
    return SimpleNamespace(
        links=tuple(SimpleNamespace(link_id=name, authored_name=name, entity_id="robot")
                    for name in ("jaw_a", "jaw_b")),
        articulations=(SimpleNamespace(entity_id="robot", joints=tuple(
            SimpleNamespace(joint_id=joint.get("name"), authored_name=joint.get("name"))
            for joint in ET.parse(robot.urdf).getroot().findall("joint"))),),
        point_closures=(),
    )


def opening(scene, *, robot=None, passive=()):
    release, _, _, _ = scene
    robot = release.robot if robot is None else robot
    return ReleaseOpening(release.config, robot, release.pull, "handle", catalog(robot), passive)


def test_clear_partial_opening_preserves_full_measurement_and_shared_fk(scene):
    import numpy as np

    release, state, handle, _ = scene
    sweep = opening(scene)
    before = tuple(item.homogeneous.copy() for item in release.robot.data.oMi)
    measured = dict(state.positions)
    assert sweep.admit(measured, {"grip": .0005}, (handle,), .02)
    assert sweep.status == "admitted_model_path" and sweep.sample_count == 17
    assert state.positions == measured
    for first, second in zip(before, release.robot.data.oMi, strict=True):
        np.testing.assert_array_equal(first, second.homogeneous)


def test_clearance_opening_keeps_both_fingers_strictly_clear_of_handle(scene):
    _, state, handle, _ = scene
    sweep = opening(scene)
    measured = {**state.positions, "grip": .0025}
    assert sweep.admit(measured, {"grip": .003}, (handle,), .02, retain_grasp_contact=False)
    assert sweep.minimum_clearance_m >= sweep.config.safe_distance and sweep.sample_count == 17


def test_clearance_opening_does_not_inherit_original_grasp_contact_floor(scene):
    _, state, handle, _ = scene
    sweep = opening(scene)
    measured = {**state.positions, "grip": .0015}
    assert sweep.admit(measured, {"grip": .002}, (handle,), .02)
    assert not sweep.admit(measured, {"grip": .002}, (handle,), .02, retain_grasp_contact=False)
    assert sweep.status == "opening_scene_sweep"


def test_clear_measured_finger_cannot_reapproach_handle_during_extra_opening(scene):
    import numpy as np
    import pinocchio as pin

    _, state, handle, _ = scene
    handle = replace(handle, pose=pin.SE3(np.eye(3), np.array([0., .017, 0.])))
    measured = {**state.positions, "grip": .0025}
    sweep = opening(scene)
    # The near finger starts 2.5 mm away; another opening would reduce it to
    # 1.5 mm. An already-cleared hand cannot use the old grasp allowance.
    assert sweep.admit(measured, {"grip": .0035}, (handle,), .02)
    assert not sweep.admit(measured, {"grip": .0035}, (handle,), .02, retain_grasp_contact=False)
    assert sweep.status == "opening_scene_sweep"


@pytest.mark.parametrize("mode", [None, 0, "strict"])
def test_release_contact_mode_rejects_nonboolean_values(scene, mode):
    _, state, handle, _ = scene
    with pytest.raises(ValueError, match="contact mode must be boolean"):
        opening(scene).admit(state.positions, {"grip": .0005}, (handle,), .02, retain_grasp_contact=mode)


def test_safe_endpoints_do_not_admit_collision_during_opening(scene):
    _, state, handle, _ = scene
    sweep = opening(scene)
    rim = blocker("rim", (0., .016, 0.))
    assert not sweep.admit(state.positions, {"grip": .02}, (handle, rim), .02)
    assert sweep.status == "opening_scene_sweep"


def test_old_clearance_does_not_hide_current_nearby_finger_obstacle(scene):
    _, state, handle, _ = scene
    sweep = opening(scene)
    rim = blocker("rim", (0., .0142, 0.))
    # Current gap is 2.2 mm. The candidate would consume that clearance.
    assert not sweep.admit(state.positions, {"grip": .0005}, (handle, rim), .02)
    assert sweep.status == "opening_scene_sweep"


def test_obstacle_velocity_is_bounded_over_actual_scheduled_duration(scene):
    import numpy as np

    _, state, handle, _ = scene
    sweep = opening(scene)
    rim = replace(blocker("rim", (0., .018, 0.)), linear_velocity=np.array([0., -1., 0.]))
    assert not sweep.admit(state.positions, {"grip": .0005}, (handle, rim), .02)


def test_opening_checks_other_robot_branch(scene, tmp_path):
    from fastsim_wholebody_qp import RobotModel

    release, state, handle, _ = scene
    path = tmp_path / "other-hand.urdf"
    path.write_text(release.robot.urdf.read_text().replace("</robot>", """
      <link name="other_hand"><collision><geometry><sphere radius="0.003"/></geometry></collision></link>
      <joint name="other_mount" type="fixed"><parent link="base"/><child link="other_hand"/>
        <origin xyz="0 0.0142 0"/></joint></robot>"""))
    robot = RobotModel(path, "tool")
    sweep = opening(scene, robot=robot)
    assert not sweep.admit(state.positions, {"grip": .0005}, (handle,), .02)
    assert sweep.status == "opening_self_sweep"


def test_missing_closure_never_freezes_a_passive_coordinate(scene, tmp_path):
    from fastsim_wholebody_qp import RobotModel

    release, _, _, _ = scene
    path = tmp_path / "passive.urdf"
    path.write_text(release.robot.urdf.read_text().replace("</robot>", """
      <link name="passive_tip"/>
      <joint name="passive" type="revolute"><parent link="palm"/><child link="passive_tip"/>
        <axis xyz="0 0 1"/><limit lower="-1" upper="1" effort="0" velocity="1"/></joint></robot>"""))
    robot = RobotModel(path, "tool")
    with pytest.raises(ValueError, match="passive coordinates require captured point closures"):
        opening(scene, robot=robot, passive=("passive",))


def test_actuated_opening_axis_cannot_be_claimed_as_passive(scene):
    with pytest.raises(ValueError, match="opening axes cannot be passive"):
        opening(scene, passive=("grip",))


def test_only_driver_connected_closures_are_projected(scene, tmp_path, monkeypatch):
    import fastsim_kinematics
    from fastsim_wholebody_qp import RobotModel

    release, _, _, _ = scene
    path = tmp_path / "independent-hands.urdf"
    path.write_text(release.robot.urdf.read_text().replace("</robot>", """
      <link name="passive_tip"/><link name="other_hand"/><link name="other_tip"/>
      <joint name="passive" type="revolute"><parent link="palm"/><child link="passive_tip"/>
        <limit lower="-1" upper="1" effort="0" velocity="1"/></joint>
      <joint name="other_drive" type="prismatic"><parent link="base"/><child link="other_hand"/>
        <limit lower="0" upper="1" effort="10" velocity="1"/></joint>
      <joint name="other_passive" type="revolute"><parent link="other_hand"/><child link="other_tip"/>
        <limit lower="-1" upper="1" effort="0" velocity="1"/></joint></robot>"""))
    robot = RobotModel(path, "tool")
    facts = catalog(robot)
    facts.links += tuple(SimpleNamespace(link_id=name, authored_name=name, entity_id="robot")
                         for name in ("passive_tip", "other_hand", "other_tip"))
    facts.point_closures = tuple(SimpleNamespace(
        closure_id=name, entity_id="robot", link_a_id=a, link_b_id=b,
        anchor_a_m=(0., 0., 0.), anchor_b_m=(0., 0., 0.), coupled_joint_ids=coupled,
    ) for name, a, b, coupled in (
        ("left", "jaw_a", "passive_tip", ("grip", "passive")),
        ("right", "other_hand", "other_tip", ("other_drive", "other_passive")),
    ))
    captured = []
    monkeypatch.setattr(fastsim_kinematics, "PointClosureProjector",
                        lambda model, closures, passive: captured.append((closures, passive)))
    sweep = ReleaseOpening(release.config, robot, release.pull, "handle", facts, ("passive", "other_passive"))
    assert sweep.projected_closure_ids == ("left",)
    assert captured[0][1] == ("passive",)
    assert tuple(item.name for item in captured[0][0]) == ("left",)
    # Retain the complete captured topology for later coherence checks.
    assert sweep.closure_signature == facts.point_closures


@pytest.fixture
def mimic_scene(scene, tmp_path):
    from fastsim_wholebody_qp import RobotModel

    release, state, handle, _ = scene
    path = tmp_path / "mimic-components.urdf"
    extra = []
    coordinates = (
        ("passive", "passive_tip", "palm", None, 1.),
        ("passive_two", "passive_two_tip", "palm", None, 1.),
        ("zz_driver_alias_a", "zz_driver_alias_a_tip", "palm", "grip", -1.),
        ("zz_driver_alias_b", "zz_driver_alias_b_tip", "palm", "grip", -2.),
        ("zz_passive_alias_a", "zz_passive_alias_a_tip", "palm", "passive", -1.),
        ("zz_passive_alias_b", "zz_passive_alias_b_tip", "palm", "passive", -2.),
        ("other_drive", "other_hand", "base", None, 1.),
        ("other_passive", "other_tip", "other_hand", None, 1.),
        ("zero_driver_alias", "zero_alias_tip", "other_hand", "grip", 0.),
    )
    for name, link, parent, leader, multiplier in coordinates:
        mimic = "" if leader is None else f'<mimic joint="{leader}" multiplier="{multiplier}"/>'
        effort = 10 if name == "other_drive" else 0
        extra.append(f'''<link name="{link}"/>
          <joint name="{name}" type="prismatic"><parent link="{parent}"/><child link="{link}"/>
            <axis xyz="1 0 0"/>{mimic}<limit lower="-1" upper="1" effort="{effort}" velocity="1"/>
          </joint>''')
    path.write_text(release.robot.urdf.read_text().replace("</robot>", "".join(extra)+"</robot>"))
    robot = RobotModel(path, "tool")
    facts = catalog(robot)
    facts.links += tuple(SimpleNamespace(link_id=link, authored_name=link, entity_id="robot")
                         for _, link, _, _, _ in coordinates)
    facts.point_closures = tuple(SimpleNamespace(
        closure_id=name, entity_id="robot", link_a_id=a, link_b_id=b,
        anchor_a_m=(0., 0., 0.), anchor_b_m=(0., 0., 0.), coupled_joint_ids=coupled,
    ) for name, a, b, coupled in (
        ("a-driven", "zz_driver_alias_b_tip", "zz_passive_alias_b_tip", ("zz_driver_alias_b", "zz_passive_alias_b")),
        ("b-connected", "zz_passive_alias_a_tip", "passive_two_tip", ("zz_passive_alias_a", "passive_two")),
        ("c-right", "other_hand", "other_tip", ("other_passive",)),
        ("d-zero", "zero_alias_tip", "other_tip", ("zero_driver_alias", "other_passive")),
    ))
    measured = {**state.positions, "passive": 0., "passive_two": 0.,
                "other_drive": .7, "other_passive": .000075}
    return release, robot, facts, measured, handle


@pytest.mark.parametrize("multilevel", [False, True])
@pytest.mark.parametrize("physical_extras", ["none", "fixed", "fixed_and_mimic"])
def test_follower_roots_connect_passive_leader_without_idealizing_other_hand(mimic_scene, multilevel, physical_extras):
    release, robot, facts, measured, handle = mimic_scene
    if multilevel:
        # Equivalent factored rules isolate graph continuation. Pinocchio's
        # native loader only accepts the flattened mimic URDF used by the
        # fixture; this test does not claim native nested-mimic support.
        robot.mimic = {**robot.mimic,
                       "zz_driver_alias_b": ("zz_driver_alias_a", 2., 0.),
                       "zz_passive_alias_b": ("zz_passive_alias_a", 2., 0.),
                       "zero_driver_alias": ("zz_driver_alias_b", 0., 0.)}
    measured = dict(measured)
    if physical_extras != "none":
        measured.update({joint.get("name"): 0. for joint in ET.parse(robot.urdf).getroot().findall("joint")
                         if joint.get("type") == "fixed"})
    if physical_extras == "fixed_and_mimic":
        def scalar(name):
            if name in robot.mimic:
                leader, multiplier, offset = robot.mimic[name]
                return scalar(leader)*multiplier+offset
            return measured[name]

        measured.update({name: scalar(name) for name in robot.mimic})
    sweep = ReleaseOpening(release.config, robot, release.pull, "handle", facts,
                           ("passive", "passive_two", "other_passive"))
    assert sweep.projected_closure_ids == ("a-driven", "b-connected")
    assert sweep.projector.passive_joints == ("passive", "passive_two")
    predicted = []
    seeds = []
    original_project = sweep.projector.project

    def project(start, targets):
        seeds.append(dict(start))
        result = original_project(start, targets)
        if result.success:
            predicted.append(dict(result.positions))
        return result

    sweep.projector.project = project
    original = dict(measured)
    assert sweep.admit(measured, {"grip": .0005}, (handle,), .02)
    assert len(predicted) == 17
    assert seeds[0] == {name: measured[name] for name in robot.independent}
    assert all(set(seed) == set(robot.independent) for seed in seeds)
    assert predicted[-1]["passive"] == pytest.approx(.0005, abs=1e-6)
    assert predicted[-1]["passive_two"] == pytest.approx(-.0005, abs=1e-6)
    for row in predicted:
        assert set(row) == set(robot.independent)
        assert all(row[name] == value for name, value in measured.items()
                   if name in robot.independent and name not in {"grip", "passive", "passive_two"})
    # The unrelated right closure deliberately starts with a nonzero residual.
    # Neither it nor the zero-multiplier bridge grants permission to fix it.
    assert predicted[-1]["other_passive"] == .000075
    assert measured == original


@pytest.mark.parametrize("missing", ["grip", "other_passive"])
def test_physical_measurement_cannot_omit_an_independent_coordinate(mimic_scene, missing):
    release, robot, facts, measured, handle = mimic_scene
    sweep = ReleaseOpening(release.config, robot, release.pull, "handle", facts,
                           ("passive", "passive_two", "other_passive"))
    measured = {name: value for name, value in measured.items() if name != missing}
    measured["tool_fixed"] = 0.
    with pytest.raises(ValueError, match="omits independent coordinates"):
        sweep.admit(measured, {"grip": .0005}, (handle,), .02)


def test_physical_measurement_rejects_an_unknown_extra_coordinate(scene):
    _, state, handle, _ = scene
    with pytest.raises(ValueError, match="unmodeled coordinates"):
        opening(scene).admit({**state.positions, "unknown_fixed": 0.}, {"grip": .0005}, (handle,), .02)


@pytest.mark.parametrize("extra", ["tool_fixed", "opposed"])
@pytest.mark.parametrize("value", [float("nan"), True])
def test_physical_extra_coordinate_must_remain_finite_numeric(scene, extra, value):
    _, state, handle, _ = scene
    with pytest.raises(ValueError, match="finite numeric positions"):
        opening(scene).admit({**state.positions, extra: value}, {"grip": .0005}, (handle,), .02)


@pytest.mark.parametrize("leader,multiplier,message", [
    ("zz_driver_alias_a", 1., "cycle"),
    ("missing_leader", 1., "independent coordinate"),
    ("missing_leader", 0., "independent coordinate"),
])
def test_invalid_mimic_root_never_creates_a_frozen_dependency(mimic_scene, leader, multiplier, message):
    release, robot, facts, _, _ = mimic_scene
    robot.mimic = {**robot.mimic, "zz_driver_alias_a": (leader, multiplier, 0.)}
    with pytest.raises(ValueError, match=message):
        ReleaseOpening(release.config, robot, release.pull, "handle", facts,
                       ("passive", "passive_two", "other_passive"))


@pytest.mark.parametrize("role", ["active", "passive"])
def test_follower_declaration_cannot_silently_command_or_project_its_leader(mimic_scene, role):
    release, robot, facts, _, _ = mimic_scene
    pull = replace(release.pull, open_joints={"zz_driver_alias_a": -.001}) if role == "active" else release.pull
    passive = ("zz_passive_alias_a",) if role == "passive" else ("passive", "passive_two", "other_passive")
    with pytest.raises(ValueError, match=f"{('opening' if role == 'active' else 'passive')} axes must be independent"):
        ReleaseOpening(release.config, robot, pull, "handle", facts, passive)


def test_projection_failure_does_not_return_a_frozen_passive_path(scene):
    _, state, handle, _ = scene
    sweep = opening(scene)
    sweep.projector = SimpleNamespace(project=lambda *args: SimpleNamespace(success=False, status="singular"))
    assert not sweep.admit(state.positions, {"grip": .0005}, (handle,), .02)
    assert sweep.status == "projection_singular" and sweep.sample_count == 0


@pytest.mark.parametrize("duration", [0., -1., float("nan")])
def test_unbounded_physical_duration_is_rejected(scene, duration):
    _, state, handle, _ = scene
    with pytest.raises(ValueError, match="positive physical duration"):
        opening(scene).admit(state.positions, {"grip": .0005}, (handle,), duration)


def test_prediction_cannot_drive_the_wrist(scene):
    _, state, handle, _ = scene
    with pytest.raises(ValueError, match="declared opening axes"):
        opening(scene).admit(state.positions, {"wrist_x": .0005}, (handle,), .02)


@pytest.mark.parametrize("target", [.041, -.001, float("nan")])
def test_tree_only_prediction_still_enforces_actuator_limits(scene, target):
    _, state, handle, _ = scene
    with pytest.raises(ValueError, match="finite scalar joint limit"):
        opening(scene).admit(state.positions, {"grip": target}, (handle,), .02)
