"""Compliant contact must not be mistaken for TCP rigidity or force closure."""

from types import SimpleNamespace as NS

import pytest


@pytest.fixture
def contact_scene():
    coal = pytest.importorskip("coal")
    pin = pytest.importorskip("pinocchio")
    np = pytest.importorskip("numpy")
    from fastsim_wholebody_qp import Obstacle

    from fastsim_plugin_mission.task.motions.grasp_contact import GraspContactWitness

    robot = NS(
        model=NS(frames=[NS(name="first"), NS(name="second")]),
        geometry=NS(geometryObjects=[
            NS(parentFrame=i, parentJoint=i, placement=pin.SE3.Identity(), geometry=coal.Box(.01, .03, .04))
            for i in range(2)
        ]),
        data=NS(oMi=[pin.SE3(np.eye(3), np.array([x, 0., 0.])) for x in [-.015, .015]]),
    )
    obstacle = Obstacle("handle", coal.Cylinder(.01, .2), pin.SE3.Identity())
    witness = GraspContactWitness(robot, NS(geometry="handle", robot_frames=("first", "second")), .002)
    return robot, (obstacle,), witness


def test_opposing_exact_contacts_allow_surface_sliding(contact_scene):
    robot, obstacles, witness = contact_scene
    assert witness.observe(obstacles)["established"]
    for pose in robot.data.oMi:
        pose.translation[2] += .01
    observed = witness.observe(obstacles)
    assert observed["retained"]
    assert all(abs(gap) < 1e-8 for gap in observed["gaps_m"].values())


@pytest.mark.parametrize("offset", [-.003, .003])
def test_separation_or_deep_penetration_loses_contact(contact_scene, offset):
    robot, obstacles, witness = contact_scene
    witness.observe(obstacles)
    robot.data.oMi[0].translation[0] += offset
    assert not witness.observe(obstacles)["retained"]


def test_same_side_contacts_do_not_establish_grasp(contact_scene):
    robot, obstacles, witness = contact_scene
    robot.data.oMi[1] = robot.data.oMi[0].copy()
    assert not witness.observe(obstacles)["established"]


def test_later_contacts_cannot_redefine_initial_witness(contact_scene):
    _, obstacles, witness = contact_scene
    assert not witness.observe(())["established"]
    assert not witness.observe(obstacles)["established"]


def test_missing_contact_geometry_is_not_retained(contact_scene):
    _, obstacles, witness = contact_scene
    assert witness.observe(obstacles)["retained"]
    assert not witness.observe(())["retained"]


def test_triangle_normal_jump_does_not_erase_existing_contact_pair(contact_scene, monkeypatch):
    import coal
    import numpy as np

    _, obstacles, witness = contact_scene
    assert witness.observe(obstacles)["retained"]
    original = coal.distance

    def seam_normal(*args):
        gap = original(*args)
        args[-1].normal = np.array([1., 0., 0.])
        return gap

    monkeypatch.setattr(coal, "distance", seam_normal)
    assert witness.observe(obstacles)["retained"]


def test_both_fingers_on_one_side_cannot_retain_original_grasp(contact_scene):
    robot, obstacles, witness = contact_scene
    assert witness.observe(obstacles)["retained"]
    robot.data.oMi[1] = robot.data.oMi[0].copy()
    assert not witness.observe(obstacles)["retained"]


def test_pair_can_roll_around_handle_without_frozen_world_separator(contact_scene):
    import numpy as np
    import pinocchio as pin

    robot, obstacles, witness = contact_scene
    assert witness.observe(obstacles)["retained"]
    rotation = pin.SE3(pin.rpy.rpyToMatrix(0., 0., np.pi * .6), np.zeros(3))
    robot.data.oMi = [rotation * pose for pose in robot.data.oMi]
    assert witness.observe(obstacles)["retained"]
