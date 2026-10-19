"""Independent physically gripped objects stay in one complete collision model."""

from dataclasses import replace
from types import SimpleNamespace

import pytest
from tests.task.unisolver import test_curobo_attachment as single

from fastsim_plugin_mission.task.unisolver import Ok
from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.core.attachments import RobotAttachmentState
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError

torch = single.torch


def dual_config():
    config = single._robot_config(slots=16)
    kin = config["robot_cfg"]["kinematics"]
    template = kin["extra_links"].pop("attached_object")
    kin["extra_links"] = {
        slot: dict(template, link_name=slot, parent_link_name=anchor, joint_name=slot + "_joint")
        for slot, anchor in (("attached_object_left", "left_wrist"), ("attached_object_right", "right_wrist"))
    }
    kin["extra_collision_spheres"] = dict.fromkeys(kin["extra_links"], 16)
    return config


def dual_context(revision=1, *, hands=("left", "right")):
    context, payload, attachment = single._context(revision, attached=True)
    assert attachment is not None
    objects, attachments = [], []
    for hand, name in (("left", "phone"), ("right", "charger")):
        link = payload.links[0]
        objects.append(replace(
            payload, object_id=name, pose=replace(payload.pose, position=(1., 0., .5)),
            links=(replace(link, collisions=(replace(link.collisions[0], collision_id=name + "/collision"),)),),
        ))
        if hand in hands:
            attachments.append(replace(attachment, object_id=name, robot_link=hand + "_wrist"))
    return replace(
        context, collision_world=replace(
            context.collision_world, objects=(*objects, context.collision_world.objects[1]),
        ),
        attachments=RobotAttachmentState("robot", revision, tuple(attachments)),
    )


class DualParams(single._KinematicsParams):
    def __init__(self):
        super().__init__(32)

    def get_sphere_index_from_link_name(self, name):
        start = {"attached_object_left": 2, "attached_object_right": 18}[name]
        return torch.arange(start, start + 16)

    def get_number_of_spheres(self, name):
        return len(self.get_sphere_index_from_link_name(name))

    def reset_link_spheres(self, name):
        indices = self.get_sphere_index_from_link_name(name)
        self.link_spheres[0, indices] = 0
        self.link_spheres[0, indices, 3] = -100


class DualManager(single._AttachmentManager):
    def __init__(self, params):
        super().__init__(params)
        self.updates = []

    def update(self, spheres, state, *, link_name, world_objects_pose_offset):
        assert world_objects_pose_offset is None
        self.updates.append(link_name)
        self.kinematics_params.reset_link_spheres(link_name)
        indices = self.kinematics_params.get_sphere_index_from_link_name(link_name)
        self.kinematics_params.link_spheres[0, indices[:len(spheres)]] = spheres


class DualKinematics(single._Kinematics):
    def get_link_poses(self, position, names):
        hand = "left" if names[0] == "left_wrist" else "right"
        assert names == [hand + "_wrist", "attached_object_" + hand]
        x = float(position[0, 0]) if hand == "left" else .5
        return SimpleNamespace(
            position=torch.tensor([[[x, 0., 0.], [x, 0., 0.]]]),
            quaternion=torch.tensor([[[1., 0., 0., 0.], [1., 0., 0., 0.]]]),
        )

    def compute_kinematics(self, state):
        spheres = self._params.link_spheres.clone()
        for slot, x in (("attached_object_left", float(state.position[0, 0])), ("attached_object_right", .5)):
            indices = self._params.get_sphere_index_from_link_name(slot)
            spheres[0, indices, 0] += x
        return SimpleNamespace(robot_spheres=spheres)


class DualSolver(single._Solver):
    def __init__(self):
        params = DualParams()
        self.attachment_manager = DualManager(params)
        self.kinematics = DualKinematics(params)
        self.reset_called = self.destroy_called = False


def sync(backend, solver, context, left=.2):
    state = single.JointState("robot", single.FrameId.world(), ("joint_a",), (left,))
    native = SimpleNamespace(position=torch.tensor([[left]]))
    backend._sync_motion_attachment(single._bindings(), solver, state, native, context.robot_root)
    return {item.object_id: item for item in backend._payload_attestations}


def test_single_arm_keeps_other_hand_payload_and_excludes_both_from_environment():
    backend = CuroboBackend(CuroboConfig(robot_config=dual_config(), device="cpu"))
    context = dual_context()
    assert backend.apply_arm_planning_context(context) == Ok(None)
    solver = DualSolver()
    backend._motion = solver
    first = sync(backend, solver, context)
    second = sync(backend, solver, context, left=.4)
    assert set(first) == set(second) == {"phone", "charger"}
    assert first["charger"].world_spheres == second["charger"].world_spheres
    phone_delta = second["phone"].world_spheres[0].center_world_m[0] - first["phone"].world_spheres[0].center_world_m[0]
    assert phone_delta == pytest.approx(.2)
    assert all(item.actual_count == 2 for item in second.values())
    materialized = backend._materialized_world(
        single._bindings(), context.collision_world, context.robot_root, single.CollisionPolicy(),
    )
    assert materialized.obstacle_ids == ("table/collision",)
    assert int(torch.count_nonzero(solver.attachment_manager.kinematics_params.link_spheres[0, :, 3] > 0)) == 6


@pytest.mark.parametrize("remaining", ["left", "right"])
def test_releasing_one_hand_preserves_the_other_and_restores_released_object_to_world(remaining):
    backend = CuroboBackend(CuroboConfig(robot_config=dual_config(), device="cpu"))
    context = dual_context()
    backend.apply_arm_planning_context(context)
    solver = DualSolver()
    backend._motion = solver
    sync(backend, solver, context)
    released = dual_context(2, hands=(remaining,))
    assert backend.apply_arm_planning_context(released) == Ok(None)
    facts = sync(backend, solver, released)
    kept = "phone" if remaining == "left" else "charger"
    assert set(facts) == {kept}
    materialized = backend._materialized_world(
        single._bindings(), released.collision_world, released.robot_root, single.CollisionPolicy(),
    )
    returned = ("charger" if kept == "phone" else "phone") + "/collision"
    assert set(materialized.obstacle_ids) == {"table/collision", returned}
    assert torch.all(solver.attachment_manager.kinematics_params.get_link_spheres(
        "attached_object_" + ("right" if remaining == "left" else "left"),
    )[:, 3] < 0)


def test_bad_second_payload_does_not_install_partial_context():
    backend = CuroboBackend(CuroboConfig(robot_config=dual_config(), device="cpu"))
    context = dual_context()
    wrong = replace(context, attachments=replace(context.attachments, attachments=(
        context.attachments.attachments[0], replace(context.attachments.attachments[1], robot_link="missing"),
    )))
    result = backend.apply_arm_planning_context(wrong)
    assert result.error.code.value == "attachment_anchor_mismatch"
    assert backend.arm_planning_context is None
    assert backend.apply_arm_planning_context(context) == Ok(None)


def test_second_upload_failure_rolls_back_both_native_slots(monkeypatch):
    backend = CuroboBackend(CuroboConfig(robot_config=dual_config(), device="cpu"))
    context = dual_context()
    backend.apply_arm_planning_context(context)
    solver = DualSolver()
    backend._motion = solver
    original = solver.attachment_manager.update

    def fail(spheres, state, **kwargs):
        original(spheres, state, **kwargs)
        if kwargs["link_name"] == "attached_object_right":
            raise ConfigurationError("right upload failed after write")

    monkeypatch.setattr(solver.attachment_manager, "update", fail)
    with pytest.raises(ConfigurationError, match="right upload"):
        sync(backend, solver, context)
    assert not backend._payload_attestations and not backend._payload_fits
    assert torch.all(solver.attachment_manager.kinematics_params.link_spheres[0, 2:, 3] < 0)


@pytest.mark.parametrize("corruption", [None, "missing_right", "right_geometry", "right_sphere"])
def test_alignment_checks_every_payload_independently(corruption):
    from tests.task.unisolver.test_curobo_alignment import _sample

    from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
        AlignmentBatch,
        ExpectedAttachedObject,
        WorldPose,
        evaluate_alignment,
    )

    backend = CuroboBackend(CuroboConfig(robot_config=dual_config(), device="cpu"))
    context = dual_context()
    backend.apply_arm_planning_context(context)
    solver = DualSolver()
    facts = sync(backend, solver, context)
    sample = _sample()
    expected = tuple(ExpectedAttachedObject(
        object_id=item.object_id, geometry_sha256=item.geometry_sha256, attachment_revision=1,
        anchor_link_id=item.anchor_link_id, anchor_world_pose=item.anchor_world_pose,
        link_from_object=WorldPose(item.link_from_object.position_m, item.link_from_object.quaternion_wxyz),
    ) for item in facts.values())
    attestations = list(facts.values())
    if corruption == "missing_right":
        attestations.pop()
    elif corruption == "right_geometry":
        attestations[1] = replace(attestations[1], geometry_sha256="f" * 64)
    elif corruption == "right_sphere":
        sphere = attestations[1].world_spheres[0]
        with pytest.raises(ValueError, match="do not close through public FK"):
            replace(attestations[1], world_spheres=(
                replace(sphere, center_world_m=(9., 9., 9.)), *attestations[1].world_spheres[1:],
            ))
        return
    sample = replace(sample, simulation=replace(sample.simulation, expected_attachments=tuple(
        sorted(expected, key=lambda item: item.object_id),
    )), curobo=replace(sample.curobo, attached_payload_spheres=tuple(attestations)))
    report = evaluate_alignment(AlignmentBatch((sample,)))
    assert report.accepted is (corruption is None)
    if corruption is None:
        assert len(report.attached_sphere_fit_attestations) == 2
