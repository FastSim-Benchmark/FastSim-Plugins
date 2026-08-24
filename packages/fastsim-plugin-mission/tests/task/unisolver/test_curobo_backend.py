from __future__ import annotations

from types import SimpleNamespace

import pytest
import torch

from fastsim_plugin_mission.task.unisolver.arm import (
    ArmPlanningContext,
    FkRequest,
    IkRequest,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import CuroboBindings
from fastsim_plugin_mission.task.unisolver.core import (
    ArmContextErrorCode,
    AttachedObject,
    Capability,
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
    CollisionWorldConsumer,
    Cuboid,
    Err,
    FrameId,
    JointState,
    Ok,
    Pose,
    RobotAttachmentState,
    RobotRootConsumer,
    RobotRootState,
    RobotStateUpdateErrorCode,
    Transform,
)


class FakeWorldConfig:
    @classmethod
    def from_dict(cls, data):
        return data


class FakePose:
    def __init__(self, *, position, quaternion):
        self.position = position
        self.quaternion = quaternion


class FakeJointState:
    def __init__(self, *, position, joint_names, **kwargs):
        self.position = position
        self.joint_names = list(joint_names)
        for name, value in kwargs.items():
            setattr(self, name, value)

    @classmethod
    def from_position(cls, *, position, joint_names):
        return cls(position=position, joint_names=joint_names)

    def get_ordered_joint_state(self, names):
        indices = [self.joint_names.index(name) for name in names]
        return FakeJointState(
            position=self.position[:, indices],
            joint_names=names,
        )


class FakeMotionConfig:
    @classmethod
    def load_from_robot_config(cls, robot, world, **kwargs):
        return SimpleNamespace(robot=robot, world=world, kwargs=kwargs)


class FakePlanConfig:
    def __init__(self, **kwargs):
        self.kwargs = kwargs


class FakeMotionSolver:
    def __init__(self, config):
        self.config = config
        self.kinematics = SimpleNamespace(joint_names=["joint_a", "joint_b"])
        self.worlds = []

    def update_world(self, world):
        self.worlds.append(world)

    def plan_single(self, start, goal, plan_config):
        assert start.joint_names == ["joint_a", "joint_b"]
        assert goal.position.tolist() == pytest.approx([0.4, 0.1, 0.5])
        assert plan_config.kwargs["max_attempts"] == 30
        trajectory = SimpleNamespace(
            position=torch.tensor([[0.0, 0.1], [0.2, 0.3]]),
            velocity=torch.tensor([[0.0, 0.0], [0.1, 0.1]]),
            acceleration=torch.zeros((2, 2)),
            jerk=torch.zeros((2, 2)),
            joint_names=["joint_a", "joint_b"],
        )
        return SimpleNamespace(
            success=torch.tensor([True]),
            status="success",
            position_error=torch.tensor([0.001]),
            rotation_error=torch.tensor([0.002]),
            goalset_index=None,
            get_interpolated_plan=lambda: trajectory,
        )


class PersistentWorldChecker:
    def __init__(self, world):
        self.obstacles = {
            collision_id
            for bucket in world.values()
            for collision_id in bucket
        }

    def clear_cache(self):
        self.obstacles.clear()


class PersistentWorldMotionSolver(FakeMotionSolver):
    def __init__(self, config):
        super().__init__(config)
        self.world_coll_checker = PersistentWorldChecker(config.world)

    def update_world(self, world):
        super().update_world(world)
        self.world_coll_checker.obstacles.update(
            collision_id
            for bucket in world.values()
            for collision_id in bucket
        )

    def plan_single(self, start, goal, plan_config):
        if self.world_coll_checker.obstacles:
            return SimpleNamespace(success=False, status="world collision")
        return super().plan_single(start, goal, plan_config)


class FakeIkConfig:
    @classmethod
    def load_from_robot_config(cls, robot, world, **kwargs):
        return SimpleNamespace(robot=robot, world=world, kwargs=kwargs)


class FakeIkSolver:
    def __init__(self, config):
        self.config = config
        self.joint_names = ["joint_a", "joint_b"]

    def solve_single(self, *, goal_pose, seed_config, retract_config):
        assert seed_config is None
        return SimpleNamespace(
            success=torch.tensor([True]),
            status="success",
            js_solution=SimpleNamespace(
                position=torch.tensor([[0.2, 0.3]]),
                joint_names=["joint_a", "joint_b"],
            ),
            position_error=torch.tensor([0.001]),
            rotation_error=torch.tensor([0.002]),
            solve_time=0.01,
            goalset_index=torch.tensor([0]),
        )

    def fk(self, position):
        assert position.tolist() == pytest.approx([0.2, 0.3])
        return SimpleNamespace(
            ee_position=torch.tensor([0.4, 0.1, 0.5]),
            ee_quaternion=torch.tensor([1.0, 0.0, 0.0, 0.0]),
            links_position=torch.tensor([[0.1, 0.0, 0.2]]),
            links_quaternion=torch.tensor([[1.0, 0.0, 0.0, 0.0]]),
            link_names=["wrist"],
        )


def robot_config():
    return {
        "robot_cfg": {
            "kinematics": {
                "cspace": {"joint_names": ["joint_a", "joint_b"]},
                "lock_joints": {},
            }
        }
    }


def motion_bindings():
    return CuroboBindings(
        torch=torch,
        world_config_cls=FakeWorldConfig,
        collision_checker_mesh="mesh",
        pose_cls=FakePose,
        joint_state_cls=FakeJointState,
        motion_gen_cls=FakeMotionSolver,
        motion_gen_config_cls=FakeMotionConfig,
        motion_plan_config_cls=FakePlanConfig,
    )


def persistent_world_motion_bindings():
    return CuroboBindings(
        torch=torch,
        world_config_cls=FakeWorldConfig,
        collision_checker_mesh="mesh",
        pose_cls=FakePose,
        joint_state_cls=FakeJointState,
        motion_gen_cls=PersistentWorldMotionSolver,
        motion_gen_config_cls=FakeMotionConfig,
        motion_plan_config_cls=FakePlanConfig,
    )


def ik_bindings():
    return CuroboBindings(
        torch=torch,
        world_config_cls=FakeWorldConfig,
        collision_checker_mesh="mesh",
        pose_cls=FakePose,
        joint_state_cls=FakeJointState,
        ik_solver_cls=FakeIkSolver,
        ik_solver_config_cls=FakeIkConfig,
    )


def test_typed_motion_ik_and_fk_results() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=motion_bindings,
        ik_bindings_loader=ik_bindings,
    )
    assert isinstance(backend, CollisionWorldConsumer)
    assert isinstance(backend, RobotRootConsumer)
    assert backend.supports(Capability.WORLD_COLLISION_CONTROL)
    frame = FrameId.planning("robot", 1, "runtime")
    state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
    )
    goal = Pose(frame, (0.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0))

    motion = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
    assert motion.status is PlanStatus.SUCCESS
    assert motion.trajectory.position[-1] == pytest.approx((0.2, 0.3))

    ik = backend.solve_ik(IkRequest((goal,), state))
    assert ik.success
    assert ik.solution.position == pytest.approx((0.2, 0.3))

    fk_state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.2, 0.3),
    )
    fk = backend.solve_fk(FkRequest(fk_state, ("wrist",)))
    assert fk.end_effector_pose.position == pytest.approx((0.4, 0.1, 0.5))
    assert set(fk.link_poses) == {"wrist"}


def test_collision_policy_clears_disabled_obstacle_from_native_cache() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=persistent_world_motion_bindings,
        ik_bindings_loader=ik_bindings,
    )
    frame = FrameId.world()
    state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
    )
    goal = Pose(frame, (0.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0))
    world = CollisionWorld(
        frame,
        1,
        (
            CollisionObject(
                "box",
                Pose(frame, (0.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (
                            CollisionElement(
                                "box/collision/0",
                                Cuboid((0.2, 0.2, 0.2)),
                            ),
                        ),
                    ),
                ),
            ),
        ),
    )
    assert backend.update_collision_world(world) == Ok(None)

    blocked = backend.plan_to_pose(PosePlanRequest(state, (goal,)))
    assert blocked.status is PlanStatus.INFEASIBLE

    allowed = backend.plan_to_pose(
        PosePlanRequest(
            state,
            (goal,),
            collision_policy=CollisionPolicy(frozenset({"box/collision/0"})),
        )
    )
    assert allowed.status is PlanStatus.SUCCESS


def test_robot_root_moves_goal_world_and_fk_across_curobo_origin() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=motion_bindings,
        ik_bindings_loader=ik_bindings,
    )
    frame = FrameId.world()
    state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
    )
    root = RobotRootState(
        "robot",
        Pose(frame, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=1,
    )
    world = CollisionWorld(
        frame,
        1,
        (
            CollisionObject(
                "box",
                Pose(frame, (11.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("box/collision/0", Cuboid((0.2, 0.2, 0.2))),),
                    ),
                ),
            ),
        ),
    )
    assert backend.update_collision_world(world) == Ok(None)
    assert backend.update_robot_root(root) == Ok(None)

    result = backend.plan_to_pose(
        PosePlanRequest(
            state,
            (Pose(frame, (10.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0)),),
        )
    )
    assert result.success
    assert backend._motion.config.world["cuboid"]["box/collision/0"]["pose"][:3] == pytest.approx(
        (1.0, 0.0, 0.0)
    )

    moved_root = RobotRootState(
        "robot",
        Pose(frame, (11.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=2,
    )
    assert backend.update_robot_root(moved_root) == Ok(None)
    stale_root_result = backend.update_robot_root(root)
    assert isinstance(stale_root_result, Err)
    assert stale_root_result.error.code is RobotStateUpdateErrorCode.STALE_REVISION
    backend.plan_to_pose(
        PosePlanRequest(
            state,
            (Pose(frame, (11.4, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0)),),
        )
    )
    assert backend._motion.worlds[-1]["cuboid"]["box/collision/0"]["pose"][:3] == pytest.approx(
        (0.0, 0.0, 0.0)
    )

    fk_state = JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.2, 0.3),
    )
    fk = backend.solve_fk(FkRequest(fk_state, robot_root=moved_root))
    assert fk.end_effector_pose.position == pytest.approx((11.4, 0.1, 0.5))


def _arm_context(
    revision: int,
    *,
    root_x: float = 0.0,
    attached: bool = False,
) -> ArmPlanningContext:
    frame = FrameId.world()
    collision_object = CollisionObject(
        "box",
        Pose(frame, (1.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        (
            CollisionLink(
                "root",
                (
                    CollisionElement(
                        "box/collision/0",
                        Cuboid((0.2, 0.2, 0.2)),
                    ),
                ),
            ),
        ),
    )
    attachments = (
        (
            AttachedObject(
                object_id="box",
                robot_id="robot",
                robot_link="wrist",
                    link_from_object=Transform(
                        (0.0, 0.0, 0.0),
                        (1.0, 0.0, 0.0, 0.0),
                    ),
            ),
        )
        if attached
        else ()
    )
    return ArmPlanningContext(
        revision=revision,
        collision_world=CollisionWorld(frame, revision, (collision_object,)),
        robot_root=RobotRootState(
            "robot",
            Pose(frame, (root_x, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            revision=revision,
        ),
        attachments=RobotAttachmentState(
            "robot",
            revision,
            attachments,
        ),
    )


def test_arm_context_update_is_atomic_and_rejects_unsupported_attachments() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        motion_bindings_loader=motion_bindings,
        ik_bindings_loader=ik_bindings,
    )
    accepted = _arm_context(2)

    assert backend.apply_arm_planning_context(accepted) == Ok(None)
    assert backend.arm_planning_context == accepted
    assert backend.collision_world == accepted.collision_world
    assert backend.robot_root_state == accepted.robot_root
    assert not backend.supports(Capability.WORLD_ATTACHMENT_CONTROL)

    stale = backend.apply_arm_planning_context(_arm_context(1))
    assert isinstance(stale, Err)
    assert stale.error.code is ArmContextErrorCode.STALE_REVISION

    conflict = backend.apply_arm_planning_context(_arm_context(2, root_x=1.0))
    assert isinstance(conflict, Err)
    assert conflict.error.code is ArmContextErrorCode.REVISION_CONFLICT

    unsupported = backend.apply_arm_planning_context(_arm_context(3, attached=True))
    assert isinstance(unsupported, Err)
    assert unsupported.error.code is ArmContextErrorCode.UNSUPPORTED_ATTACHMENTS

    assert backend.arm_planning_context == accepted
    assert backend.collision_world == accepted.collision_world
    assert backend.robot_root_state == accepted.robot_root
