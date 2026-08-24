from __future__ import annotations

from types import SimpleNamespace

import pytest
import torch

from fastsim_plugin_mission.task.unisolver.arm import ArmMpcStartRequest, ArmMpcStepRequest
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import CuroboBindings
from fastsim_plugin_mission.task.unisolver.core import (
    CollisionElement,
    CollisionLink,
    CollisionObject,
    CollisionPolicy,
    CollisionWorld,
    Cuboid,
    FrameId,
    JointState,
    Ok,
    Pose,
    RobotRootState,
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
    def __init__(
        self,
        *,
        position,
        velocity=None,
        acceleration=None,
        jerk=None,
        joint_names=None,
    ):
        self.position = position
        self.velocity = velocity
        self.acceleration = acceleration
        self.jerk = jerk
        self.joint_names = list(joint_names or ())

    @classmethod
    def from_position(cls, *, position, joint_names):
        return cls(position=position, joint_names=joint_names)

    def get_ordered_joint_state(self, joint_names):
        index = [self.joint_names.index(name) for name in joint_names]
        return FakeJointState(
            position=self.position[:, index],
            velocity=None if self.velocity is None else self.velocity[:, index],
            acceleration=self.acceleration,
            jerk=self.jerk,
            joint_names=joint_names,
        )


class FakeGoal:
    def __init__(self, *, current_state, goal_pose):
        self.current_state = current_state
        self.goal_pose = goal_pose


class FakeMpcConfig:
    last_world = None

    @classmethod
    def load_from_robot_config(cls, _robot, world, **kwargs):
        cls.last_world = world
        return SimpleNamespace(world=world, kwargs=kwargs)


class FakeMpcSolver:
    def __init__(self, config):
        self.config = config
        self.worlds = []
        self.goals = []
        self.resets = 0

    def setup_solve_single(self, goal, num_seeds):
        assert num_seeds == 1
        return goal

    def update_goal(self, goal):
        self.goals.append(goal)

    def update_world(self, world):
        self.worlds.append(world)

    def step(self, state, **kwargs):
        assert kwargs["max_attempts"] == 2
        return SimpleNamespace(
            metrics=SimpleNamespace(
                feasible=torch.tensor(True),
                pose_error=torch.tensor(0.02),
            ),
            js_action=SimpleNamespace(
                position=torch.tensor([[0.2, 0.3]], dtype=torch.float32),
                velocity=torch.tensor([[0.01, 0.02]], dtype=torch.float32),
                joint_names=["joint_a", "joint_b"],
            ),
        )

    def reset(self):
        self.resets += 1


def bindings() -> CuroboBindings:
    return CuroboBindings(
        torch=torch,
        world_config_cls=FakeWorldConfig,
        collision_checker_mesh="mesh",
        pose_cls=FakePose,
        joint_state_cls=FakeJointState,
        goal_cls=FakeGoal,
        mpc_solver_cls=FakeMpcSolver,
        mpc_solver_config_cls=FakeMpcConfig,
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


def state(frame, revision):
    return JointState(
        robot_id="robot",
        frame_id=frame,
        joint_names=("joint_a", "joint_b"),
        position=(0.0, 0.1),
        velocity=(0.0, 0.0),
        revision=revision,
    )


def collision_world(frame, revision):
    return CollisionWorld(
        frame_id=frame,
        revision=revision,
        objects=(
            CollisionObject(
                "door",
                Pose(frame, (1.0, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("door", Cuboid((1.0, 0.05, 1.0))),),
                    ),
                ),
            ),
            CollisionObject(
                "wall",
                Pose(frame, (0.0, 1.0, 0.5), (1.0, 0.0, 0.0, 0.0)),
                (
                    CollisionLink(
                        "root",
                        (CollisionElement("wall", Cuboid((1.0, 0.1, 1.0))),),
                    ),
                ),
            ),
        ),
    )


def test_arm_mpc_door_flow_is_called_only_and_keeps_session_state() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        mpc_bindings_loader=bindings,
    )
    frame = FrameId.planning("robot", 1, "runtime")
    waypoints = (
        Pose(frame, (0.4, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0)),
        Pose(frame, (0.5, 0.1, 0.5), (1.0, 0.0, 0.0, 0.0)),
    )
    assert backend.update_collision_world(collision_world(frame, 1)) == Ok(None)
    session = backend.start_arm_mpc(
        ArmMpcStartRequest(
            waypoints=waypoints,
            current_state=state(frame, 1),
            collision_policy=CollisionPolicy(frozenset({"door"})),
        )
    )

    assert "door" not in FakeMpcConfig.last_world.get("cuboid", {})
    assert "wall" in FakeMpcConfig.last_world["cuboid"]

    session.advance(state(frame, 2), 1)
    assert backend.update_collision_world(collision_world(frame, 2)) == Ok(None)
    result = session.step(
        ArmMpcStepRequest(
            current_state=state(frame, 3),
        )
    )
    assert result.feasible
    assert result.pose_error == pytest.approx(0.02)
    assert result.command.position == pytest.approx((0.2, 0.3))
    assert session.current_waypoint_index == 1

    solver = backend._mpc
    session.close()
    assert solver.resets == 1


def test_mpc_root_motion_refreshes_world_and_world_fixed_goal() -> None:
    backend = CuroboBackend(
        CuroboConfig(robot_config=robot_config(), device="cpu"),
        mpc_bindings_loader=bindings,
    )
    frame = FrameId.world()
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
    root = RobotRootState(
        "robot",
        Pose(frame, (10.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=1,
    )
    assert backend.update_collision_world(world) == Ok(None)
    assert backend.update_robot_root(root) == Ok(None)
    session = backend.start_arm_mpc(
        ArmMpcStartRequest(
            waypoints=(
                Pose(frame, (10.4, 0.0, 0.5), (1.0, 0.0, 0.0, 0.0)),
            ),
            current_state=state(frame, 1),
        )
    )
    assert FakeMpcConfig.last_world["cuboid"]["box/collision/0"]["pose"][:3] == pytest.approx(
        (1.0, 0.0, 0.0)
    )

    moved_root = RobotRootState(
        "robot",
        Pose(frame, (11.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
        revision=2,
    )
    result = session.step(
        ArmMpcStepRequest(
            current_state=state(frame, 2),
            robot_root=moved_root,
        )
    )

    assert result.feasible
    assert backend._mpc.worlds[-1]["cuboid"]["box/collision/0"]["pose"][:3] == pytest.approx(
        (0.0, 0.0, 0.0)
    )
    assert backend._mpc.goals[-1].goal_pose.position.tolist() == pytest.approx(
        [-0.6, 0.0, 0.5]
    )
