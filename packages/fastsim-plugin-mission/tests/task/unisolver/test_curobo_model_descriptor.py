from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.task.unisolver.arm import ArmSolverModelDescriptorProvider
from fastsim_plugin_mission.task.unisolver.backends.curobo import CuroboBackend, CuroboConfig
from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboWorkspace
from fastsim_plugin_mission.task.unisolver.backends.curobo.bindings import CuroboBindings
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    alignment_source_from_model_descriptor,
)
from fastsim_plugin_mission.task.unisolver.core import (
    CollisionPolicy,
    Err,
    FrameId,
    Ok,
    RobotRootState,
    Transform,
)
from fastsim_plugin_mission.task.unisolver.core.errors import ConfigurationError
from fastsim_plugin_mission.task.unisolver.session import SolverRole, SolverSpec, UniSolverSession


class FakeDeviceConfig:
    def __init__(self, *, device: str) -> None:
        self.device = device


class FakeWorldConfig:
    @classmethod
    def from_dict(cls, data: object) -> object:
        return data


class FakeMotionConfig:
    @classmethod
    def load_from_robot_config(
        cls,
        robot: object,
        world: object,
        **_kwargs: object,
    ) -> object:
        return SimpleNamespace(robot=robot, world=world)


class FakeMotionSolver:
    def __init__(self, config: object) -> None:
        self.config = config

    def warmup(self, **_kwargs: object) -> bool:
        return True


def _robot_config(*, metadata: str = "stable") -> dict[str, object]:
    return {
        "robot_cfg": {
            "metadata": metadata,
            "kinematics": {
                "base_link": "declared_root",
                "cspace": {"joint_names": ["declared_joint"]},
                "lock_joints": {},
            },
        }
    }


def _locked_robot_config() -> dict[str, object]:
    config = _robot_config()
    config["robot_cfg"]["kinematics"]["lock_joints"] = {"locked_joint": 0.25}
    return config


def _attachment_robot_config(*, slots: int) -> dict[str, object]:
    config = _robot_config()
    kinematics = config["robot_cfg"]["kinematics"]
    kinematics["extra_links"] = {
        "attached_object": {
            "parent_link_name": "tool",
            "link_name": "attached_object",
            "fixed_transform": [0, 0, 0, 1, 0, 0, 0],
            "joint_type": "FIXED",
            "joint_name": "attachment_joint",
        }
    }
    kinematics["extra_collision_spheres"] = {"attached_object": slots}
    return config


def _model_bindings(
    *,
    root_link: str = "solver_root",
    joint_names: tuple[str, ...] = ("joint_a", "joint_b"),
    fixed_offset: float = 0.25,
) -> CuroboBindings:
    class FakeRobotConfig:
        @classmethod
        def from_robot_yaml_file(
            cls,
            robot_config: object,
            *,
            device_cfg: object,
            tool_frames: object = None,
        ) -> object:
            return SimpleNamespace(
                device_cfg=device_cfg,
                tool_frames=tool_frames,
                robot_config=robot_config,
            )

    class FakeRobotModel:
        def __init__(self, config: object) -> None:
            locked = config.robot_config["robot_cfg"]["kinematics"].get("lock_joints", {})
            locked_names = tuple(sorted(locked))
            locked_positions = tuple(float(locked[name]) for name in locked_names)
            effective_fixed_offset = fixed_offset + sum(locked_positions)
            limits = SimpleNamespace(
                joint_names=list(joint_names),
                position=[[-1.0, -2.0], [1.0, 2.0]],
                velocity=[[-3.0, -4.0], [3.0, 4.0]],
                acceleration=[[-5.0, -6.0], [5.0, 6.0]],
                jerk=[[-7.0, -8.0], [7.0, 8.0]],
                effort=None,
            )
            cspace = SimpleNamespace(
                joint_names=list(joint_names),
                retract_config=[0.1, 0.2],
                cspace_distance_weight=[1.0, 1.0],
                null_space_weight=[1.0, 1.0],
            )
            self.base_link = root_link
            self.ee_link = "tool"
            self.joint_names = list(joint_names)
            self.link_names = [root_link, "tool"]
            self.retract_config = [0.1, 0.2]
            self.kinematics_config = SimpleNamespace(
                config=config,
                fixed_transforms=[
                    [
                        [1.0, 0.0, 0.0, effective_fixed_offset],
                        [0.0, 1.0, 0.0, 0.0],
                        [0.0, 0.0, 1.0, 0.0],
                        [0.0, 0.0, 0.0, 1.0],
                    ]
                ],
                link_map=[0, 1],
                joint_map=[0, 1],
                joint_map_type=[0, 1],
                joint_offset_map=[0.0, 0.0],
                store_link_map=[0, 1],
                link_chain_map=[[1, 0], [1, 1]],
                link_spheres=[[0.0, 0.0, 0.0, 0.1]],
                link_sphere_idx_map=[0],
                total_spheres=1,
                joint_limits=limits,
                cspace=cspace,
                lock_jointstate=(
                    None
                    if not locked_names
                    else SimpleNamespace(
                        joint_names=list(locked_names),
                        position=list(locked_positions),
                    )
                ),
            )

    return CuroboBindings(
        torch=None,
        world_config_cls=None,
        collision_checker_mesh=None,
        pose_cls=None,
        joint_state_cls=None,
        device_config_cls=FakeDeviceConfig,
        kinematics_config_cls=FakeRobotConfig,
        kinematics_cls=FakeRobotModel,
    )


def _motion_bindings() -> CuroboBindings:
    return CuroboBindings(
        torch=None,
        world_config_cls=FakeWorldConfig,
        collision_checker_mesh="mesh",
        pose_cls=None,
        joint_state_cls=None,
        motion_gen_cls=FakeMotionSolver,
        motion_gen_config_cls=FakeMotionConfig,
    )


def test_plain_curobo_keeps_model_loading_lazy_and_has_no_descriptor_capability() -> None:
    calls = 0

    def model_bindings_loader() -> CuroboBindings:
        nonlocal calls
        calls += 1
        return _model_bindings()

    backend = CuroboBackend(
        CuroboConfig(robot_config=_robot_config()),
        model_bindings_loader=model_bindings_loader,
    )

    assert calls == 0
    assert not isinstance(backend, ArmSolverModelDescriptorProvider)


def test_descriptor_switch_requires_a_strict_bool() -> None:
    with pytest.raises(TypeError, match="publish_model_descriptor must be a bool"):
        CuroboConfig(
            robot_config=_robot_config(),
            publish_model_descriptor=1,  # type: ignore[arg-type]
        )


def test_descriptor_uses_native_root_layout_and_only_root_identity_reference() -> None:
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=_robot_config(),
            device="cpu",
            publish_model_descriptor=True,
        ),
        model_bindings_loader=_model_bindings,
        motion_bindings_loader=_motion_bindings,
    )

    assert isinstance(backend, ArmSolverModelDescriptorProvider)
    descriptor = backend.arm_model_descriptor
    assert descriptor.root_link == "solver_root"
    assert descriptor.joint_names == ("joint_a", "joint_b")
    assert len(descriptor.reference_links) == 1
    assert descriptor.reference_links[0].link_id == "solver_root"
    assert descriptor.reference_links[0].solver_root_to_link_neutral == Transform()
    assert descriptor.model_id.startswith("curobo:solver_root:")
    assert len(descriptor.model_sha256) == 64
    with pytest.raises(AttributeError):
        backend.arm_model_descriptor = descriptor  # type: ignore[misc]

    session = UniSolverSession(
        (
            SolverSpec(
                key="arm",
                backend_id="curobo",
                role=SolverRole.ARM,
                config=backend.config,
            ),
        ),
        {"arm": backend},
    )
    assert session.prepare() == Ok(None)
    assert session.arm_model_descriptor("arm") == Ok(descriptor)


def test_motion_solver_reuses_the_attested_native_robot_config() -> None:
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=_robot_config(),
            device="cpu",
            publish_model_descriptor=True,
        ),
        model_bindings_loader=_model_bindings,
        motion_bindings_loader=_motion_bindings,
    )

    _, solver = backend._ensure_motion(
        None,
        RobotRootState.identity("robot", FrameId.world()),
        CollisionPolicy(),
    )

    assert solver.config.robot is backend._solver_robot_config
    assert solver.config.robot is not backend.robot_config


def test_runtime_locked_joint_values_rebuild_model_epoch_and_preserve_layout() -> None:
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=_locked_robot_config(),
            device="cpu",
            publish_model_descriptor=True,
        ),
        model_bindings_loader=_model_bindings,
        motion_bindings_loader=_motion_bindings,
    )
    original_model = backend._native_robot_model
    original_descriptor = backend.arm_model_descriptor
    original_layout = alignment_source_from_model_descriptor(original_descriptor, ()).joint_layout_sha256
    _, original_motion = backend._ensure_motion(
        None,
        RobotRootState.identity("robot", FrameId.world()),
        CollisionPolicy(),
    )
    retained_fit = object()
    backend._attachment_fit_cache = retained_fit

    assert backend.apply_locked_joint_positions((("locked_joint", -0.4),)) is True

    assert backend.locked_joint_positions == (("locked_joint", -0.4),)
    assert backend._native_robot_model is not original_model
    assert backend._motion is None
    assert backend._attached_sphere_fit is None
    assert backend._attachment_fit_cache is retained_fit
    assert backend.arm_model_descriptor.model_sha256 != original_descriptor.model_sha256
    assert (
        alignment_source_from_model_descriptor(backend.arm_model_descriptor, ()).joint_layout_sha256
        == original_layout
    )
    rebuilt_model = backend._native_robot_model
    rebuilt_descriptor = backend.arm_model_descriptor
    assert backend.apply_locked_joint_positions((("locked_joint", -0.4),)) is False
    assert backend._native_robot_model is rebuilt_model
    assert backend.arm_model_descriptor is rebuilt_descriptor

    _, rebuilt_motion = backend._ensure_motion(
        None,
        RobotRootState.identity("robot", FrameId.world()),
        CollisionPolicy(),
    )
    assert rebuilt_motion is not original_motion
    assert rebuilt_motion.config.robot is backend._solver_robot_config


def test_runtime_locked_joint_values_reject_layout_changes_and_active_mpc() -> None:
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=_locked_robot_config(),
            device="cpu",
            publish_model_descriptor=True,
        ),
        model_bindings_loader=_model_bindings,
    )

    with pytest.raises(ConfigurationError, match="preserve the configured name set"):
        backend.apply_locked_joint_positions(())
    with pytest.raises(ConfigurationError, match="preserve the configured name set"):
        backend.apply_locked_joint_positions(
            (("locked_joint", -0.4), ("unexpected", 0.0)),
        )

    backend._active_mpc_session = object()
    with pytest.raises(RuntimeError, match="MPC session is active"):
        backend.apply_locked_joint_positions((("locked_joint", -0.4),))


@pytest.mark.parametrize("mode", ["success", "layout_changed", "native_failed", "seed_failed", "cleanup_failed"])
def test_v2_locked_joint_update_preserves_allocations_or_fails_closed(mode: str) -> None:
    calls = []
    native_locks = [0.25]

    def parameters(*, changed=False):
        return SimpleNamespace(
            joint_names=["joint_a", "joint_b"], tool_frames=["tool"],
            total_spheres=3 if changed else 2,
            fixed_transforms=SimpleNamespace(shape=(3, 4, 4)),
        )

    class Config:
        @staticmethod
        def from_robot_yaml_file(robot, *, tool_frames, device_cfg):
            assert tool_frames == ["tool"]
            assert robot["robot_cfg"]["kinematics"]["lock_joints"]["locked_joint"] == -0.4
            return SimpleNamespace(kinematics_config=parameters(changed=mode == "layout_changed"))

    def update(candidate):
        calls.append("update")
        native_locks[0] = -0.4
        if mode == "native_failed":
            raise RuntimeError("native copy failed")

    def reset_seed():
        calls.append("reset_seed")
        if mode == "seed_failed":
            raise RuntimeError("seed reset failed")

    def reset_ik():
        calls.append("reset_ik")
        raise RuntimeError("old IK cleanup failed")

    motion = SimpleNamespace(
        kinematics=SimpleNamespace(
            tool_frames=["tool"], config=SimpleNamespace(kinematics_config=parameters()),
            update_kinematics_config=update,
        ),
        reset_seed=reset_seed,
        destroy=lambda: calls.append("destroy"),
    )
    backend = CuroboBackend(
        CuroboConfig(robot_config=_locked_robot_config(), device="cpu", publish_model_descriptor=True),
        model_bindings_loader=_model_bindings,
    )
    workspace = CuroboWorkspace()
    backend.bind_workspace(workspace)
    backend._motion_bindings = replace(
        _motion_bindings(), motion_planner_cls=object, kinematics_config_cls=Config,
        device_config_cls=FakeDeviceConfig,
    )
    backend._motion = motion
    backend._motion_warmup_completed = True
    if mode == "cleanup_failed":
        backend._ik = SimpleNamespace(reset=reset_ik, destroy=lambda: calls.append("destroy_ik"))
    session = UniSolverSession((SolverSpec("arm", "curobo", SolverRole.ARM, backend.config),), {"arm": backend})
    assert session.prepare() == Ok(None)
    original_model = backend._native_robot_model
    try:
        if mode == "success":
            assert backend.apply_locked_joint_positions((("locked_joint", -0.4),))
            assert backend._motion is motion
            assert calls == ["update", "reset_seed"]
            assert not backend.apply_locked_joint_positions((("locked_joint", -0.4),))
            assert calls == ["update", "reset_seed"]
        else:
            error = ConfigurationError if mode == "layout_changed" else RuntimeError
            message = r"native planner layout|native copy failed|seed reset failed|old IK cleanup"
            with pytest.raises(error, match=message):
                backend.apply_locked_joint_positions((("locked_joint", -0.4),))
            if mode == "layout_changed":
                assert backend._native_robot_model is original_model
                assert backend.locked_joint_positions == (("locked_joint", 0.25),)
                assert native_locks == [0.25]
                assert calls == []
                assert backend._motion is motion
                assert not backend.apply_locked_joint_positions((("locked_joint", 0.25),))
            else:
                assert native_locks == [-0.4]
                assert backend._closed
                assert backend._motion is backend._ik is backend._mpc is None
                assert backend._native_robot_model is None
                assert workspace.owner is None
                assert backend.arm_planning_context is None
                assert not backend._motion_warmup_completed
                assert calls.count("destroy") == 1
                if mode == "cleanup_failed":
                    assert calls == ["update", "reset_seed", "reset_ik", "destroy_ik", "destroy"]
                for operation in (
                    lambda: backend.locked_joint_positions,
                    lambda: backend.arm_model_descriptor,
                    lambda: backend.apply_locked_joint_positions((("locked_joint", 0.25),)),
                    backend.prepare,
                    lambda: backend._ensure_motion(
                        None, RobotRootState.identity("robot", FrameId.world()), CollisionPolicy(),
                    ),
                ):
                    with pytest.raises(RuntimeError, match="locked-joint update failed"):
                        operation()
                for result in (session.arm_model_descriptor("arm"), session.arm_locked_joint_positions("arm")):
                    assert isinstance(result, Err)
                    assert "locked-joint update failed" in result.error.message
    finally:
        assert session.close() == Ok(None)


def test_close_drains_all_resources_and_releases_workspace_even_when_cleanup_fails() -> None:
    calls = []
    backend = CuroboBackend(CuroboConfig(robot_config=_locked_robot_config(), device="cpu"))
    workspace = CuroboWorkspace()
    backend.bind_workspace(workspace)

    def fail_mpc_close():
        calls.append("session_close")
        raise RuntimeError("active MPC cleanup failed")

    def fail_motion_reset():
        calls.append("motion_reset")
        raise RuntimeError("motion reset failed")

    backend._active_mpc_session = SimpleNamespace(close=fail_mpc_close)
    backend._mpc = SimpleNamespace(destroy=lambda: calls.append("mpc_destroy"))
    backend._motion = SimpleNamespace(reset=fail_motion_reset, destroy=lambda: calls.append("motion_destroy"))
    backend._ik = SimpleNamespace(destroy=lambda: calls.append("ik_destroy"))
    with pytest.raises(RuntimeError, match="active MPC cleanup failed") as failure:
        backend.close()
    assert any("motion reset failed" in note for note in failure.value.__notes__)
    assert calls == ["session_close", "mpc_destroy", "motion_reset", "motion_destroy", "ik_destroy"]
    assert backend._closed and workspace.owner is None
    assert backend._active_mpc_session is backend._mpc is backend._motion is backend._ik is None
    backend.close()
    assert len(calls) == 5


def test_descriptor_digest_is_deterministic_and_binds_native_model_facts() -> None:
    first = CuroboBackend(
        CuroboConfig(
            robot_config=_robot_config(),
            device="cpu",
            publish_model_descriptor=True,
        ),
        model_bindings_loader=_model_bindings,
    ).arm_model_descriptor
    second = CuroboBackend(
        CuroboConfig(
            robot_config={
                "robot_cfg": {
                    "kinematics": {
                        "lock_joints": {},
                        "cspace": {"joint_names": ["declared_joint"]},
                        "base_link": "declared_root",
                    },
                    "metadata": "stable",
                }
            },
            device="cpu",
            publish_model_descriptor=True,
        ),
        model_bindings_loader=_model_bindings,
    ).arm_model_descriptor
    changed_native = CuroboBackend(
        CuroboConfig(
            robot_config=_robot_config(),
            device="cpu",
            publish_model_descriptor=True,
        ),
        model_bindings_loader=lambda: _model_bindings(fixed_offset=0.5),
    ).arm_model_descriptor
    changed_resolved_config = CuroboBackend(
        CuroboConfig(
            robot_config=_robot_config(metadata="changed"),
            device="cpu",
            publish_model_descriptor=True,
        ),
        model_bindings_loader=_model_bindings,
    ).arm_model_descriptor

    assert first.model_sha256 == second.model_sha256
    assert changed_native.model_sha256 != first.model_sha256
    assert changed_resolved_config.model_sha256 != first.model_sha256


def test_attachment_budget_changes_model_digest_but_not_joint_layout() -> None:
    descriptors = tuple(
        CuroboBackend(
            CuroboConfig(
                robot_config=_attachment_robot_config(slots=8),
                device="cpu",
                publish_model_descriptor=True,
                attached_object_sphere_budget=budget,
            ),
            model_bindings_loader=_model_bindings,
        ).arm_model_descriptor
        for budget in (8, 16)
    )
    sources = tuple(alignment_source_from_model_descriptor(descriptor, ()) for descriptor in descriptors)

    assert descriptors[0].model_sha256 != descriptors[1].model_sha256
    assert sources[0].joint_layout_sha256 == sources[1].joint_layout_sha256
    assert descriptors[0].joint_names == descriptors[1].joint_names


def test_incomplete_native_model_does_not_publish_a_malformed_descriptor() -> None:
    backend = CuroboBackend(
        CuroboConfig(
            robot_config=_robot_config(),
            device="cpu",
            publish_model_descriptor=True,
        ),
        model_bindings_loader=lambda: _model_bindings(root_link=""),
    )

    assert not isinstance(backend, ArmSolverModelDescriptorProvider)
