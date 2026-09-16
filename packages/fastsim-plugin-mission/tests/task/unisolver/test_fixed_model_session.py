"""Factory scope and concurrent numeric updates on the unified solver boundary."""

from dataclasses import replace
from threading import Thread

from tests.task.unisolver.test_session import BlockingArmBackend, _arm_context

from fastsim_plugin_mission.task.unisolver import (
    BackendRegistry,
    Capability,
    Err,
    FrameId,
    JointPlanRequest,
    JointState,
    MotionConfiguration,
    Ok,
    SolverRole,
    SolverSessionErrorCode,
    SolverSpec,
    UniSolverSession,
)


class ModelBackend(BlockingArmBackend):
    def __init__(self, config):
        super().__init__()
        self.config = config
        self.joint_names = ("joint",)
        self.motion = None
        self.close_count = 0
        self.descriptor = replace(self.descriptor, capabilities=self.descriptor.capabilities | {
            Capability.MOTION_CONFIGURATION,
        })

    def configure_motion(self, motion):
        motion.validate_joints(self.joint_names)
        self.motion = motion
        self.arm_planning_context = None

    def activate_profile(self, config):
        raise AssertionError("a fixed model must not activate structural profiles")

    def close(self):
        self.close_count += 1
        super().close()


def test_model_scope_shared_aliases_and_busy_updates():
    created = []
    registry = BackendRegistry()
    registry._entry_points_loaded = True

    def forbidden(config):
        raise AssertionError("the profile factory must not construct fixed models")

    assert registry.register("fake_arm", forbidden, model_factory=lambda config: created.append(ModelBackend(config))
                             or created[-1]) == Ok(None)
    specs = tuple(SolverSpec(key, "fake_arm", SolverRole.ARM, "robot-model", "robot") for key in ("arm", "alias"))
    result = UniSolverSession.create(specs, backend_registry=registry, fixed_models=True)
    assert isinstance(result, Ok)
    session, backend = result.value, created[0]
    assert len(created) == 1
    assert session.configure_motion("arm", MotionConfiguration()).error.code is SolverSessionErrorCode.NOT_PREPARED
    assert session.prepare() == Ok(None)
    motion = MotionConfiguration(held_positions={"joint": 0.0})
    assert session.configure_motion("alias", motion) == Ok(None)
    assert session.arm_joint_names("alias") == Ok(("joint",))
    assert session.arm_joint_names("arm") == Ok(("joint",))
    assert backend.motion is motion
    assert isinstance(session.configure_motion("arm", MotionConfiguration(held_positions={"unknown": 0})), Err)
    assert backend.motion is motion
    assert session.apply_arm_context("arm", _arm_context()) == Ok(None)
    state = JointState("robot", FrameId.world(), ("joint",), (0.0,))
    outcomes = []
    thread = Thread(target=lambda: outcomes.append(session.plan_to_joints("arm", JointPlanRequest(state, state))))
    thread.start()
    try:
        assert backend.plan_started.wait(2)
        denied = session.configure_motion("alias", MotionConfiguration())
        assert isinstance(denied, Err) and "while it is planning" in denied.error.message
        assert backend.motion is motion
    finally:
        backend.release_plan.set()
        thread.join(2)
        assert not thread.is_alive()
    assert isinstance(outcomes[0], Ok)
    assert session.configure_motion("arm", MotionConfiguration()) == Ok(None)
    stale = session.plan_to_joints("arm", JointPlanRequest(state, state))
    assert isinstance(stale, Err) and stale.error.code is SolverSessionErrorCode.CONTEXT_REQUIRED
    assert session.close() == Ok(None)
    assert backend.close_count == 1


def test_model_factory_rejects_conflicting_robot_definitions_before_allocation():
    created = []
    registry = BackendRegistry()
    registry._entry_points_loaded = True
    registry.register("fake_arm", lambda config: None, model_factory=lambda config: created.append(config))
    specs = tuple(SolverSpec(key, "fake_arm", SolverRole.ARM, key, "robot") for key in ("a", "b"))
    result = UniSolverSession.create(specs, backend_registry=registry, fixed_models=True)
    assert isinstance(result, Err) and "one fixed model configuration" in result.error.message
    assert not created
    registry.register("no_model", lambda config: None)
    denied = UniSolverSession.create((SolverSpec("x", "no_model", SolverRole.ARM, None),),
                                      backend_registry=registry, fixed_models=True)
    assert isinstance(denied, Err) and "no fixed-model factory" in denied.error.message
