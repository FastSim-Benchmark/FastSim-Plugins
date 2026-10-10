from __future__ import annotations

from threading import Event, Thread

import pytest

from fastsim_plugin_mission.task.unisolver import (
    ArmSolverModelDescriptor,
    ArmSolverReferenceLink,
    SolverRole,
    SolverSessionErrorCode,
    SolverSessionState,
    SolverSpec,
    Transform,
    UniSolverSession,
)
from fastsim_plugin_mission.task.unisolver.arm import (
    ArmPlanningContext,
    FkRequest,
    JointPlanRequest,
    JointTrajectory,
    MotionPlanResult,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentIdentity,
    CollisionSphereTemplate,
    CuroboAlignmentFacts,
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldCollisionSphere,
    WorldPose,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    RobotAlignmentSource,
)
from fastsim_plugin_mission.task.unisolver.core import (
    BackendRegistry,
    Capability,
    CollisionWorld,
    Err,
    FrameId,
    JointState,
    Ok,
    Pose,
    RobotAttachmentState,
    RobotRootState,
    SolverDescriptor,
)
from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    NavigationCostmap,
    NavigationDirection,
    NavigationError,
    NavigationErrorCode,
    NavigationPath,
    NavigationPathValidationRequest,
    NavigationPathValidationResult,
    NavigationPlanningContext,
    NavigationPlanRequest,
    NavigationPose2D,
)


class FakeArmBackend:
    descriptor = SolverDescriptor(
        "fake_arm",
        "1",
        frozenset({Capability.ARM_MOTION_PLANNING}),
    )

    def __init__(self) -> None:
        self.arm_planning_context: ArmPlanningContext | None = None
        self.closed = False

    def supports(self, capability: Capability) -> bool:
        return capability in self.descriptor.capabilities

    def apply_arm_planning_context(self, context: ArmPlanningContext):
        self.arm_planning_context = context
        return Ok(None)

    def plan_to_pose(self, request: PosePlanRequest) -> MotionPlanResult:
        return MotionPlanResult(PlanStatus.INFEASIBLE)

    def plan_to_joints(self, request: JointPlanRequest) -> MotionPlanResult:
        return MotionPlanResult(PlanStatus.INFEASIBLE)

    def close(self) -> None:
        self.closed = True


class BlockingArmBackend(FakeArmBackend):
    def __init__(self) -> None:
        super().__init__()
        self.plan_started = Event()
        self.release_plan = Event()
        self.plan_calls: list[str] = []

    def _plan(self, operation: str, state: JointState) -> MotionPlanResult:
        self.plan_calls.append(operation)
        self.plan_started.set()
        if not self.release_plan.wait(timeout=5.0):
            return MotionPlanResult(PlanStatus.TIMEOUT)
        return MotionPlanResult(
            PlanStatus.SUCCESS,
            JointTrajectory(
                state.frame_id,
                state.joint_names,
                (state.position,),
                dt=0.1,
            ),
        )

    def plan_to_pose(self, request: PosePlanRequest) -> MotionPlanResult:
        return self._plan("plan_to_pose", request.start_state)

    def plan_to_joints(self, request: JointPlanRequest) -> MotionPlanResult:
        return self._plan("plan_to_joints", request.start_state)


class FakeNavigationBackend:
    descriptor = SolverDescriptor(
        "fake_navigation",
        "1",
        frozenset({Capability.NAVIGATION_PATH_PLANNING}),
    )

    def __init__(self) -> None:
        self.built = False
        self.costmap: NavigationCostmap | None = None
        self.closed = False

    def supports(self, capability: Capability) -> bool:
        return capability in self.descriptor.capabilities

    def build(self):
        self.built = True
        return Ok(None)

    def update_costmap(self, costmap: NavigationCostmap):
        self.costmap = costmap
        return Ok(None)

    def plan_path(self, request: NavigationPlanRequest):
        if self.costmap is None:
            return Err(
                NavigationError(
                    NavigationErrorCode.NOT_BUILT,
                    "costmap missing",
                )
            )
        return Ok(
            NavigationPath(
                poses=(request.start, request.goal),
                directions=(NavigationDirection.FORWARD,),
                map_revision=self.costmap.revision,
                robot_revision=request.robot_revision,
                goal_revision=request.goal_revision,
            )
        )

    def cancel(self):
        return Ok(None)

    def close(self):
        self.closed = True
        return Ok(None)


class FakeValidatingNavigationBackend(FakeNavigationBackend):
    descriptor = SolverDescriptor(
        "fake_navigation",
        "1",
        frozenset(
            {
                Capability.NAVIGATION_PATH_PLANNING,
                Capability.NAVIGATION_PATH_VALIDATION,
            }
        ),
    )

    def __init__(self) -> None:
        super().__init__()
        self.validation_requests: list[NavigationPathValidationRequest] = []

    def validate_path(self, request: NavigationPathValidationRequest):
        self.validation_requests.append(request)
        return Ok(
            NavigationPathValidationResult(
                collision=True,
                outside_map=False,
                max_cost=254,
                map_revision=request.costmap.revision,
            )
        )


class BlockingNavigationBackend(FakeNavigationBackend):
    def __init__(self) -> None:
        super().__init__()
        self.plan_started = Event()
        self.release_plan = Event()
        self.cancel_calls = 0
        self.costmap_revisions: list[int] = []

    def update_costmap(self, costmap: NavigationCostmap):
        self.costmap_revisions.append(costmap.revision)
        return super().update_costmap(costmap)

    def plan_path(self, request: NavigationPlanRequest):
        self.plan_started.set()
        if not self.release_plan.wait(timeout=5.0):
            return Err(
                NavigationError(
                    NavigationErrorCode.TIMEOUT,
                    "test backend was not released",
                )
            )
        return super().plan_path(request)

    def cancel(self):
        self.cancel_calls += 1
        self.release_plan.set()
        return Ok(None)


def _registry(arm: FakeArmBackend, navigation: FakeNavigationBackend) -> BackendRegistry:
    backend_registry = BackendRegistry()
    backend_registry._entry_points_loaded = True
    assert backend_registry.register("fake_arm", lambda _config: arm) == Ok(None)
    assert (
        backend_registry.register("fake_navigation", lambda _config: navigation)
        == Ok(None)
    )
    return backend_registry


def _arm_context(revision: int = 1) -> ArmPlanningContext:
    frame = FrameId("planning:test:robot:1")
    return ArmPlanningContext(
        revision=revision,
        collision_world=CollisionWorld.empty(frame, revision=revision),
        robot_root=RobotRootState.identity("robot", frame, revision=revision),
        attachments=RobotAttachmentState.empty("robot", revision=revision),
    )


def _joint_state(revision: int = 1) -> JointState:
    return JointState(
        robot_id="robot",
        frame_id=FrameId("planning:test:robot:1"),
        joint_names=("j1",),
        position=(0.0,),
        revision=revision,
    )


def _validation_request(revision: int = 9) -> NavigationPathValidationRequest:
    frame = FrameId("planning:test:robot:validation")
    return NavigationPathValidationRequest(
        costmap=NavigationCostmap(
            frame_id=frame,
            cells=((0, 0), (0, 0)),
            resolution=0.1,
            revision=revision,
        ),
        poses=(
            NavigationPose2D(frame, 0.25, 0.25, 0.0),
            NavigationPose2D(frame, 0.75, 0.75, 0.0),
        ),
        footprint=CircleFootprint(0.1),
    )


def _prepared_navigation_session(
    navigation: FakeNavigationBackend,
) -> tuple[UniSolverSession, NavigationPlanRequest]:
    created = UniSolverSession.create(
        (
            SolverSpec(
                "navigation",
                "fake_navigation",
                SolverRole.NAVIGATION,
                None,
            ),
        ),
        backend_registry=_registry(FakeArmBackend(), navigation),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)
    frame = FrameId("planning:test:robot:1")
    costmap = NavigationCostmap(
        frame_id=frame,
        cells=((0, 0), (0, 0)),
        resolution=0.1,
        revision=4,
    )
    assert session.apply_navigation_context(
        "navigation",
        NavigationPlanningContext(1, costmap),
    ) == Ok(None)
    request = NavigationPlanRequest(
        start=NavigationPose2D(frame, 0.0, 0.0, 0.0),
        goal=NavigationPose2D(frame, 1.0, 0.0, 0.0),
        footprint=CircleFootprint(0.1),
        robot_revision=2,
        goal_revision=3,
    )
    return session, request


def _prepared_arm_session(
    arm: FakeArmBackend,
) -> tuple[UniSolverSession, JointState]:
    created = UniSolverSession.create(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        backend_registry=_registry(arm, FakeNavigationBackend()),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)
    assert session.apply_arm_context("arm", _arm_context()) == Ok(None)
    return session, _joint_state()


def test_task_owned_session_requires_context_and_closes_owned_arm_backend() -> None:
    arm = FakeArmBackend()
    navigation = FakeNavigationBackend()
    created = UniSolverSession.create(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        backend_registry=_registry(arm, navigation),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)

    state = _joint_state()
    request = JointPlanRequest(start_state=state, goal_state=state)
    missing = session.plan_to_joints("arm", request)
    assert isinstance(missing, Err)
    assert missing.error.code is SolverSessionErrorCode.CONTEXT_REQUIRED

    assert session.apply_arm_context("arm", _arm_context()) == Ok(None)
    planned = session.plan_to_joints("arm", request)
    assert isinstance(planned, Ok)
    assert planned.value.status is PlanStatus.INFEASIBLE

    assert session.close() == Ok(None)
    assert session.close() == Ok(None)
    assert arm.closed
    assert session.state is SolverSessionState.CLOSED


def test_session_reads_and_validates_the_loaded_arm_model_descriptor() -> None:
    class DescribedArmBackend(FakeArmBackend):
        arm_model_descriptor = ArmSolverModelDescriptor(
            model_id="fake-arm-model",
            model_sha256="a" * 64,
            root_link="solver_root",
            joint_names=("j1",),
            reference_links=(
                ArmSolverReferenceLink(
                    "base_link",
                    Transform(),
                ),
            ),
        )

    arm = DescribedArmBackend()
    navigation = FakeNavigationBackend()
    created = UniSolverSession.create(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        backend_registry=_registry(arm, navigation),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)

    descriptor = session.arm_model_descriptor("arm")

    assert isinstance(descriptor, Ok)
    assert descriptor.value is arm.arm_model_descriptor


def test_session_rejects_missing_and_malformed_arm_model_descriptors() -> None:
    arm = FakeArmBackend()
    navigation = FakeNavigationBackend()
    created = UniSolverSession.create(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        backend_registry=_registry(arm, navigation),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)

    missing = session.arm_model_descriptor("arm")

    assert isinstance(missing, Err)
    assert (
        missing.error.code
        is SolverSessionErrorCode.ARM_MODEL_DESCRIPTOR_REQUIRED
    )

    class MalformedArmBackend(FakeArmBackend):
        arm_model_descriptor = ArmSolverModelDescriptor(
            model_id="fake-arm-model",
            model_sha256="not-a-digest",
            root_link="solver_root",
            joint_names=("j1",),
            reference_links=(
                ArmSolverReferenceLink("base_link", Transform()),
            ),
        )

    malformed_arm = MalformedArmBackend()
    malformed_created = UniSolverSession.create(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        backend_registry=_registry(malformed_arm, FakeNavigationBackend()),
    )
    assert isinstance(malformed_created, Ok)
    malformed_session = malformed_created.value
    assert malformed_session.prepare() == Ok(None)

    malformed = malformed_session.arm_model_descriptor("arm")

    assert isinstance(malformed, Err)
    assert (
        malformed.error.code
        is SolverSessionErrorCode.ARM_MODEL_DESCRIPTOR_INVALID
    )


def test_session_exposes_backend_authored_effective_locked_joint_state() -> None:
    class LockedArmBackend(FakeArmBackend):
        locked_joint_positions = (("base_x", 0.0), ("gripper", -0.7))

    session = UniSolverSession(
        (
            SolverSpec("arm", "fake_arm", SolverRole.ARM, None),
            SolverSpec("navigation", "fake_navigation", SolverRole.NAVIGATION, None),
        ),
        {"arm": LockedArmBackend(), "navigation": FakeNavigationBackend()},
    )
    assert session.prepare() == Ok(None)

    assert session.arm_locked_joint_positions("arm") == Ok(
        (("base_x", 0.0), ("gripper", -0.7))
    )
    wrong_role = session.arm_locked_joint_positions("navigation")
    assert isinstance(wrong_role, Err)
    assert wrong_role.error.code is SolverSessionErrorCode.WRONG_ROLE

    missing = UniSolverSession(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        {"arm": FakeArmBackend()},
    )
    assert missing.prepare() == Ok(None)
    missing_result = missing.arm_locked_joint_positions("arm")
    assert isinstance(missing_result, Err)
    assert (
        missing_result.error.code
        is SolverSessionErrorCode.ARM_LOCKED_JOINT_STATE_REQUIRED
    )

    class MalformedLockedArmBackend(FakeArmBackend):
        locked_joint_positions = (("gripper", -0.7), ("base_x", 0.0))

    malformed = UniSolverSession(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        {"arm": MalformedLockedArmBackend()},
    )
    assert malformed.prepare() == Ok(None)
    malformed_result = malformed.arm_locked_joint_positions("arm")
    assert isinstance(malformed_result, Err)
    assert (
        malformed_result.error.code
        is SolverSessionErrorCode.ARM_LOCKED_JOINT_STATE_INVALID
    )


def test_session_applies_canonical_runtime_locked_joint_state() -> None:
    class MutableLockedArmBackend(FakeArmBackend):
        locked_joint_positions = (("base_x", 0.0), ("gripper", -0.7))

        def __init__(self) -> None:
            super().__init__()
            self.applied: list[tuple[tuple[str, float], ...]] = []

        def apply_locked_joint_positions(
            self,
            positions: tuple[tuple[str, float], ...],
        ) -> bool:
            self.applied.append(positions)
            changed = positions != self.locked_joint_positions
            self.locked_joint_positions = positions
            return changed

    arm = MutableLockedArmBackend()
    session = UniSolverSession(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        {"arm": arm},
    )
    assert session.prepare() == Ok(None)
    assert session.apply_arm_context("arm", _arm_context()) == Ok(None)

    updated = (("base_x", 0.0), ("gripper", -0.25))
    assert session.apply_arm_locked_joint_positions("arm", updated) == Ok(True)
    assert arm.applied == [updated]
    assert session.arm_locked_joint_positions("arm") == Ok(updated)

    missing_context = session.plan_to_joints(
        "arm",
        JointPlanRequest(_joint_state(), _joint_state()),
    )
    assert isinstance(missing_context, Err)
    assert missing_context.error.code is SolverSessionErrorCode.CONTEXT_REQUIRED

    assert session.apply_arm_context("arm", _arm_context()) == Ok(None)
    assert session.apply_arm_locked_joint_positions("arm", updated) == Ok(False)
    planned = session.plan_to_joints(
        "arm",
        JointPlanRequest(_joint_state(), _joint_state()),
    )
    assert isinstance(planned, Ok)


def test_session_rejects_missing_or_invalid_runtime_locked_joint_updates() -> None:
    session = UniSolverSession(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        {"arm": FakeArmBackend()},
    )
    assert session.prepare() == Ok(None)

    missing = session.apply_arm_locked_joint_positions("arm", ())
    assert isinstance(missing, Err)
    assert missing.error.code is SolverSessionErrorCode.ARM_LOCKED_JOINT_UPDATE_REQUIRED

    class MutableLockedArmBackend(FakeArmBackend):
        def apply_locked_joint_positions(self, positions):
            return False

    mutable = MutableLockedArmBackend()
    mutable_session = UniSolverSession(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        {"arm": mutable},
    )
    assert mutable_session.prepare() == Ok(None)
    malformed_values = (
        (("gripper", -0.7), ("base_x", 0.0)),
        (("base_x", 0.0), ("base_x", 0.1)),
        (("", 0.0),),
        ((" base_x", 0.0),),
        (("base_x ", 0.0),),
        (("base_x", float("nan")),),
        (("base_x", 0),),
        (("base_x", 0.0), ["gripper", -0.7]),
    )
    for malformed in malformed_values:
        result = mutable_session.apply_arm_locked_joint_positions("arm", malformed)  # type: ignore[arg-type]
        assert isinstance(result, Err)
        assert result.error.code is SolverSessionErrorCode.ARM_LOCKED_JOINT_STATE_INVALID


def test_runtime_locked_joint_update_fails_closed_on_backend_failure() -> None:
    class ExplodingLockedArmBackend(FakeArmBackend):
        def apply_locked_joint_positions(self, positions):
            raise RuntimeError("runtime lock rebuild failed")

    session = UniSolverSession(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        {"arm": ExplodingLockedArmBackend()},
    )
    assert session.prepare() == Ok(None)
    assert session.apply_arm_context("arm", _arm_context()) == Ok(None)

    failed = session.apply_arm_locked_joint_positions("arm", (("gripper", -0.2),))

    assert isinstance(failed, Err)
    assert failed.error.code is SolverSessionErrorCode.ARM_LOCKED_JOINT_UPDATE_FAILED
    assert "runtime lock rebuild failed" in failed.error.message
    missing_context = session.plan_to_joints(
        "arm",
        JointPlanRequest(_joint_state(), _joint_state()),
    )
    assert isinstance(missing_context, Err)
    assert missing_context.error.code is SolverSessionErrorCode.CONTEXT_REQUIRED

    class InvalidResultLockedArmBackend(FakeArmBackend):
        def apply_locked_joint_positions(self, positions):
            return None

    invalid_session = UniSolverSession(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        {"arm": InvalidResultLockedArmBackend()},
    )
    assert invalid_session.prepare() == Ok(None)
    assert invalid_session.apply_arm_context("arm", _arm_context()) == Ok(None)

    invalid = invalid_session.apply_arm_locked_joint_positions(
        "arm",
        (("gripper", -0.2),),
    )
    assert isinstance(invalid, Err)
    assert invalid.error.code is SolverSessionErrorCode.ARM_LOCKED_JOINT_UPDATE_FAILED
    assert "outside the backend contract" in invalid.error.message
    missing_after_invalid = invalid_session.plan_to_joints(
        "arm",
        JointPlanRequest(_joint_state(), _joint_state()),
    )
    assert isinstance(missing_after_invalid, Err)
    assert missing_after_invalid.error.code is SolverSessionErrorCode.CONTEXT_REQUIRED


def test_runtime_locked_joint_update_rejects_an_active_arm_plan() -> None:
    class MutableBlockingArmBackend(BlockingArmBackend):
        def __init__(self) -> None:
            super().__init__()
            self.lock_updates: list[tuple[tuple[str, float], ...]] = []

        def apply_locked_joint_positions(self, positions):
            self.lock_updates.append(positions)
            return True

    arm = MutableBlockingArmBackend()
    session, state = _prepared_arm_session(arm)
    request = JointPlanRequest(state, state)
    planned: list[object] = []
    planner = Thread(
        target=lambda: planned.append(session.plan_to_joints("arm", request)),
        daemon=True,
    )
    planner.start()
    assert arm.plan_started.wait(timeout=2.0)

    try:
        rejected = session.apply_arm_locked_joint_positions(
            "arm",
            (("gripper", -0.2),),
        )
        assert isinstance(rejected, Err)
        assert rejected.error.code is SolverSessionErrorCode.ARM_LOCKED_JOINT_UPDATE_FAILED
        assert rejected.error.backend_code == "busy"
        assert arm.lock_updates == []
    finally:
        arm.release_plan.set()
        planner.join(timeout=2.0)

    assert not planner.is_alive()
    assert len(planned) == 1
    assert isinstance(planned[0], Ok)


def test_session_exposes_typed_alignment_facade_and_rejects_missing_seams() -> None:
    identity = AlignmentIdentity("planning:test:robot:1", "a" * 64, "b" * 64)
    template = CollisionSphereTemplate(
        "link/sphere_0",
        "link",
        (0.0, 0.0, 0.0),
        0.1,
    )
    source = RobotAlignmentSource(
        identity.model_sha256,
        identity.joint_layout_sha256,
        "link",
        ("j1",),
        (template,),
    )
    simulation = SimulationAlignmentFacts(
        identity,
        "c" * 64,
        WorldPose((0.0, 0.0, 0.0)),
        (LinkPoseFact("link", WorldPose((0.0, 0.0, 0.0))),),
        (template,),
        (),
        (),
    )
    facts = CuroboAlignmentFacts(
        identity,
        simulation.joint_state_sha256,
        simulation.solver_root_world_pose,
        simulation.link_world_poses,
        (
            WorldCollisionSphere(
                template.sphere_id,
                template.link_id,
                template.center_link_m,
                template.radius_m,
            ),
        ),
        (),
        (),
        (),
    )

    class AlignmentArmBackend(FakeArmBackend):
        robot_alignment_source = source

        def capture_alignment_facts(self, request, captured_simulation):
            assert isinstance(request, FkRequest)
            assert captured_simulation is simulation
            return facts

    arm = AlignmentArmBackend()
    navigation = FakeNavigationBackend()
    created = UniSolverSession.create(
        (
            SolverSpec("arm", "fake_arm", SolverRole.ARM, None),
            SolverSpec(
                "navigation",
                "fake_navigation",
                SolverRole.NAVIGATION,
                None,
            ),
        ),
        backend_registry=_registry(arm, navigation),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)

    assert session.arm_alignment_source("arm") == Ok(source)
    wrong_role = session.arm_alignment_source("navigation")
    assert isinstance(wrong_role, Err)
    assert wrong_role.error.code is SolverSessionErrorCode.WRONG_ROLE

    request = FkRequest(_joint_state())
    missing_context = session.capture_arm_alignment_facts(
        "arm",
        request,
        simulation,
    )
    assert isinstance(missing_context, Err)
    assert missing_context.error.code is SolverSessionErrorCode.CONTEXT_REQUIRED
    assert session.apply_arm_context("arm", _arm_context()) == Ok(None)
    assert session.capture_arm_alignment_facts(
        "arm",
        request,
        simulation,
    ) == Ok(facts)
    object.__setattr__(facts, "source", "materializer-input")
    invalid_facts = session.capture_arm_alignment_facts(
        "arm",
        request,
        simulation,
    )
    assert isinstance(invalid_facts, Err)
    assert invalid_facts.error.code is SolverSessionErrorCode.ARM_ALIGNMENT_FACTS_INVALID

    missing_provider_session = UniSolverSession(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        {"arm": FakeArmBackend()},
    )
    assert missing_provider_session.prepare() == Ok(None)
    missing_provider = missing_provider_session.arm_alignment_source("arm")
    assert isinstance(missing_provider, Err)
    assert (
        missing_provider.error.code
        is SolverSessionErrorCode.ARM_ALIGNMENT_PROVIDER_REQUIRED
    )


def test_task_owned_session_builds_navigation_and_preserves_path_semantics() -> None:
    arm = FakeArmBackend()
    navigation = FakeNavigationBackend()
    created = UniSolverSession.create(
        (
            SolverSpec(
                "navigation",
                "fake_navigation",
                SolverRole.NAVIGATION,
                None,
            ),
        ),
        backend_registry=_registry(arm, navigation),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)
    assert navigation.built

    frame = FrameId("planning:test:robot:1")
    costmap = NavigationCostmap(
        frame_id=frame,
        cells=((0, 0), (0, 0)),
        resolution=0.1,
        revision=4,
    )
    assert session.apply_navigation_context(
        "navigation",
        NavigationPlanningContext(1, costmap),
    ) == Ok(None)
    request = NavigationPlanRequest(
        start=NavigationPose2D(frame, 0.0, 0.0, 0.0),
        goal=NavigationPose2D(frame, 1.0, 0.0, 0.0),
        footprint=CircleFootprint(0.1),
        robot_revision=2,
        goal_revision=3,
    )
    planned = session.plan_navigation("navigation", request)
    assert isinstance(planned, Ok)
    assert planned.value.directions == (NavigationDirection.FORWARD,)
    assert planned.value.map_revision == 4


def test_session_validates_path_without_applying_or_mutating_planning_context() -> None:
    navigation = FakeValidatingNavigationBackend()
    created = UniSolverSession.create(
        (
            SolverSpec(
                "navigation",
                "fake_navigation",
                SolverRole.NAVIGATION,
                None,
            ),
        ),
        backend_registry=_registry(FakeArmBackend(), navigation),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)
    request = _validation_request(revision=12)

    validated = session.validate_navigation_path("navigation", request)

    assert validated == Ok(
        NavigationPathValidationResult(
            collision=True,
            outside_map=False,
            max_cost=254,
            map_revision=12,
        )
    )
    assert navigation.validation_requests == [request]
    assert navigation.costmap is None
    assert session._navigation_contexts == {}
    assert session.close() == Ok(None)


def test_session_rejects_path_validation_without_explicit_capability() -> None:
    navigation = FakeNavigationBackend()
    created = UniSolverSession.create(
        (
            SolverSpec(
                "navigation",
                "fake_navigation",
                SolverRole.NAVIGATION,
                None,
            ),
        ),
        backend_registry=_registry(FakeArmBackend(), navigation),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)

    validated = session.validate_navigation_path(
        "navigation",
        _validation_request(),
    )

    assert isinstance(validated, Err)
    assert validated.error.code is SolverSessionErrorCode.UNSUPPORTED_CAPABILITY
    assert session.close() == Ok(None)


def test_session_rejects_role_backend_contract_mismatch() -> None:
    arm = FakeArmBackend()
    navigation = FakeNavigationBackend()
    created = UniSolverSession.create(
        (SolverSpec("wrong", "fake_arm", SolverRole.NAVIGATION, None),),
        backend_registry=_registry(arm, navigation),
    )
    assert isinstance(created, Err)
    assert created.error.code is SolverSessionErrorCode.INVALID_BACKEND
    assert arm.closed


def test_session_maps_backend_context_exception_and_still_closes() -> None:
    class ExplodingArmBackend(FakeArmBackend):
        def apply_arm_planning_context(self, context: ArmPlanningContext):
            raise RuntimeError("context bridge failed")

    arm = ExplodingArmBackend()
    navigation = FakeNavigationBackend()
    created = UniSolverSession.create(
        (SolverSpec("arm", "fake_arm", SolverRole.ARM, None),),
        backend_registry=_registry(arm, navigation),
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)

    applied = session.apply_arm_context("arm", _arm_context())

    assert isinstance(applied, Err)
    assert applied.error.code is SolverSessionErrorCode.CONTEXT_UPDATE_FAILED
    assert "context bridge failed" in applied.error.message
    assert session.close() == Ok(None)
    assert arm.closed


def test_session_maps_navigation_build_exception() -> None:
    class ExplodingNavigationBackend(FakeNavigationBackend):
        def build(self):
            raise RuntimeError("native build failed")

    arm = FakeArmBackend()
    navigation = ExplodingNavigationBackend()
    created = UniSolverSession.create(
        (
            SolverSpec(
                "navigation",
                "fake_navigation",
                SolverRole.NAVIGATION,
                None,
            ),
        ),
        backend_registry=_registry(arm, navigation),
    )
    assert isinstance(created, Ok)
    session = created.value

    prepared = session.prepare()

    assert isinstance(prepared, Err)
    assert prepared.error.code is SolverSessionErrorCode.BACKEND_PREPARE_FAILED
    assert "native build failed" in prepared.error.message
    assert session.close() == Ok(None)
    assert navigation.closed


def test_session_closes_owned_backends_in_reverse_order_once() -> None:
    events: list[str] = []

    class OrderedArmBackend(FakeArmBackend):
        def __init__(self, name: str) -> None:
            super().__init__()
            self.name = name

        def close(self) -> None:
            events.append(self.name)
            super().close()

    first = OrderedArmBackend("first")
    second = OrderedArmBackend("second")
    backend_registry = BackendRegistry()
    backend_registry._entry_points_loaded = True
    assert backend_registry.register("first", lambda _config: first) == Ok(None)
    assert backend_registry.register("second", lambda _config: second) == Ok(None)
    created = UniSolverSession.create(
        (
            SolverSpec("first", "first", SolverRole.ARM, None),
            SolverSpec("second", "second", SolverRole.ARM, None),
        ),
        backend_registry=backend_registry,
    )
    assert isinstance(created, Ok)
    session = created.value
    assert session.prepare() == Ok(None)

    assert session.close() == Ok(None)
    assert session.close() == Ok(None)

    assert events == ["second", "first"]


def test_cancel_active_discards_a_joint_plan_without_claiming_native_interrupt() -> None:
    arm = BlockingArmBackend()
    session, state = _prepared_arm_session(arm)
    request = JointPlanRequest(state, state)
    planned: list[object] = []
    planner = Thread(
        target=lambda: planned.append(session.plan_to_joints("arm", request)),
        daemon=True,
    )
    planner.start()
    assert arm.plan_started.wait(timeout=2.0)

    try:
        cancelled = session.cancel_active()

        assert isinstance(cancelled, Err)
        assert cancelled.error.code is SolverSessionErrorCode.UNSUPPORTED_CAPABILITY
        assert cancelled.error.backend_code == "arm_cancellation_unavailable"
        assert "no public cancellation API" in cancelled.error.message
        assert not arm.release_plan.is_set()
    finally:
        arm.release_plan.set()
        planner.join(timeout=2.0)

    assert not planner.is_alive()
    assert arm.plan_calls == ["plan_to_joints"]
    assert len(planned) == 1
    assert isinstance(planned[0], Err)
    assert planned[0].error.backend_code == "cancelled_after_drain"
    assert session.cancel_active() == Ok(None)
    assert session.close() == Ok(None)
    assert arm.closed


def test_repeated_pose_cancel_requires_drain_before_backend_close() -> None:
    arm = BlockingArmBackend()
    session, state = _prepared_arm_session(arm)
    request = PosePlanRequest(
        state,
        (Pose(state.frame_id, (0.1, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
    )
    planned: list[object] = []
    planner = Thread(
        target=lambda: planned.append(session.plan_to_pose("arm", request)),
        daemon=True,
    )
    planner.start()
    assert arm.plan_started.wait(timeout=2.0)

    try:
        first = session.cancel_active()
        repeated = session.cancel_active()
        close_while_active = session.close()

        assert isinstance(first, Err)
        assert repeated == first
        assert isinstance(close_while_active, Err)
        assert close_while_active.error.code is SolverSessionErrorCode.BACKEND_CLOSE_FAILED
        assert close_while_active.error.backend_code == "arm_cancellation_unavailable"
        assert "must drain" in close_while_active.error.message
        assert session.state is SolverSessionState.PREPARED
        assert not arm.closed
        assert not arm.release_plan.is_set()
    finally:
        arm.release_plan.set()
        planner.join(timeout=2.0)

    assert not planner.is_alive()
    assert arm.plan_calls == ["plan_to_pose"]
    assert len(planned) == 1
    assert isinstance(planned[0], Err)
    assert planned[0].error.backend_code == "cancelled_after_drain"
    assert session.close() == Ok(None)
    assert arm.closed
    assert session.state is SolverSessionState.CLOSED


def test_cancel_active_reaches_a_concurrent_navigation_plan() -> None:
    navigation = BlockingNavigationBackend()
    session, request = _prepared_navigation_session(navigation)
    planned: list[object] = []
    planner = Thread(
        target=lambda: planned.append(
            session.plan_navigation("navigation", request)
        ),
        daemon=True,
    )
    planner.start()
    assert navigation.plan_started.wait(timeout=2.0)

    cancelled: list[object] = []
    cancellation_done = Event()

    def cancel() -> None:
        try:
            cancelled.append(session.cancel_active())
        finally:
            cancellation_done.set()

    canceller = Thread(target=cancel, daemon=True)
    canceller.start()
    completed_while_plan_was_blocked = cancellation_done.wait(timeout=2.0)
    if not completed_while_plan_was_blocked:
        navigation.release_plan.set()
    canceller.join(timeout=2.0)
    planner.join(timeout=2.0)

    assert completed_while_plan_was_blocked
    assert not canceller.is_alive()
    assert not planner.is_alive()
    assert cancelled == [Ok(None)]
    assert navigation.cancel_calls == 1
    assert len(planned) == 1
    assert isinstance(planned[0], Err)
    assert planned[0].error.backend_code == NavigationErrorCode.CANCELLED.value
    assert session.close() == Ok(None)


def test_profile_cancellation_does_not_cancel_a_concurrent_navigation_sibling() -> None:
    first, second = BlockingNavigationBackend(), BlockingNavigationBackend()
    session = UniSolverSession(
        (
            SolverSpec("first", "fake_navigation", SolverRole.NAVIGATION, None, robot_key="robot-a"),
            SolverSpec("second", "fake_navigation", SolverRole.NAVIGATION, None, robot_key="robot-b"),
        ),
        {"first": first, "second": second},
    )
    assert session.prepare() == Ok(None)
    frame = FrameId("planning:test:robot:1")
    costmap = NavigationCostmap(frame, ((0, 0), (0, 0)), 0.1, revision=4)
    for profile in ("first", "second"):
        assert session.apply_navigation_context(profile, NavigationPlanningContext(1, costmap)) == Ok(None)
    request = NavigationPlanRequest(
        start=NavigationPose2D(frame, 0.0, 0.0, 0.0),
        goal=NavigationPose2D(frame, 1.0, 0.0, 0.0),
        footprint=CircleFootprint(0.1), robot_revision=2, goal_revision=3,
    )
    outcomes: dict[str, object] = {}
    threads = {
        profile: Thread(target=lambda key=profile: outcomes.__setitem__(key, session.plan_navigation(key, request)),
                        daemon=True)
        for profile in ("first", "second")
    }
    for thread in threads.values():
        thread.start()
    try:
        assert first.plan_started.wait(2.0)
        assert second.plan_started.wait(2.0)
        assert session.cancel_active(profile="first") == Ok(None)
        threads["first"].join(2.0)
        assert not threads["first"].is_alive()
        assert threads["second"].is_alive()
        assert second.cancel_calls == 0
        assert not second.release_plan.is_set()
        assert not first.closed and not second.closed
        assert isinstance(outcomes["first"], Err)
        assert outcomes["first"].error.backend_code == NavigationErrorCode.CANCELLED.value
    finally:
        first.release_plan.set()
        second.release_plan.set()
        for thread in threads.values():
            thread.join(2.0)
        assert session.close() == Ok(None)
    assert isinstance(outcomes["second"], Ok)
    assert all(not thread.is_alive() for thread in threads.values())


def test_profile_arm_cancellation_discards_only_selected_plan_after_drain() -> None:
    first, second = BlockingArmBackend(), BlockingArmBackend()
    session = UniSolverSession(
        (
            SolverSpec("first", "fake_arm", SolverRole.ARM, None, robot_key="robot-a"),
            SolverSpec("second", "fake_arm", SolverRole.ARM, None, robot_key="robot-b"),
        ),
        {"first": first, "second": second},
    )
    assert session.prepare() == Ok(None)
    for profile in ("first", "second"):
        assert session.apply_arm_context(profile, _arm_context()) == Ok(None)
    state = _joint_state()
    request = JointPlanRequest(start_state=state, goal_state=state)
    outcomes: dict[str, object] = {}
    threads = {
        profile: Thread(target=lambda key=profile: outcomes.__setitem__(key, session.plan_to_joints(key, request)),
                        daemon=True)
        for profile in ("first", "second")
    }
    for thread in threads.values():
        thread.start()
    try:
        assert first.plan_started.wait(2.0)
        assert second.plan_started.wait(2.0)
        cancellation = session.cancel_active(profile="first")
        assert isinstance(cancellation, Err)
        assert cancellation.error.backend_code == "arm_cancellation_unavailable"
        assert all(thread.is_alive() for thread in threads.values())
        second.release_plan.set()
        threads["second"].join(2.0)
        assert not threads["second"].is_alive()
        assert isinstance(outcomes["second"], Ok)
        assert outcomes["second"].value.status is PlanStatus.SUCCESS
        assert threads["first"].is_alive()
    finally:
        first.release_plan.set()
        second.release_plan.set()
        for thread in threads.values():
            thread.join(2.0)
        assert session.close() == Ok(None)
    assert isinstance(outcomes["first"], Err)
    assert outcomes["first"].error.backend_code == "cancelled_after_drain"
    assert all(not thread.is_alive() for thread in threads.values())


def test_navigation_context_update_is_rejected_while_plan_is_active() -> None:
    navigation = BlockingNavigationBackend()
    session, request = _prepared_navigation_session(navigation)
    planned: list[object] = []
    planner = Thread(
        target=lambda: planned.append(
            session.plan_navigation("navigation", request)
        ),
        daemon=True,
    )
    planner.start()
    assert navigation.plan_started.wait(timeout=2.0)

    replacement = NavigationPlanningContext(
        2,
        NavigationCostmap(
            frame_id=request.start.frame_id,
            cells=((0, 0), (0, 0)),
            resolution=0.1,
            revision=5,
        ),
    )
    updates: list[object] = []
    update_done = Event()

    def update_context() -> None:
        try:
            updates.append(
                session.apply_navigation_context("navigation", replacement)
            )
        finally:
            update_done.set()

    updater = Thread(target=update_context, daemon=True)
    updater.start()
    completed_while_plan_was_blocked = update_done.wait(timeout=2.0)
    if completed_while_plan_was_blocked:
        assert session.cancel_active() == Ok(None)
    else:
        navigation.release_plan.set()
    updater.join(timeout=2.0)
    planner.join(timeout=2.0)

    assert completed_while_plan_was_blocked
    assert not updater.is_alive()
    assert not planner.is_alive()
    assert len(updates) == 1
    assert isinstance(updates[0], Err)
    assert updates[0].error.code is SolverSessionErrorCode.CONTEXT_UPDATE_FAILED
    assert updates[0].error.backend_code == NavigationErrorCode.BUSY.value
    assert navigation.costmap_revisions == [4]
    assert session.close() == Ok(None)


def test_close_cancels_active_plan_and_suppresses_its_late_success() -> None:
    navigation = BlockingNavigationBackend()
    session, request = _prepared_navigation_session(navigation)
    planned: list[object] = []
    planner = Thread(
        target=lambda: planned.append(
            session.plan_navigation("navigation", request)
        ),
        daemon=True,
    )
    planner.start()
    assert navigation.plan_started.wait(timeout=2.0)

    closed: list[object] = []
    close_done = Event()

    def close() -> None:
        try:
            closed.append(session.close())
        finally:
            close_done.set()

    closer = Thread(target=close, daemon=True)
    closer.start()
    completed_while_plan_was_blocked = close_done.wait(timeout=2.0)
    if not completed_while_plan_was_blocked:
        navigation.release_plan.set()
    closer.join(timeout=2.0)
    planner.join(timeout=2.0)

    assert completed_while_plan_was_blocked
    assert not closer.is_alive()
    assert not planner.is_alive()
    assert closed == [Ok(None)]
    assert navigation.cancel_calls == 1
    assert navigation.closed
    assert session.state is SolverSessionState.CLOSED
    assert len(planned) == 1
    assert isinstance(planned[0], Err)
    assert planned[0].error.code is SolverSessionErrorCode.CLOSED
    assert session.close() == Ok(None)


@pytest.mark.parametrize("kind", ["timeout", "failure", "success"])
@pytest.mark.parametrize("operation", ["plan_to_pose", "plan_to_joints"])
def test_cancelled_arm_retains_drained_backend_diagnosis(kind, operation):
    class DiagnosticArm(BlockingArmBackend):
        def _plan(self, operation, state):
            result = super()._plan(operation, state)
            if kind == "failure":
                raise RuntimeError("trajectory diagnostic failure")
            if kind == "timeout":
                return MotionPlanResult(
                    PlanStatus.TIMEOUT, planning_time_s=12.5,
                    diagnostics={"backend_status": "planning_timeout", "reason": "chunk deadline"},
                )
            return result

    arm = DiagnosticArm()
    session, state = _prepared_arm_session(arm)
    request = (JointPlanRequest(state, state) if operation == "plan_to_joints" else
               PosePlanRequest(state, (Pose(state.frame_id, (0.1, 0., 0.), (1., 0., 0., 0.)),)))
    planned = []
    worker = Thread(target=lambda: planned.append(getattr(session, operation)("arm", request)))
    worker.start()
    assert arm.plan_started.wait(timeout=2.)
    try:
        assert isinstance(session.cancel_active(), Err)
    finally:
        arm.release_plan.set()
        worker.join(timeout=2.)
    assert not worker.is_alive()
    assert len(planned) == 1 and isinstance(planned[0], Err)
    assert planned[0].error.backend_code == "cancelled_after_drain"
    expected = {"timeout": "chunk deadline", "failure": "trajectory diagnostic failure",
                "success": "drained backend status=success"}[kind]
    assert expected in planned[0].error.message
    assert session.close() == Ok(None)
