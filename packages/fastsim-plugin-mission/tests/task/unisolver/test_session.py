from __future__ import annotations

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
    JointPlanRequest,
    MotionPlanResult,
    PlanStatus,
    PosePlanRequest,
)
from fastsim_plugin_mission.task.unisolver.core import (
    BackendRegistry,
    Capability,
    CollisionWorld,
    Err,
    FrameId,
    JointState,
    Ok,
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
