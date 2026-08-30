from __future__ import annotations

from types import SimpleNamespace
from typing import ClassVar

from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import (
    FastSimNavigationBackend,
    FastSimNavigationConfig,
)
from fastsim_plugin_mission.task.unisolver.core import Capability, Err, FrameId, Ok
from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    NavigationCostmap,
    NavigationErrorCode,
    NavigationPathValidationRequest,
    NavigationPathValidationResult,
    NavigationPlanRequest,
    NavigationPose2D,
)


class FakeToken:
    def reset(self) -> None:
        pass

    def cancel(self) -> None:
        pass


class FakeConfig:
    def validate(self) -> None:
        pass


class FakeRequest:
    pass


class FakeCollisionChecker:
    result = SimpleNamespace(collision=False, outside_map=False, max_cost=7)
    calls: ClassVar[list[tuple[object, bool, object, object, float]]] = []

    def __init__(self, costmap: object, allow_unknown: bool) -> None:
        self.costmap = costmap
        self.allow_unknown = allow_unknown

    def validate_path(
        self,
        path: object,
        footprint: object,
        interpolation_step: float,
    ) -> object:
        self.calls.append(
            (
                self.costmap,
                self.allow_unknown,
                path,
                footprint,
                interpolation_step,
            )
        )
        return self.result


class FakePlanner:
    result = SimpleNamespace(
        status=SimpleNamespace(name="SUCCESS"),
        message="",
        map_revision=7,
        robot_revision=11,
        goal_revision=13,
        path_array=((0.5, 0.5, 0.0), (1.5, 1.5, 0.0)),
        path=(),
        directions_array=(1, 1),
        directions=(),
        diagnostics=SimpleNamespace(
            expanded_nodes=8,
            planning_time_seconds=0.01,
        ),
    )

    def __init__(self, _costmap: object) -> None:
        pass

    def plan(self, _request: object, _config: object, _token: object) -> object:
        return self.result


def fake_bindings() -> Ok[object]:
    return Ok(
        SimpleNamespace(
            CancellationToken=FakeToken,
            CollisionChecker=FakeCollisionChecker,
            Costmap=lambda *values: values,
            HybridAStar=FakePlanner,
            PlanRequest=FakeRequest,
            PlannerConfig=FakeConfig,
            Pose2D=lambda *values: values,
            Point2D=lambda *values: values,
            CircleFootprint=lambda radius: radius,
            PolygonFootprint=lambda points: points,
            MultiPolygonFootprint=lambda polygons: polygons,
        )
    )


def make_backend() -> FastSimNavigationBackend:
    return FastSimNavigationBackend(
        FastSimNavigationConfig(),
        bindings_loader=fake_bindings,
        cells_factory=lambda cells: cells,
    )


def make_costmap(frame: FrameId) -> NavigationCostmap:
    return NavigationCostmap(
        frame_id=frame,
        cells=tuple(tuple(0 for _ in range(20)) for _ in range(20)),
        resolution=0.1,
        revision=7,
    )


def make_request(frame: FrameId) -> NavigationPlanRequest:
    return NavigationPlanRequest(
        start=NavigationPose2D(frame, 0.5, 0.5, 0.0),
        goal=NavigationPose2D(frame, 1.5, 1.5, 0.0),
        footprint=CircleFootprint(0.1, revision=11),
        robot_revision=11,
        goal_revision=13,
    )


def make_validation_request(
    frame: FrameId,
    *,
    revision: int = 17,
) -> NavigationPathValidationRequest:
    return NavigationPathValidationRequest(
        costmap=NavigationCostmap(
            frame_id=frame,
            cells=tuple(tuple(0 for _ in range(6)) for _ in range(6)),
            resolution=0.05,
            origin_x=-0.1,
            origin_y=-0.2,
            revision=revision,
        ),
        poses=(
            NavigationPose2D(frame, 0.1, 0.1, 0.0),
            NavigationPose2D(frame, 0.2, 0.2, 0.1),
        ),
        footprint=CircleFootprint(0.05, revision=23),
    )


def test_default_goal_tolerances_match_mission_control_contract() -> None:
    config = FastSimNavigationConfig()

    assert config.position_tolerance == 0.025
    assert config.yaw_tolerance == 0.05
    assert FastSimNavigationBackend.descriptor.capabilities == {
        Capability.NAVIGATION_PATH_PLANNING,
        Capability.NAVIGATION_PATH_VALIDATION,
    }


def test_validate_path_uses_standalone_costmap_and_returns_collision_result() -> None:
    frame = FrameId.world()
    backend = make_backend()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)
    retained_costmap = backend._costmap
    retained_planner = backend._planner
    previous_result = FakeCollisionChecker.result
    FakeCollisionChecker.result = SimpleNamespace(
        collision=True,
        outside_map=False,
        max_cost=254,
    )
    FakeCollisionChecker.calls.clear()

    try:
        result = backend.validate_path(make_validation_request(frame))
    finally:
        FakeCollisionChecker.result = previous_result

    assert result == Ok(
        NavigationPathValidationResult(
            collision=True,
            outside_map=False,
            max_cost=254,
            map_revision=17,
        )
    )
    assert backend._costmap is retained_costmap
    assert backend._planner is retained_planner
    assert len(FakeCollisionChecker.calls) == 1
    native_costmap, allow_unknown, native_path, footprint, interpolation_step = (
        FakeCollisionChecker.calls[0]
    )
    assert native_costmap[1:] == (0.05, -0.1, -0.2)
    assert allow_unknown is False
    assert native_path == ((0.1, 0.1, 0.0), (0.2, 0.2, 0.1))
    assert footprint == 0.05
    assert interpolation_step == backend.config.collision_check_step


def test_validate_path_returns_outside_map_as_a_successful_result() -> None:
    backend = make_backend()
    assert backend.build() == Ok(None)
    previous_result = FakeCollisionChecker.result
    FakeCollisionChecker.result = SimpleNamespace(
        collision=True,
        outside_map=True,
        max_cost=254,
    )

    try:
        result = backend.validate_path(make_validation_request(FrameId.world()))
    finally:
        FakeCollisionChecker.result = previous_result

    assert isinstance(result, Ok)
    assert result.value.collision is True
    assert result.value.outside_map is True
    assert result.value.max_cost == 254


def test_validate_path_rejects_empty_and_cross_frame_paths() -> None:
    backend = make_backend()
    frame = FrameId.world()
    assert backend.build() == Ok(None)
    valid = make_validation_request(frame)

    empty = backend.validate_path(
        NavigationPathValidationRequest(valid.costmap, (), valid.footprint)
    )
    mismatch = backend.validate_path(
        NavigationPathValidationRequest(
            valid.costmap,
            (NavigationPose2D(FrameId("other"), 0.1, 0.1, 0.0),),
            valid.footprint,
        )
    )

    assert isinstance(empty, Err)
    assert empty.error.code is NavigationErrorCode.INVALID_REQUEST
    assert isinstance(mismatch, Err)
    assert mismatch.error.code is NavigationErrorCode.FRAME_MISMATCH


def test_plan_path_success_returns_public_values() -> None:
    frame = FrameId.world()
    backend = make_backend()

    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)

    match backend.plan_path(make_request(frame)):
        case Ok(path):
            assert path.map_revision == 7
            assert tuple(direction.value for direction in path.directions) == (1, 1)
            assert path.poses[-1] == NavigationPose2D(frame, 1.5, 1.5, 0.0)
            assert path.diagnostics["expanded_nodes"] == 8
        case Err(error):
            raise AssertionError(error)


def test_invalid_costmap_is_an_err() -> None:
    backend = make_backend()
    assert backend.build() == Ok(None)

    match backend.update_costmap(
        NavigationCostmap(FrameId.world(), ((0, 0), (0,)), 0.1)
    ):
        case Err(error):
            assert error.code is NavigationErrorCode.INVALID_REQUEST
        case Ok():
            raise AssertionError("invalid costmap was accepted")


def test_invalid_config_is_an_err() -> None:
    backend = FastSimNavigationBackend(
        FastSimNavigationConfig(angle_bins=4),
        bindings_loader=fake_bindings,
        cells_factory=lambda cells: cells,
    )

    match backend.build():
        case Err(error):
            assert error.code is NavigationErrorCode.INVALID_CONFIG
        case Ok():
            raise AssertionError("invalid config was accepted")


def test_frame_mismatch_is_an_err() -> None:
    backend = make_backend()
    world = FrameId.world()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(world)) == Ok(None)

    match backend.plan_path(make_request(FrameId("map"))):
        case Err(error):
            assert error.code is NavigationErrorCode.FRAME_MISMATCH
        case Ok():
            raise AssertionError("cross-frame request was accepted")


def test_native_no_path_is_mapped_to_typed_err() -> None:
    backend = make_backend()
    frame = FrameId.world()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)
    previous = FakePlanner.result
    FakePlanner.result = SimpleNamespace(
        status=SimpleNamespace(name="NO_PATH"),
        message="no route",
        diagnostics=SimpleNamespace(expanded_nodes=4),
    )
    try:
        match backend.plan_path(make_request(frame)):
            case Err(error):
                assert error.code is NavigationErrorCode.NO_PATH
                assert error.backend_status == "NO_PATH"
            case Ok():
                raise AssertionError("no-path result was accepted")
    finally:
        FakePlanner.result = previous
