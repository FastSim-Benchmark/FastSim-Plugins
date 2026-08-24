from __future__ import annotations

from types import SimpleNamespace

from fastsim_plugin_mission.task.unisolver.backends.fastsim_navigation import (
    FastSimNavigationBackend,
    FastSimNavigationConfig,
)
from fastsim_plugin_mission.task.unisolver.core import Err, FrameId, Ok
from fastsim_plugin_mission.task.unisolver.navigation import (
    CircleFootprint,
    NavigationCostmap,
    NavigationErrorCode,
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
