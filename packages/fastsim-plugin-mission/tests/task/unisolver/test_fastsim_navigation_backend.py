from __future__ import annotations

from dataclasses import replace
from types import SimpleNamespace
from typing import ClassVar

import pytest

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


def test_goalset_is_sent_in_one_native_request_and_preserves_selected_index(monkeypatch):
    monkeypatch.setattr(FakeRequest, "goals", (), raising=False)
    frame = FrameId.world()
    request = make_request(frame)
    request = replace(request, goals=(NavigationPose2D(frame, 1.9, 1.5, 0.2), request.goal))
    monkeypatch.setattr(FakePlanner, "result", SimpleNamespace(**vars(FakePlanner.result), goal_index=1))
    calls = []

    def plan(self, native, _config, _token):
        calls.append(native)
        return self.result

    monkeypatch.setattr(FakePlanner, "plan", plan)
    backend = make_backend()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)
    result = backend.plan_path(request)
    assert isinstance(result, Ok) and result.value.goal_index == 1
    assert len(calls) == 1 and calls[0].goals == [(1.9, 1.5, 0.2), (1.5, 0.5, 0.0)]
    backend.close()


@pytest.mark.parametrize("index", [None, -1, 2, True, 0])
def test_goalset_rejects_missing_invalid_or_mismatched_selection(monkeypatch, index):
    monkeypatch.setattr(FakeRequest, "goals", (), raising=False)
    frame = FrameId.world()
    request = make_request(frame)
    request = replace(request, goals=(NavigationPose2D(frame, 1.9, 1.5, 0.2), request.goal))
    monkeypatch.setattr(FakePlanner, "result", SimpleNamespace(**vars(FakePlanner.result), goal_index=index))
    backend = make_backend()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)
    result = backend.plan_path(request)
    assert isinstance(result, Err) and result.error.code == NavigationErrorCode.BACKEND_FAILURE
    backend.close()


def test_goalset_refuses_old_native_api_without_serial_fallback(monkeypatch):
    calls = []
    monkeypatch.setattr(FakePlanner, "plan", lambda *_: calls.append(True))
    backend = make_backend()
    frame = FrameId.world()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)
    request = make_request(frame)
    result = backend.plan_path(replace(request, goals=(request.goal,)))
    assert isinstance(result, Err) and "rebuild fastsim-navigation" in result.error.message
    assert calls == []
    backend.close()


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
        path_array=((0.5, 0.5, 0.0), (1.5, 0.5, 0.0)),
        path=(),
        directions_array=(1, 1),
        directions=(),
        segments=(SimpleNamespace(
            start=SimpleNamespace(x=0.5, y=0.5, yaw=0.0), length=1.0,
            curvature=0.0, rotation=0.0, sample_count=1, control_points=(),
        ),),
        diagnostics=SimpleNamespace(
            expanded_nodes=8,
            total_time_ms=10.0,
        ),
    )

    def __init__(self, _costmap: object) -> None:
        self.costmap = _costmap
        self.updates = 0

    def update_costmap(self, costmap: object) -> None:
        self.costmap = costmap
        self.updates += 1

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


def test_profile_switch_preserves_native_navigation_planner():
    backend = make_backend()
    frame = FrameId.world()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)
    assert isinstance(backend.plan_path(make_request(frame)), Ok)
    planner = backend._planner
    first = backend.config
    second = replace(first, max_expanded_nodes=first.max_expanded_nodes + 10)
    for config in (second, first, second):
        backend.activate_profile(config)
        assert isinstance(backend.plan_path(make_request(frame)), Ok)
        assert backend._planner is planner
    backend.close()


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
        goal=NavigationPose2D(frame, 1.5, 0.5, 0.0),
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
            assert path.poses[-1] == NavigationPose2D(frame, 1.5, 0.5, 0.0)
            assert path.diagnostics["expanded_nodes"] == 8
        case Err(error):
            raise AssertionError(error)


@pytest.mark.parametrize("status", ["SUCCESS", "NO_PATH", "TIMEOUT"])
def test_native_diagnostics_preserve_phase_units_counts_and_cache_hits(monkeypatch, status) -> None:
    diagnostics = {
        "obstacle_heuristic_cache_hit": True,
        "total_time_ms": 10.0,
        "search_time_ms": 7.0,
        "obstacle_heuristic_time_ms": 1.0,
        "kinematic_heuristic_time_ms": 0.5,
        "collision_check_time_ms": 2.0,
        "analytic_expansion_time_ms": 0.25,
        "smoothing_time_ms": 0.75,
        "expanded_nodes": 8,
        "generated_nodes": 20,
        "collision_checks": 30,
        "path_length": 1.5,
        "reverse_count": 0,
        "direction_switch_count": 1,
        "in_place_rotation_count": 2,
    }
    monkeypatch.setattr(FakePlanner, "result", SimpleNamespace(**{
        **vars(FakePlanner.result),
        "status": SimpleNamespace(name=status),
        "diagnostics": SimpleNamespace(**diagnostics, unrelated_internal_field="not exported"),
    }))
    backend = make_backend()
    frame = FrameId.world()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)
    result = backend.plan_path(make_request(frame))
    if status == "SUCCESS":
        assert isinstance(result, Ok)
        actual = result.value.diagnostics
    else:
        assert isinstance(result, Err)
        assert result.error.backend_status == status
        actual = result.error.diagnostics
    assert actual == diagnostics
    assert type(actual["obstacle_heuristic_cache_hit"]) is bool
    assert type(actual["collision_checks"]) is int


@pytest.mark.parametrize("result", [SimpleNamespace(), SimpleNamespace(diagnostics=None)])
def test_absent_native_diagnostics_do_not_fabricate_zero_timings(result) -> None:
    assert FastSimNavigationBackend._diagnostics(result) == {}


def test_identical_costmap_reuses_planner_and_cells_but_advances_request_revision():
    backend = make_backend()
    assert backend.build() == Ok(None)
    frame = FrameId.world()
    costmap = make_costmap(frame)
    assert backend.update_costmap(costmap) == Ok(None)
    planner = backend._planner

    def forbidden_cells(_cells):
        raise AssertionError("unchanged map must not be converted again")

    backend._cells_factory = forbidden_cells
    updated = replace(costmap, revision=8)
    assert backend.update_costmap(updated) == Ok(None)
    assert backend._planner is planner and backend._costmap is updated
    assert backend._native_request(make_request(frame)).map_revision == 8
    backend.close()


@pytest.mark.parametrize("change", ["cell", "resolution", "origin_x", "origin_y", "frame"])
def test_changed_costmap_updates_resident_planner(change):
    backend = make_backend()
    assert backend.build() == Ok(None)
    costmap = make_costmap(FrameId.world())
    assert backend.update_costmap(costmap) == Ok(None)
    planner = backend._planner
    if change == "cell":
        updated = replace(costmap, cells=((255, *costmap.cells[0][1:]), *costmap.cells[1:]))
    elif change == "frame":
        updated = replace(costmap, frame_id=FrameId("map.other"))
    else:
        updated = replace(costmap, **{change: 0.2})
    assert backend.update_costmap(updated) == Ok(None)
    assert backend._planner is planner
    assert planner.updates == 2
    backend.close()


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


def test_old_segment_contract_requires_native_rebuild(monkeypatch):
    segment = SimpleNamespace(**{key: value for key, value in vars(FakePlanner.result.segments[0]).items()
                                 if key != "control_points"})
    monkeypatch.setattr(FakePlanner, "result", SimpleNamespace(**{**vars(FakePlanner.result), "segments": (segment,)}))
    backend = make_backend()
    frame = FrameId.world()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)
    result = backend.plan_path(make_request(frame))
    assert isinstance(result, Err)
    assert result.error.code == NavigationErrorCode.DEPENDENCY_UNAVAILABLE
    assert "rebuild fastsim-navigation >=0.1.7" in result.error.message
    backend.close()


def test_native_yaw_bounds_are_forwarded_and_missing_api_is_rejected(monkeypatch):
    frame = FrameId.world()
    request = replace(make_request(frame), yaw_bounds=(-1., 1.))
    backend = make_backend()
    assert backend.build() == Ok(None)
    assert backend.update_costmap(make_costmap(frame)) == Ok(None)
    with pytest.raises(RuntimeError, match='bounded yaw requires'):
        backend._native_request(request)
    monkeypatch.setattr(FakeRequest, 'yaw_bounds', None, raising=False)
    assert backend._native_request(request).yaw_bounds == (-1., 1.)
    backend.close()


@pytest.mark.parametrize('bounds', [(1., -1.), (float('nan'), 1.), (.1, 1.), (False, 1.), (0.,)])
def test_request_rejects_invalid_yaw_bounds(bounds):
    with pytest.raises(ValueError, match='yaw bounds'):
        replace(make_request(FrameId.world()), yaw_bounds=bounds)
