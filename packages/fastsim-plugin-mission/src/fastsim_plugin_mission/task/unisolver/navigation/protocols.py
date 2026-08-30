from __future__ import annotations

from typing import Protocol, runtime_checkable

from fastsim_plugin_mission.task.unisolver.core.result import Result
from fastsim_plugin_mission.task.unisolver.navigation.types import (
    NavigationCostmap,
    NavigationError,
    NavigationMpcStartRequest,
    NavigationMpcStepRequest,
    NavigationMpcStepResult,
    NavigationPath,
    NavigationPathValidationRequest,
    NavigationPathValidationResult,
    NavigationPlanRequest,
)


@runtime_checkable
class NavigationPathPlanner(Protocol):
    def update_costmap(
        self, costmap: NavigationCostmap
    ) -> Result[None, NavigationError]: ...

    def plan_path(
        self, request: NavigationPlanRequest
    ) -> Result[NavigationPath, NavigationError]: ...


@runtime_checkable
class NavigationPathValidator(Protocol):
    def validate_path(
        self, request: NavigationPathValidationRequest
    ) -> Result[NavigationPathValidationResult, NavigationError]: ...


@runtime_checkable
class NavigationMpcSession(Protocol):
    def step(self, request: NavigationMpcStepRequest) -> NavigationMpcStepResult: ...

    def advance(self, target_index: int | None = None) -> None: ...

    def close(self) -> None: ...


@runtime_checkable
class NavigationRealtimeMpc(Protocol):
    def start_navigation_mpc(
        self, request: NavigationMpcStartRequest
    ) -> NavigationMpcSession: ...
