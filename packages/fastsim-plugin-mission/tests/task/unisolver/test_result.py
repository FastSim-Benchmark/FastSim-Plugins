from __future__ import annotations

from fastsim_plugin_mission.task.unisolver.core import Err, Ok, Result


def increment(value: int) -> int:
    return value + 1


def positive(value: int) -> Result[int, str]:
    return Ok(value) if value > 0 else Err("not positive")


def test_ok_combinators_transform_only_the_success_branch() -> None:
    result: Result[int, str] = Ok(1)
    assert result.map(increment) == Ok(2)
    assert result.map_err(str.upper) == Ok(1)
    assert result.and_then(positive) == Ok(1)


def test_err_combinators_transform_only_the_error_branch() -> None:
    result: Result[int, str] = Err("failed")
    assert result.map(increment) == Err("failed")
    assert result.map_err(str.upper) == Err("FAILED")
    assert result.and_then(positive) == Err("failed")
