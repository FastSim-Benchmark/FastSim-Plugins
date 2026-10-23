"""Keep optional RPL control rejection distinct from model infrastructure errors."""

from pathlib import Path

import numpy as np
import pytest

from fastsim_plugin_mission.evaluation.model_backends.rpl_hybrid import _FrozenPlanner, _module


@pytest.fixture
def rpl():
    package = pytest.importorskip("robot_policy_lab")
    from robot_policy_lab.rollout.planners import IKFailure, PerTargetPlanner

    root = Path(package.__file__).resolve().parents[2]
    mobile = _module("mission_test_rpl_ik", root / "integrations/fastsim_models/mobile_ik.py")
    return mobile.choose_solution, IKFailure, PerTargetPlanner


def _planner(rpl, *, reject=True, failure=None, selector=True):
    choose, _, planner_type = rpl

    class Solver:
        names = ("arm",)
        velocity_limits = np.ones(1)
        initial = {"torso": 0.2}
        last_info = {"candidate_count": 2, "valid_candidates": 0 if reject else 2,
                     "candidate_fk_errors": [[0.02, 0.03], [0.03, 0.04]]}

        def solve(self, measured, target):
            if failure is not None:
                failure()
            candidates = np.array([[0.25], [0.5]])
            selected = choose(candidates, np.full(2, not reject), np.zeros(1), -np.ones(1), np.ones(1))
            return {"arm": candidates[selected, 0]}

    inner = planner_type("left", Solver(), {"arm": 0.0, "torso": 0.2}, integral_enabled=False)
    inner.begin_chunk({}, [np.eye(4)], 1)
    return _FrozenPlanner(inner, {"arm": 0.0, "torso": 0.2},
                          ik_candidate_selector=choose if selector else None)


def test_real_rpl_no_candidate_boundary_becomes_structured_control_failure(rpl):
    _, failure_type, _ = rpl
    planner = _planner(rpl)
    with pytest.raises(failure_type) as raised:
        planner.goal(0, {"arm": 0.0, "torso": 9.0})
    error = raised.value
    assert error.side == "left"
    assert type(error.__cause__) is RuntimeError
    assert str(error.__cause__) == "No converged IK candidate within joint limits"
    assert error.info["reason"] == "no_converged_ik_candidate_within_joint_limits"
    assert error.info["valid_candidates"] == 0
    assert error.info["candidate_fk_errors"] == [[0.02, 0.03], [0.03, 0.04]]
    assert planner.inner.solver.initial["torso"] == 0.2


def test_same_error_text_from_other_code_is_not_a_control_failure(rpl):
    def unrelated_failure():
        raise RuntimeError("No converged IK candidate within joint limits")

    with pytest.raises(RuntimeError) as raised:
        _planner(rpl, failure=unrelated_failure).goal(0, {"arm": 0.0})
    assert type(raised.value) is RuntimeError


def test_missing_origin_contract_keeps_rejection_unknown(rpl):
    with pytest.raises(RuntimeError) as raised:
        _planner(rpl, selector=False).goal(0, {"arm": 0.0})
    assert type(raised.value) is RuntimeError


def test_driver_runtime_error_is_not_converted_even_from_registered_code(rpl):
    def driver_failure():
        raise RuntimeError("CUDA driver unavailable")

    planner = _planner(rpl, failure=driver_failure)
    planner._ik_candidate_selector_code = driver_failure.__code__
    with pytest.raises(RuntimeError, match="CUDA driver unavailable") as raised:
        planner.goal(0, {"arm": 0.0})
    assert type(raised.value) is RuntimeError


def test_successful_real_rpl_candidate_selection_is_unchanged(rpl):
    planner = _planner(rpl, reject=False)
    assert planner.goal(0, {"arm": 0.0, "torso": 9.0}).tolist() == [0.25]
