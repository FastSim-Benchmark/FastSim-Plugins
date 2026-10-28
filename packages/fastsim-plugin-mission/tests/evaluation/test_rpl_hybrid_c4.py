"""Official C4 solver/wrapper selection, exercised without a GPU or model."""
import copy
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from fastsim_plugin_mission.evaluation.model_backends.rpl_hybrid import (
    RPLHybridBackend,
    _diagnostics,
    _FrozenPlanner,
    _module,
    _verify_c4_runtime_sources,
)


@pytest.fixture
def official():
    package = pytest.importorskip("robot_policy_lab")
    from robot_policy_lab.rollout.planners import IKFailure, PerTargetPlanner

    root = Path(package.__file__).resolve().parents[2] / "integrations/fastsim_models"
    if not (root / "posture_ik.py").is_file():
        pytest.skip("selected RPL has no official C4 hold wrapper")
    mobile = _module("mission_c4_test_mobile", root / "mobile_ik.py")
    before = sys.modules.get("mobile_ik")
    hold = _module("mission_c4_test_posture", root / "posture_ik.py",
                   dependencies={"mobile_ik": mobile}).HoldOnFailureIK
    assert sys.modules.get("mobile_ik") is before
    return SimpleNamespace(mobile=mobile, hold=hold, planner=PerTargetPlanner, failure=IKFailure)


class Solver:
    def __init__(self, initial=None, names=("arm",), *, failure="reported"):
        self.names, self.initial = names, dict(initial or {"arm": .2, "torso": .5})
        self.previous = np.array([self.initial[name] for name in names])
        self.lower, self.upper, self.velocity_limits = -np.ones(len(names)), np.ones(len(names)), np.ones(len(names))
        self.last_info, self.closed, self.failure = {}, 0, failure

    def solve(self, actual, target):
        if self.failure == "reported":
            self.last_info = dict(solve_failed=True, fk_position_error_m=.02, fk_rotation_error_rad=.05)
            return dict(zip(self.names, self.previous, strict=True))
        if self.failure:
            raise RuntimeError(self.failure)
        self.last_info = dict(solve_failed=False)
        self.previous = np.full(len(self.names), .3)
        return dict(zip(self.names, self.previous, strict=True))

    def close(self):
        self.closed += 1


def planner(official, solver, *, register=True):
    wrapped = official.hold(solver, max_holds=120)
    inner = official.planner("left", wrapped, solver.initial, integral_enabled=False)
    result = _FrozenPlanner(inner, solver.initial,
                            ik_hold_failure=official.hold._hold if register else None)
    result.begin_chunk(solver.initial, [np.eye(4)], 1)
    return result, wrapped


def test_real_official_hold_keeps_last_accepted_joints_120_times_then_fails(official):
    solver = Solver()
    value, wrapped = planner(official, solver)
    for count in range(1, 121):
        np.testing.assert_array_equal(value.goal(0, {"arm": .9, "torso": 9.}), [.2])
        assert wrapped.last_info["consecutive_holds"] == count
        assert wrapped.last_info["solve_failed"] is False
    assert solver.initial["torso"] == .5  # Frozen before the official wrapper.
    with pytest.raises(official.failure) as error:
        value.goal(0, solver.initial)
    assert error.value.info["reason"] == "ik_hold_budget_exhausted"
    assert error.value.info["consecutive_holds"] == 121
    assert wrapped.stats["max_holds"] == 120 and wrapped.stats["exhausted"] == 1
    assert error.value.__cause__.__traceback__ is not None


def test_accepted_solve_resets_consecutive_budget_and_preserves_new_joints(official):
    solver = Solver()
    value, wrapped = planner(official, solver)
    for _ in range(5):
        value.goal(0, solver.initial)
    solver.failure = None
    assert value.goal(0, solver.initial).tolist() == [.3]
    assert wrapped.consecutive == 0
    solver.failure = "reported"
    assert value.goal(0, solver.initial).tolist() == [.3]
    assert wrapped.last_info["consecutive_holds"] == 1


@pytest.mark.parametrize("reason", ["CUDA driver unavailable", "IK hold exhausted after 120 frames: solve_failed"])
def test_unknown_runtime_failure_is_not_relabelled_as_task_control_failure(official, reason):
    solver = Solver(failure=reason)
    value, _ = planner(official, solver)
    with pytest.raises(RuntimeError) as error:
        value.goal(0, solver.initial)
    assert type(error.value) is RuntimeError
    assert "non-kinematic" in str(error.value)


@pytest.mark.parametrize("failure", ["CUDA error: device-side assert triggered", "CUDA out of memory",
                                     "driver unavailable", "unclassified solver runtime fault"])
def test_real_continuous_solver_folded_runtime_fault_cannot_be_scored_as_ik_failure(official, failure):
    # Exercise the actual official ContinuousPoseIK.solve catch/report path,
    # rather than making the Hold wrapper see a direct thrown exception.
    local = Solver()
    global_solver = Solver()
    def reject(actual, target):
        raise RuntimeError(failure)
    local.solve = global_solver.solve = reject
    local.transform_jacobian = lambda previous: (np.eye(4), None)
    local.constrained_fallback = False
    continuous = official.mobile.ContinuousPoseIK.__new__(official.mobile.ContinuousPoseIK)
    for name in ("names", "previous", "initial", "lower", "upper", "velocity_limits"):
        setattr(continuous, name, getattr(local, name))
    continuous.local, continuous.global_solver = local, global_solver
    continuous.constrained_fallback, continuous.last_info = True, {}
    value, wrapped = planner(official, continuous)
    with pytest.raises(RuntimeError) as error:
        value.goal(0, continuous.initial)
    assert type(error.value) is RuntimeError and failure in str(error.value)
    assert wrapped.last_info["ik_hold"] == "active"
    assert wrapped.last_info["hold_reason"] == "solve_failed"
    assert wrapped.last_info["fallback_failures"][0]["error"] == failure
    assert wrapped.stats["holds"] == 1  # Exit as unknown immediately, without 121 scored failures.


def test_real_continuous_solver_known_kinematic_rejection_can_use_hold_budget(official):
    local, global_solver = Solver(), Solver()
    def reject(actual, target):
        raise RuntimeError("No converged IK candidate within joint limits")
    local.solve = global_solver.solve = reject
    local.transform_jacobian = lambda previous: (np.eye(4), None)
    continuous = official.mobile.ContinuousPoseIK.__new__(official.mobile.ContinuousPoseIK)
    for name in ("names", "previous", "initial", "lower", "upper", "velocity_limits"):
        setattr(continuous, name, getattr(local, name))
    continuous.local, continuous.global_solver = local, global_solver
    continuous.constrained_fallback, continuous.last_info = True, {}
    value, wrapped = planner(official, continuous)
    for _ in range(120):
        value.goal(0, continuous.initial)
    with pytest.raises(official.failure) as error:
        value.goal(0, continuous.initial)
    assert error.value.info["reason"] == "ik_hold_budget_exhausted"
    assert wrapped.stats["exhausted"] == 1


def test_unregistered_hold_error_origin_is_not_relabelled(official):
    solver = Solver()
    value, _ = planner(official, solver, register=False)
    for _ in range(120):
        value.goal(0, solver.initial)
    with pytest.raises(RuntimeError) as error:
        value.goal(0, solver.initial)
    assert type(error.value) is RuntimeError


@pytest.mark.parametrize("c4", [False, True])
def test_initialize_uses_actual_c4_solver_wrapper_and_unchanged_official_gates(tmp_path, official, c4):
    names = {side: tuple(f"{side}_{i}" for i in range(7)) for side in ("left", "right")}
    q = {name: .1 for own in names.values() for name in own}
    q.update(op3_e_joint1=-.005, op3_e_r_joint1=-.005)
    created = []

    def continuous(initial, urdf, mode, **options):
        side = options.get("side", "right")
        solver = Solver(initial, names[side], failure=None)
        created.append(("continuous", side, options, solver))
        return solver

    def numerical(initial, urdf, mode, **options):
        solver = Solver(initial, names[options["side"]], failure=None)
        created.append(("numerical", options["side"], options, solver))
        return solver

    value = RPLHybridBackend.__new__(RPLHybridBackend)
    value.settings = dict(hold_left=False, arm_reference="desired", gripper_speed=2/15,
                          arm_integral_enabled=False, ik_hold_max=120 if c4 else None,
                          execution_preset=("simple-ik-frozen-32-curobo-elbow-both-hold120" if c4
                                            else "simple-ik-frozen-32"))
    value.paths, value.output, value.config = {"urdf": tmp_path / "test.urdf"}, tmp_path, dict(model_endpoint="unused")
    value.rows, value.horizon, value.hold_type = 32, 50, official.hold if c4 else None
    value.mobile = SimpleNamespace(ContinuousPoseIK=continuous, NumericalPoseIK=numerical,
                                   ELBOW_MAX_BENT=official.mobile.ELBOW_MAX_BENT,
                                   choose_solution=official.mobile.choose_solution)
    value.client_module = SimpleNamespace(ModelClient=lambda *args, **kwargs: SimpleNamespace(close=lambda: None))
    state = np.zeros(23)
    state[6:12] = state[16:22] = [1, 0, 0, 0, 1, 0]
    value._state, value._log = lambda measured: state.copy(), lambda event: None
    observation = SimpleNamespace(run_id="cpu-test", generation=1)
    session = value._initialize(q, observation, [np.zeros((2, 2, 3), dtype=np.uint8)] * 3)
    assert [(kind, side) for kind, side, _, _ in created] == [
        ("continuous", "right"), ("continuous" if c4 else "numerical", "left")]
    for _, _, options, _ in created:
        assert options["position_tolerance"] == .005
        assert options["rotation_tolerance"] == np.deg2rad(2)
        assert options.get("elbow_max") == (-.3 if c4 else None)
    for own in session["planners"].values():
        assert isinstance(own, _FrozenPlanner)
        assert isinstance(own.inner.solver, official.hold) is c4
    value.session = session
    value.reset()
    assert all(solver.closed == 1 for _, _, _, solver in created)


def test_solver_audit_preserves_hold_evidence_with_nonfinite_diagnostics():
    value = dict(ik_hold="active", consecutive_holds=3, solve_failed=False,
                 residual=np.array([.01, np.nan, np.inf]), count=np.int64(3))
    serialized = json.dumps(_diagnostics(copy.deepcopy(value)), allow_nan=False)
    assert json.loads(serialized)["residual"] == [.01, "nan", "inf"]
    assert np.isnan(value["residual"][1])


def test_c4_runtime_source_fingerprint_is_required_and_checked_before_execution(tmp_path):
    import hashlib

    from fastsim_plugin_mission.evaluation.rpl_entry import _C4_RUNTIME_SOURCES
    refs = {}
    for name, relative in _C4_RUNTIME_SOURCES.items():
        path = tmp_path / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("# verified official source\n")
        refs[name] = dict(sha256=hashlib.sha256(path.read_bytes()).hexdigest())
    contract = dict(provenance=dict(official_semantics=refs))
    _verify_c4_runtime_sources(contract, tmp_path)
    (tmp_path / _C4_RUNTIME_SOURCES["posture_ik"]).write_text("# changed wrapper\n")
    with pytest.raises(ValueError, match="source SHA256 mismatch: posture_ik"):
        _verify_c4_runtime_sources(contract, tmp_path)
    refs.pop("posture_ik")
    with pytest.raises(ValueError, match="source SHA256 mismatch: posture_ik"):
        _verify_c4_runtime_sources(contract, tmp_path)
