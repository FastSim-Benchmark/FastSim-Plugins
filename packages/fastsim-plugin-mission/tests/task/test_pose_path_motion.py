
from dataclasses import replace
from types import SimpleNamespace

import pytest
from fastsim_plugin_mission_test_support.graphs import task_graph

from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.motions import PosePathMotion, decode_motion, encode_motion
from fastsim_plugin_mission.task.unisolver.arm import ArmMpcStepResult, FkResult, PosePlanRequest
from fastsim_plugin_mission.task.unisolver.arm.pose_path import PosePathExecution
from fastsim_plugin_mission.task.unisolver.core import FrameId, JointCommand, JointState, Pose


def document():
    return {
        "name": "arc", "kind": "pose_path", "arm": "right", "solver_profile": "arm",
        "target": {"name": "world_to_tool", "trans": [], "pose": {
            "source": "inline", "frame": "world", "data": [
                {"name": "first", "position": [1, 0, 0], "quaternion": [1, 0, 0, 0]},
                {"name": "second", "position": [2, 0, 0], "quaternion": [1, 0, 0, 0]},
            ],
        }},
    }


def test_codec_preserves_path_order_and_distinct_kind():
    motion = decode_motion(document(), "$.motion")
    assert isinstance(motion, PosePathMotion)
    assert decode_motion(encode_motion(motion), "$.motion") == motion
    assert [entry.name for entry in motion.target.pose.data] == ["first", "second"]


def test_blueprint_admits_a_standalone_path_without_expanding_waypoints():
    from fastsim_plugin_mission.blueprint.admission import admit_blueprint
    from fastsim_plugin_mission.blueprint.compiler import compile_blueprint

    motion = document()
    del motion["name"]
    graph = compile_blueprint(task_graph(name="path", entry="arc", nodes={
            "arc": {"kind": "motion", "robot": "robot", "motion": motion, "on_success": "done"},
            "done": {"kind": "success"},
        }))
    admitted = admit_blueprint(graph)
    assert len(admitted.units) == 1
    unit = admitted.units[0]
    assert len(unit.motion_list) == 1 and isinstance(unit.motion_list[0], PosePathMotion)


@pytest.mark.parametrize("key,value", [
    ("max_steps", True), ("max_steps", 0), ("max_steps", 100001),
    ("position_tolerance_m", 0), ("orientation_tolerance_rad", 4),
    ("terminal_joint_velocity_tolerance", float("nan")), ("unknown", 1),
])
def test_codec_rejects_invalid_limits(key, value):
    value_map = document()
    value_map[key] = value
    with pytest.raises(ConfigurationError):
        decode_motion(value_map, "$.motion")


@pytest.mark.parametrize("change", ["empty", "relative", "external", "profile"])
def test_codec_rejects_unsupported_path_sources(change):
    value = document()
    pose = value["target"]["pose"]
    if change == "empty":
        pose["data"] = []
    elif change == "relative":
        pose["frame"] = "robot"
    elif change == "external":
        pose.update(source="local", data="path.yaml")
    else:
        del value["solver_profile"]
    with pytest.raises(ConfigurationError):
        decode_motion(value, "$.motion")


FRAME = FrameId.world()
GOALS = tuple(Pose(FRAME, (x, 0, 0), (1, 0, 0, 0)) for x in (1, 2))


def request(x, revision, velocity=0.0):
    return PosePlanRequest(JointState("robot", FRAME, ("joint",), (x,), (velocity,), revision=revision), GOALS)


class Backend:
    def __init__(self):
        self.starts = 0
        self.closed = 0
        self.advances = []
        self.current_waypoint_index = 0
        self.waypoints = GOALS
        self.feasible = True
        self.quaternion = (1, 0, 0, 0)

    def solve_ik(self, request):
        raise AssertionError("path progress does not use IK candidates")

    def solve_batch_ik(self, request):
        raise AssertionError("path progress does not use IK candidates")

    def solve_fk(self, request):
        return FkResult(Pose(FRAME, (request.state.position[0], 0, 0), self.quaternion))

    def start_arm_mpc(self, request):
        self.starts += 1
        self.waypoints = request.waypoints
        return self

    def advance(self, state, target_index=None, robot_root=None):
        self.current_waypoint_index = target_index
        self.advances.append(target_index)

    def step(self, request):
        if not self.feasible:
            return ArmMpcStepResult(False, None)
        return ArmMpcStepResult(
            True, JointCommand("robot", FRAME, ("joint",), (GOALS[self.current_waypoint_index].position[0],)),
            command_dt=0.02,
        )

    def close(self):
        self.closed += 1


def execution(**kwargs):
    return PosePathExecution(**{
        "position_tolerance_m": 0.005, "orientation_tolerance_rad": 0.05,
        "terminal_joint_velocity_tolerance": 0.01, "max_steps": 10, "command_dt": 0.02, **kwargs,
    })


def test_path_uses_one_session_and_measured_terminal_state():
    backend, path = Backend(), execution()
    first = path.step(backend, request(0, 1))
    assert first.trajectory.position == ((0,), (1,))
    assert not path.done
    path.step(backend, request(1, 2))
    assert backend.advances == [1]
    path.step(backend, request(2, 3, velocity=0.2))
    assert not path.done
    final = path.step(backend, request(2, 4))
    assert path.done and final.diagnostics["waypoint_index"] == 1
    assert backend.starts == 1
    path.close()
    path.close()
    assert backend.closed == 1


def test_path_cannot_skip_an_unreached_intermediate_point():
    path = execution()
    path.step(Backend(), request(2, 1))
    assert path.index == 0 and not path.done


def test_path_requires_orientation_convergence():
    backend, path = Backend(), execution()
    backend.quaternion = (0, 0, 0, 1)
    path.step(backend, request(1, 1))
    assert path.index == 0


def test_path_rejects_stale_evidence_and_changed_goals():
    backend, path = Backend(), execution()
    path.step(backend, request(0, 1))
    with pytest.raises(ValueError, match="newer measured"):
        path.step(backend, request(1, 1))
    with pytest.raises(ValueError, match="frozen world path"):
        path.step(backend, replace(request(1, 2), goals=GOALS[::-1]))


def test_path_is_bounded_and_closes_on_caller_cancellation():
    backend, path = Backend(), execution(max_steps=1)
    path.step(backend, request(0, 1))
    with pytest.raises(RuntimeError, match="max_steps"):
        path.step(backend, request(0, 2))
    path.close()
    assert backend.closed == 1
    with pytest.raises(RuntimeError, match="terminal"):
        path.step(backend, request(0, 3))


def test_infeasible_mpc_cannot_become_a_control_segment():
    backend, path = Backend(), execution()
    backend.feasible = False
    with pytest.raises(RuntimeError, match="feasible control"):
        path.step(backend, request(0, 1))
    path.close()
    assert backend.closed == 1


def test_missing_velocity_and_missing_capability_fail_before_mpc():
    backend, path = Backend(), execution()
    with pytest.raises(TypeError, match="MPC and FK"):
        path.step(SimpleNamespace(), request(0, 1))
    req = request(0, 1)
    with pytest.raises(ValueError, match="measured joint velocity"):
        path.step(backend, replace(req, start_state=replace(req.start_state, velocity=None)))
    assert backend.starts == 0
