"""The joint audit describes the exact returned SDK boundary, not only IK goals."""
import json

import numpy as np
import pytest

from fastsim_plugin_mission.evaluation.model_backends.rpl_hybrid import RPLHybridBackend


@pytest.fixture
def make_backend():
    pytest.importorskip("robot_policy_lab")
    sdk = pytest.importorskip("fastsim_model")
    from robot_policy_lab.ee.hybrid_v2 import HybridDecoderV2
    from robot_policy_lab.rollout.servo import limited_step

    def build(*, ticks=2):
        q = {f"{side}_joint_{i}": 0.1 + i * 0.01 for side in ("left", "right") for i in range(7)}
        q.update(op3_e_joint1=-0.002, op3_e_r_joint1=-0.004)
        actual = np.zeros(23, dtype=np.float32)
        actual[3:6], actual[13:16] = [0.4, 0.2, 0.8], [0.5, -0.2, 0.7]
        actual[6:12] = actual[16:22] = [1, 0, 0, 0, 1, 0]
        actual[12], actual[22] = q["op3_e_joint1"], q["op3_e_r_joint1"]

        class Planner:
            def __init__(self, side):
                self.names = tuple(f"{side}_joint_{i}" for i in range(7))
                self.submitted = np.array([q[name] for name in self.names])
                self.velocity_limits = np.arange(1, 8) * 0.1
                self.requested_goal = np.arange(7) * 0.01 + 0.8
                self.commands = []
                self.begins = 0
                self.ends = 0

            def begin_chunk(self, measured, targets, commit):
                assert measured == q and len(targets) == commit == 1
                self.begins += 1

            def goal(self, row, measured):
                assert row == 0 and measured == q
                return self.requested_goal.copy()

            def command(self, target, measured, dt):
                self.commands.append(dict(target=target.copy(), measured=measured.copy(), dt=dt))
                self.submitted = limited_step(self.submitted, target, self.velocity_limits, dt)
                return self.submitted.copy()

            def end_target(self, goal):
                np.testing.assert_array_equal(goal, self.requested_goal)
                self.ends += 1

        class Gripper:
            def __init__(self, position):
                self.position, self.intents = position, []

            def step(self, close):
                self.intents.append(close)
                return self.position

        planners = {side: Planner(side) for side in ("left", "right")}
        value = RPLHybridBackend.__new__(RPLHybridBackend)
        value.rows, value.horizon, value.ticks, value.dt = 8, 50, ticks, 1 / 60
        value.settings = dict(desired_reanchor_enabled=False)
        value.cameras = ("cam0", "cam1", "cam2")
        value.targets = dict(left="left_controller", right="right_controller")
        value._state = lambda measured: actual.copy()
        logged = []
        value._log = lambda event: logged.append(json.loads(json.dumps(event, allow_nan=False)))
        chunk = np.zeros((50, 24))
        chunk[:, 6:12] = chunk[:, 16:22] = [1, 0, 0, 0, 1, 0]
        chunk[:, 3], chunk[:, 13] = 0.01, -0.015
        chunk[:, 12], chunk[:, 22] = 1, -1
        value.session = dict(run_id="audit-run", generation=1, row=0, chunk=chunk,
                             decoder=HybridDecoderV2(actual, "desired"), planners=planners,
                             previous={side: np.full(7, 0.2) for side in planners},
                             grippers=dict(left=Gripper(-0.009), right=Gripper(-0.011)))
        channels = {"robot.joint_position." + name: sdk.Channel(np.array([position]), unit="rad" if "_joint_" in name else "m")
                    for name, position in q.items()}
        channels.update({camera: sdk.Channel(np.zeros((2, 2, 3), dtype=np.uint8)) for camera in value.cameras})
        observation = sdk.Observation(channels, "audit-run", 1, "obs-audit", sim_tick=20, sim_time_s=1 / 3)
        return value, observation, q, actual, logged

    return build


@pytest.mark.parametrize("ticks", [1, 2])
def test_audit_is_exact_returned_actions_and_observation_with_unchanged_control(make_backend, ticks):
    value, observation, q, actual, logged = make_backend(ticks=ticks)
    returned = value.infer(observation)
    assert len(returned.tracks) == 2
    assert len(logged) == 1 and logged[0]["event"] == "control_row"
    event = logged[0]
    np.testing.assert_array_equal(event["state"], actual)
    assert event["reanchor"] == dict(events=[], count=0)
    assert event["sim_tick"] == observation.sim_tick and event["observation_id"] == observation.observation_id
    for side, track, audit in zip(("left", "right"), returned.tracks, event["joint_actions"], strict=True):
        planner = value.session["planners"][side]
        gripper_name = "op3_e_joint1" if side == "left" else "op3_e_r_joint1"
        assert audit["side"] == side and audit["target"] == track.target == value.targets[side]
        assert audit["space"] == track.space == "joint.position"
        assert audit["joint_names"] == [*planner.names, gripper_name]
        assert audit["units"] == list(track.units) == ["rad"] * 7 + ["m"]
        assert audit["step_duration_s"] == track.step_duration_s == value.dt
        np.testing.assert_array_equal(audit["submitted_positions"], track.values)
        np.testing.assert_array_equal(audit["measured_positions"], [q[name] for name in audit["joint_names"]])
        np.testing.assert_array_equal(audit["ik_goal_positions_rad"], planner.requested_goal)
        # A known velocity-limited result must stay unchanged by logging. Its
        # two ticks differ from the requested IK goal and observed position.
        initial = np.array([q[name] for name in planner.names])
        expected = initial + np.arange(1, ticks + 1)[:, None] * planner.velocity_limits * value.dt
        np.testing.assert_allclose(track.values[:, :7], expected, rtol=0, atol=1e-15)
        assert not np.allclose(track.values[-1, :7], planner.requested_goal)
        np.testing.assert_array_equal(track.values[:, 7], np.full(ticks, value.session["grippers"][side].position))
        assert len(planner.commands) == ticks and planner.begins == planner.ends == 1
        assert len(value.session["grippers"][side].intents) == 1
    tcp = event["tcp_targets"]
    assert tcp["frame"] == "mobile_base_link" and "first_two_matrix_rows" in tcp["pose_layout"]
    assert "URDF FK" in tcp["actual_source"] and "HybridDecoderV2.step" in tcp["desired_source"]
    assert tcp["actual_state_slices"] == dict(left=[3, 12], right=[13, 22])
    np.testing.assert_allclose(tcp["desired"]["left"][:3], actual[3:6] + [0.01, 0, 0])
    np.testing.assert_allclose(tcp["desired"]["right"][:3], actual[13:16] + [-0.015, 0, 0])
    assert value.session["row"] == 1


def test_audit_is_an_immutable_snapshot_not_a_later_observation_or_planner_buffer(make_backend):
    value, observation, q, actual, logged = make_backend()
    returned = value.infer(observation)
    stored = json.dumps(logged[0], sort_keys=True)
    for name in q:
        observation.channels["robot.joint_position." + name].value[:] = 0.9
    for planner in value.session["planners"].values():
        planner.submitted[:] = -9
        planner.requested_goal[:] = -8
    assert json.dumps(logged[0], sort_keys=True) == stored
    assert not np.any(returned.tracks[0].values == -9)
    assert logged[0]["joint_actions"][0]["measured_positions"][0] == q["left_joint_0"]
