"""Inactive-arm ownership is a position hold, never a hidden model action."""
import copy
import hashlib
import json
from types import SimpleNamespace

import numpy as np
import pytest

from fastsim_plugin_mission.evaluation.model_backends.rpl_hybrid import RPLHybridBackend, _contract_settings


@pytest.fixture
def rig(tmp_path):
    pytest.importorskip("robot_policy_lab")
    sdk = pytest.importorskip("fastsim_model")
    names = {"left": tuple(f"idx{20+i}_arm_l_joint{i}" for i in range(1, 8)),
             "right": tuple(f"idx{60+i}_arm_r_joint{i}" for i in range(1, 8))}

    def build(hold=True, *, reject_left=False, fail_client=False, left_delta=1.0):
        q = {name: .1 + i * .01 for side in names for i, name in enumerate(names[side])}
        q.update(op3_e_joint1=-.0005, op3_e_r_joint1=-.004)
        created, clients, log = [], [], []

        class Solver:
            def __init__(self, side, initial):
                self.side, self.initial, self.names = side, dict(initial), names[side]
                self.lower, self.upper, self.velocity_limits = np.full(7, -10.), np.full(7, 10.), np.ones(7)
                self.closed, self.solves, self.last_info = 0, 0, {}
                created.append(self)

            def solve(self, measured, target):
                self.solves += 1
                return {name: float(target[0, 3] + i * .01) for i, name in enumerate(self.names)}

            def close(self):
                self.closed += 1

        def right(initial, *_args, **_kwargs):
            return Solver("right", initial)

        def left(initial, *_args, **_kwargs):
            if reject_left:
                pytest.fail("hold_left constructed an unused left IK solver")
            return Solver("left", initial)

        raw = np.zeros((50, 24), dtype=np.float32)
        raw[:, 6:12] = raw[:, 16:22] = [1, 0, 0, 0, 1, 0]
        raw[:, 3], raw[:, 13], raw[:, 12], raw[:, 22], raw[:, 23] = left_delta, .001, 1, -1, -1

        class Client:
            def __init__(self, *_args, **_kwargs):
                if fail_client:
                    raise RuntimeError("native client unavailable")
                self.closed, self.inputs = 0, []
                clients.append(self)

            def infer(self, actual, images, instruction):
                self.inputs.append(actual.copy())
                return raw.copy()

            def close(self):
                self.closed += 1

        value = RPLHybridBackend.__new__(RPLHybridBackend)
        value.settings = dict(hold_left=hold, arm_reference="measured", desired_reanchor_enabled=False,
                              joint_interpolation=True, arm_integral_enabled=False, gripper_speed=2/15,
                              arm_deadband_mm=.3, arm_deadband_deg=.1)
        value.rows, value.horizon, value.ticks, value.dt = 32, 50, 2, 1/60
        value.model, value.seed = "pi05", 42
        value.paths, value.output = {"urdf": tmp_path / "unused.urdf"}, tmp_path / str(len(list(tmp_path.iterdir())))
        value.config = dict(model_endpoint="unused")
        value.mobile = SimpleNamespace(ARMS=names, ContinuousPoseIK=right, NumericalPoseIK=left,
                                       choose_solution=lambda *_args: 0)
        value.client_module = SimpleNamespace(ModelClient=Client)
        value.cameras, value.targets = ("cam0", "cam1", "cam2"), dict(left="left", right="right")
        value.session = None
        value._log = lambda event: log.append(copy.deepcopy(event))

        def actual(measured):
            state = np.zeros(23, dtype=np.float32)
            state[3], state[13] = measured[names["left"][0]], measured[names["right"][0]]
            state[6:12] = state[16:22] = [1, 0, 0, 0, 1, 0]
            state[12], state[22] = measured["op3_e_joint1"], measured["op3_e_r_joint1"]
            return state

        value._state = actual

        def observation(run="run", generation=1, tick=2):
            channels = {"robot.joint_position."+name: sdk.Channel(np.array([position]), unit="m" if name.startswith("op3") else "rad")
                        for name, position in q.items()}
            channels.update({camera: sdk.Channel(np.zeros((2, 2, 3), dtype=np.uint8)) for camera in value.cameras})
            return sdk.Observation(channels, run, generation, f"obs-{run}-{tick}", sim_tick=tick, sim_time_s=tick/60)

        return SimpleNamespace(backend=value, q=q, names=names, created=created, clients=clients,
                               log=log, observation=observation, raw=raw)

    return build


@pytest.mark.parametrize("bad", [None, 0, 1, "false", []])
def test_hold_left_requires_an_actual_boolean_in_pinned_contract(tmp_path, bad):
    official = pytest.importorskip("robot_policy_lab.ee.hybrid_v2")
    value = dict(schema="fastsim-rpl-inference-contract/1", model="pi05",
                 effective_execution=dict(action_profile=official.PROFILE_V3, convention=official.CONVENTION_V3,
                                          arm_reference="measured", label_tick_offset=2, state_dim=23, action_dim=24,
                                          physics_hz=60, source_hz=30, joint_interpolation=True, hold_left=bad),
                 timing=dict(predicted_rows=50, executed_rows=32, ticks_per_row=2, physics_hz=60, source_hz=30))
    path = tmp_path / "contract.json"
    path.write_text(json.dumps(value))
    with pytest.raises(ValueError, match="hold_left must be a boolean"):
        _contract_settings(dict(rpl_contract=str(path), rpl_contract_sha256=hashlib.sha256(path.read_bytes()).hexdigest()), tmp_path)


def test_left_has_no_ik_or_gripper_ramp_and_holds_first_observation_every_tick(rig):
    r = rig(reject_left=True)
    first = r.backend.infer(r.observation())
    expected = [r.q[name] for name in (*r.names["left"], "op3_e_joint1")]
    assert [solver.side for solver in r.created] == ["right"]
    assert set(r.backend.session["planners"]) == set(r.backend.session["grippers"]) == {"right"}
    np.testing.assert_array_equal(first.tracks[0].values, np.tile(expected, (2, 1)))
    r.q[r.names["left"][0]], r.q["op3_e_joint1"] = .9, -.015
    r.backend.session["row"] = r.backend.rows  # A fresh model observation must stay measured.
    second = r.backend.infer(r.observation(tick=4))
    np.testing.assert_array_equal(second.tracks[0].values, np.tile(expected, (2, 1)))
    assert r.clients[0].inputs[-1][3] == pytest.approx(.9)
    assert r.clients[0].inputs[-1][12] == pytest.approx(-.015)
    row = r.log[-1]
    assert row["active_sides"] == row["tcp_targets"]["active_sides"] == ["right"]
    assert row["joint_actions"][0]["ik_goal_positions_rad"] is None
    assert row["joint_actions"][0]["control_source"] == "initial_position_hold"
    assert row["joint_actions"][0]["model_action_applied"] is False
    assert row["held_left"]["observation_id"] == "obs-run-2"


def test_right_sequence_is_unchanged_and_left_model_output_cannot_control_hold(rig):
    held, both, adversarial = rig(True), rig(False), rig(True, left_delta=100.)
    for tick in range(2, 72, 2):
        a, b, c = [r.backend.infer(r.observation(tick=tick)) for r in (held, both, adversarial)]
        np.testing.assert_array_equal(a.tracks[1].values, b.tracks[1].values)
        np.testing.assert_array_equal(a.tracks[1].values, c.tracks[1].values)
        np.testing.assert_array_equal(a.tracks[0].values, c.tracks[0].values)
    assert len(held.clients[0].inputs) == 2  # Includes a new chunk boundary.
    for a, b in zip(held.clients[0].inputs, both.clients[0].inputs, strict=True):
        np.testing.assert_array_equal(a, b)
    assert next(e for e in adversarial.log if e["event"] == "infer")["raw_actions"][0][3] == 100.


def test_reset_closes_only_owned_resources_and_recaptures_new_run_initial_targets(rig):
    r = rig(reject_left=True)
    r.backend.infer(r.observation())
    original = r.backend.session["held_left"]["positions"][:]
    r.backend.reset()
    assert r.backend.session is None and r.created[0].closed == r.clients[0].closed == 1
    r.q[r.names["left"][0]], r.q["op3_e_joint1"] = .7, -.012
    returned = r.backend.infer(r.observation("new-run", 2))
    assert r.backend.session["held_left"]["positions"] != original
    assert returned.tracks[0].values[0, 0] == .7 and returned.tracks[0].values[1, 7] == -.012
    r.backend.reset()
    assert all(x.closed == 1 for x in (*r.created, *r.clients))


def test_failed_client_initialization_releases_right_solver_without_creating_left(rig):
    r = rig(reject_left=True, fail_client=True)
    with pytest.raises(RuntimeError, match="native client unavailable"):
        r.backend.infer(r.observation())
    assert r.backend.session is None and len(r.created) == 1 and r.created[0].closed == 1


def test_reset_closes_solver_even_when_client_close_raises(rig):
    r = rig(reject_left=True)
    r.backend.infer(r.observation())
    r.clients[0].close = lambda: (_ for _ in ()).throw(RuntimeError("client close failed"))
    with pytest.raises(RuntimeError, match="client close failed"):
        r.backend.reset()
    assert r.backend.session is None and r.created[0].closed == 1


def test_desired_reanchor_is_limited_to_the_active_right_arm(rig):
    r = rig(reject_left=True)
    r.backend.infer(r.observation())
    r.backend.settings.update(arm_reference="desired", desired_reanchor_enabled=True)
    decoder = r.backend.session["decoder"]
    decoder.arm_reference = "desired"
    actual = r.backend._state(r.q)
    decoder.desired[3], decoder.desired[13] = actual[3]+.1, actual[13]+.2
    result = r.backend._reanchor_desired(actual, r.q)
    assert [e["side"] for e in result["events"]] == ["right"]
    assert decoder.desired[3] == pytest.approx(actual[3]+.1)
