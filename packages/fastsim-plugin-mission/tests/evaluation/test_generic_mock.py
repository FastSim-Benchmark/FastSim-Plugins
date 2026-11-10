import json
from dataclasses import replace
from types import SimpleNamespace

import numpy as np
import pytest
from place_surface_fixtures import surface_fact

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_spec import compile_spec
from fastsim_plugin_mission.evaluation.fsr_inputs import resource_cover
from fastsim_plugin_mission.evaluation.fsr_policy import RecordedJointPolicy
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, JointFact, PoseFact
from fastsim_plugin_mission.evaluation.typed_spec import compile_typed


def test_resources_use_declared_arbitrary_axes_and_reject_uncovered_axes():
    axes = ["a", "b", "jaw"]
    cover = resource_cover(axes, {"coupled": ["a", "b"], "extra": ["a", "other"], "tool": ["jaw"]})
    assert cover == [("coupled", ("a", "b")), ("tool", ("jaw",))]
    with pytest.raises(ValueError, match="resource cover"):
        resource_cover(["a", "missing"], {"one": ["a"]})


def test_typed_goals_retain_candidate_set_and_source_binding(tmp_path):
    source = dict(
        scenario=dict(
            scene=dict(robots={"other_robot": {}}, objects={"payload": {}}),
            behavior=dict(
                task={
                    "entry": "pick_it",
                    "pick_it": dict(
                        kind="action",
                        action=dict(
                            type="pick", robot="other_robot", ee="tool", pose=dict(pose=dict(object="payload"))
                        ),
                        next={"success": ["goal"]},
                    ),
                    "goal": dict(
                        kind="action",
                        action=dict(
                            type="move",
                            robot="other_robot",
                            ee="tool",
                            pose=dict(
                                name="world_to_payload",
                                pose=dict(
                                    frame="world",
                                    data=[
                                        dict(name="one", position=[1, 0, 0], quaternion=[1, 0, 0, 0]),
                                        dict(name="two", position=[2, 0, 0], quaternion=[1, 0, 0, 0]),
                                    ],
                                ),
                            ),
                        ),
                        next={"success": ["release"]},
                    ),
                    "release": dict(
                        kind="action",
                        action=dict(
                            type="custom",
                            robot="other_robot",
                            motions=[
                                dict(kind="physical_attachment", operation="detach", object="payload"),
                                dict(kind="joints", joints={"finger": 0}),
                            ],
                        ),
                    ),
                }
            ),
        )
    )
    robot = {"semantics": {"planning_frames": {"entries": {"tool": {"owner_link": "physical_tool"}}}}}
    spec = compile_typed(
        source, sample_id="generic", duration_s=1, robot_manifests={"robots.other_robot": robot}
    )
    assert [a["kind"] for a in spec["atoms"]] == ["grasp", "place"]
    assert len(spec["atoms"][1]["goal_candidates"]) == 2
    assert spec["atoms"][0]["gripper_owner_link"] == "physical_tool"


def stamp(t):
    return EvidenceStamp("run", 1, round(t * 60), t, round(t * 60) + 1, 1, 1, "a" * 64, 1, 0)


def test_button_requires_measured_press_then_rebound_and_latches():
    spec = compile_spec(
        {"evaluation": {"atomic_tasks": [dict(id="button", kind="button", entity_id="device", joint_id="slider")]}},
        sample_id="s",
        duration_s=0.2,
    )
    joint = SimpleNamespace(
        authored_name="slider", joint_id="physical-slider", position_unit="m", joint_type="prismatic"
    )
    cat = SimpleNamespace(links=(), articulations=(SimpleNamespace(entity_id="device", joints=(joint,)),))
    engine = AtomicEvaluator(spec, cat)
    for t, q in [(0, 0), (0.05, -0.0003)]:
        report = engine.update(
            EvaluationSnapshot(stamp(t), ("device",), (), (), (JointFact("device", "physical-slider", q, "m"),), ())
        )
        assert report["actions"]["button"]["status"] == "pending"
    for t, q in [(0.1, -0.00024), (0.2, 0)]:
        engine.update(
            EvaluationSnapshot(stamp(t), ("device",), (), (), (JointFact("device", "physical-slider", q, "m"),), ())
        )
    assert engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=0.2))["total_score"] == 100


def test_relative_placement_accepts_second_authored_candidate(tmp_path):
    atom = dict(
        id="place",
        kind="place",
        object_entity_id="payload",
        robot_entity_id="arm",
        gripper_owner_link="tool",
        goal_xyz_m=[1, 0, 0],
        goal_quat_xyzw=[0, 0, 0, 1],
        goal_candidates=[dict(xyz_m=[1, 0, 0], quat_xyzw=[0, 0, 0, 1]), dict(xyz_m=[2, 0, 0], quat_xyzw=[0, 0, 0, 1])],
        goal_reference_entity_id="rack",
        support_surface=dict(support_entity_id="rack", binding_source="explicit_evaluation_binding"),
        release_joint="finger",
        release_position_m=0,
    )
    spec = compile_spec({"evaluation": {"atomic_tasks": [atom]}}, sample_id="s", duration_s=0.3)
    joint = SimpleNamespace(authored_name="finger", joint_id="finger-id", position_unit="m")
    engine = AtomicEvaluator(
        spec, SimpleNamespace(links=(), articulations=(SimpleNamespace(entity_id="arm", joints=(joint,)),))
    )
    for t, x in [(0, 0), (0.1, 7), (0.2, 7), (0.3, 7)]:
        poses = tuple(
            PoseFact(e, None, "world", (v, 0, 0), (0, 0, 0, 1), (0, 0, 0)) for e, v in [("rack", 5), ("payload", x)]
        )
        point = EvaluationSnapshot(
            stamp(t), ("rack", "payload", "arm"), (), poses, (JointFact("arm", "finger-id", 0, "m"),), ()
        )
        engine.update(replace(point, surface_evidence=(surface_fact(point.evidence, "place", "payload", "rack"),)))
    report = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=0.3))
    assert report["success"] is True and report["total_score"] == 100


def test_mock_inference_selects_recorded_future_actions_and_preserves_units(tmp_path):
    policy = RecordedJointPolicy({})
    cfg = dict(
        physics_hz=10,
        horizon_frames=2,
        axes=["slide", "hinge"],
        sha256="a" * 64,
        targets={"arbitrary": dict(axes=["slide", "hinge"], units=["m", "rad"])},
        audit=str(tmp_path / "audit.jsonl"),
    )
    policy.load = lambda _: (cfg, np.array([0, 0.1, 0.2]), np.array([[0, 0], [1, 2], [3, 4]]))
    obs = SimpleNamespace(instruction="sample", sim_time_s=0, run_id="new-run", observation_id="obs", sim_tick=0)
    batch = policy(obs)
    np.testing.assert_array_equal(batch.tracks[0].values, [[1, 2], [3, 4]])
    assert batch.tracks[0].units == ("m", "rad")
    assert json.loads(next(tmp_path.glob("audit-*.jsonl")).read_text())["physical_state_restoration"] is False


def test_later_grasp_is_independent_of_failed_earlier_attempt():
    atoms = [
        dict(
            id="first" if ordinal == 1 else "later",
            kind="grasp",
            object_entity_id="payload",
            robot_entity_id="arm",
            gripper_owner_link="tool",
            gripper_attempt=dict(joint="finger", ordinal=ordinal, open_position_m=0, tolerance_m=0.005),
        )
        for ordinal in (1, 3)
    ]
    spec = compile_spec(
        {"evaluation": {"atomic_tasks": atoms}},
        sample_id="s",
        duration_s=3.2,
        grasp_overrides={"position_tolerance_m": 0.003},
    )
    joint = SimpleNamespace(authored_name="finger", joint_id="finger-id", position_unit="m")
    link = SimpleNamespace(entity_id="arm", authored_name="tool", link_id="tool-id")
    cat = SimpleNamespace(links=(link,), articulations=(SimpleNamespace(entity_id="arm", joints=(joint,)),))
    engine = AtomicEvaluator(spec, cat)
    for t in np.arange(0, 3.201, 0.05):
        t = round(float(t), 4)
        closed = 0.1 <= t < 0.4 or 0.7 <= t < 1.0 or t >= 1.3
        x = 0.01 if t >= 1.4 else 0
        poses = (
            PoseFact("payload", None, "world", (x, 0, .04 if t >= 1.4 else 0), (0, 0, 0, 1), (0, 0, 0)),
            PoseFact("arm", "tool-id", "world", (0, 0, .04 if t >= 1.4 else 0), (0, 0, 0, 1), (0, 0, 0)),
        )
        engine.update(
            EvaluationSnapshot(
                stamp(t),
                ("payload", "arm"),
                (("tool-id", "arm"),),
                poses,
                (JointFact("arm", "finger-id", -0.019 if closed else 0, "m"),),
                (),
            )
        )
    result = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=3.2))
    assert result["actions"]["first"]["success"] is False
    assert result["actions"]["later"]["success"] is True
    assert result["total_score"] == 50


def test_sdk_adapter_accepts_arbitrary_authorized_channel_and_robot_group():
    import time

    from fastsim_control_source_spi import ObservationChannel, ObservationView
    from fastsim_model.wire import observation_from_wire, unpack

    from fastsim_plugin_mission.evaluation.sdk_adapter import adapter_factory

    name = "custom_robot.sensor.encoder"
    channel = ObservationChannel(
        key=name,
        entity_id="robots.any_name",
        schema="joint.position@1",
        schema_version="1",
        shape=(1,),
        dtype="float64",
        unit="m",
        frame="none",
        provider="test",
        provider_version="1",
        freshness="fresh",
        age_ticks=0,
        value=(0.2,),
    )
    view = ObservationView(
        run_id="run",
        generation=1,
        sim_tick=0,
        sim_time_s=0,
        sequence=1,
        captured_monotonic_ns=1,
        observation_id="obs",
        channels={name: channel},
    )
    adapter = adapter_factory().create(
        dict(
            required_channels=[name],
            targets={
                "tool": dict(
                    binding_role="anything",
                    resource_group="arbitrary_group",
                    controller_id="joint.passthrough@1",
                    command_space_id="joint.position@1",
                    space="joint.position",
                )
            },
        )
    )
    adapter.reset(run_id="run", generation=1)
    now = time.monotonic_ns()
    request = adapter.build_request(
        view, request_id="req", trace_id="trace", created_monotonic_ns=now, deadline_monotonic_ns=now + 1000000000
    )
    assert set(observation_from_wire(unpack(request.payload)).channels) == {name}


def test_original_source_and_explicit_evaluation_rules_are_separate(tmp_path):
    from fastsim_plugin_mission.evaluation.batch_config import admit

    source = tmp_path / "original.yaml"
    source.write_text("scenario: {scene: {}, behavior: {task: {}}}\n")
    run = tmp_path / "run.yaml"
    run.write_text("runtime: {physics_hz: 60}\n")
    rules = tmp_path / "rules.yaml"
    rules.write_text(
        "atomic_tasks:\n- id: goal\n  kind: metrics\n  metrics:\n"
        "    reached: {kind: position_error, entity_id: payload, target: [1, 0, 0], tolerance: 0.05}\n"
    )
    cfg = dict(
        config_path=str(tmp_path / "batch.yaml"), config_sha256="a" * 64, output_directory=str(tmp_path / "output")
    )
    row = admit(
        dict(id="sample", duration_s=1, source_yaml=str(source), evaluation_yaml=str(rules), run_yaml=str(run)), cfg
    )
    assert row["source_yaml"] == str(source)
    assert row["evaluation_yaml"] == str(rules)
    assert row["specification"]["atoms"][0]["id"] == "goal"
    assert "atomic_tasks" not in source.read_text()


def test_reference_labels_never_replace_physical_results():
    from fastsim_plugin_mission.evaluation.reference_labels import compare_labels

    episodes = [
        dict(id="one", group="arbitrary", expected_success=True),
        dict(id="two", group="arbitrary", expected_success=False),
        dict(id="three", group="arbitrary", expected_success=True),
    ]
    results = [
        dict(sample_id="one", validity="valid", success=False, total_score=25),
        dict(sample_id="two", validity="valid", success=False, total_score=0),
        dict(sample_id="three", validity="invalid", success=None, total_score=None),
    ]
    report = compare_labels(episodes, results)
    group = report["groups"]["arbitrary"]
    assert group["mean_score"] == 12.5 and group["success_rate"] == 0
    assert group["reference_agreement"] == 0.5 and group["unknown_count"] == 1
    assert report["labels_used_for_scoring"] is False
    assert report["mismatches"][0]["sample_id"] == "one"
