import hashlib
import json
from collections import deque
from copy import deepcopy
from dataclasses import replace
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest
import yaml

from fastsim.plan import content_digest

from fastsim_plugin_mission.evaluation.atomic import AtomicEvaluator
from fastsim_plugin_mission.evaluation.atomic_observer import AtomicEvaluationObserver
from fastsim_plugin_mission.evaluation.coffee import (
    CoffeeDetector, CoffeeSnapshotSource, CupParticleCounter, PARTICLE_SAMPLE_NOT_DUE,
    _digest, validate_atom, validate_cup_region,
)
from fastsim_plugin_mission.evaluation.completion_policy import physical_completion
from fastsim_plugin_mission.evaluation.models import (
    EvaluationSnapshot, EvidenceStamp, FluidContainmentFact, JointFact, PoseFact,
)
from fastsim_plugin_mission.evaluation.snapshot_log import decode_snapshot, encode_snapshot


def region():
    # Explicit synthetic collision-region fixture; production compilation reads
    # the actual CollisionAPI surfaces, never a cup-name or fixture-sized box.
    value = dict(schema="mission-cup-fluid-region/1", entity_id="objects.cup",
                 local_to_region_rotation=np.eye(3).tolist(),
                 inner_polygon_xy_m=[[-.1, -.1], [.1, -.1], [.1, .1], [-.1, .1]],
                 rim_height_m=.1, section_below_rim_m=.0025,
                 support_grid=dict(origin_xy_m=[-.1, -.1], spacing_xy_m=[.1, .1],
                                   values_z_m=[[0., 0., 0.]]*3))
    value["geometry_sha256"] = content_digest(value)
    return value


def atom():
    return dict(id="coffee", kind="coffee", label="Coffee", source_nodes=["press"], source_pointer="task.press",
                entity_id="articulations.machine", joint_id="button", object_entity_id="objects.cup",
                fluid_entity_id="fluids.coffee", cup_region=region(), press_threshold_m=.0002,
                plateau_hold_s=1., min_growth_particles=1)


def catalog():
    return SimpleNamespace(links=(), articulations=(SimpleNamespace(entity_id="articulations.machine",
        joints=(SimpleNamespace(authored_name="button", joint_id="button-id", joint_type="prismatic",
                                position_unit="m"),)),))


def snapshot(t=0., *, press=0., count=0, fluid_error=None):
    tick = round(t*60)
    stamp = EvidenceStamp("run", 1, tick, t, tick+1, tick+1, 1, "a"*64, 1, 0)
    fact = (FluidContainmentFact("fluids.coffee", "objects.cup", region()["geometry_sha256"],
                                error=fluid_error) if fluid_error else
            FluidContainmentFact("fluids.coffee", "objects.cup", region()["geometry_sha256"],
                                 100, count, "f"*64))
    return EvaluationSnapshot(stamp, ("articulations.machine", "objects.cup"), (),
        (PoseFact("objects.cup", None, "world", (0., 0., 0.), (0., 0., 0., 1.), (0., 0., 0.)),),
        (JointFact("articulations.machine", "button-id", press, "m"),), (), (fact,))


def capture_service(frames):
    queue = deque(frames)

    class Subscription:
        closed = False

        def get(self, timeout=None):
            if not queue:
                raise TimeoutError("empty")
            return queue.popleft()

        def close(self):
            self.closed = True

    subscription = Subscription()
    return SimpleNamespace(subscribe=lambda **_: subscription), subscription


def render_frame(snap, positions):
    pose = snap.poses[0]
    stamp = snap.evidence
    return SimpleNamespace(run_id=stamp.run_id, generation=stamp.generation,
        sim_tick=stamp.sim_tick, sim_time_s=stamp.sim_time_s,
        rigids=(SimpleNamespace(entity_id=pose.entity_id, position_m=pose.xyz_m,
                orientation_xyzw=pose.quat_xyzw, linear_velocity_m_s=pose.linear_m_s),),
        particle_fluids=(SimpleNamespace(entity_id="fluids.coffee", particle_count=len(positions),
                positions_f32le=np.asarray(positions, dtype="<f4").tobytes()),))


def test_button_scores_without_rebound_and_never_inherits_a_dry_plateau():
    detector = CoffeeDetector(atom(), catalog())
    detector.update(snapshot())
    for i in range(1, 21):
        result = detector.update(snapshot(i/10, press=.0003))
        assert result["passed"] is True
        assert result["rebound_required"] is False
        assert result["actual_growth_observed"] is False
        assert result["completion_ready"] is False


def test_button_only_lifecycle_completes_without_any_particle_evidence():
    a = dict(atom(), coffee_completion_policy="physical_button_press")
    spec = dict(sample_id="sample", expected_duration_s=300., parser="test", atoms=[a], provenance={})
    engine = AtomicEvaluator(spec, catalog())
    engine.update(snapshot())
    under_threshold = engine.update(snapshot(.1, press=.0001))
    assert under_threshold["actions"]["coffee"]["status"] == "pending"
    pressed = engine.update(snapshot(.2, press=.0003))
    assert pressed["actions"]["coffee"]["score"] == 100
    assert physical_completion(spec, pressed["actions"], require_lifecycle_ready=True)


def test_positive_growth_then_full_observed_plateau_is_required():
    detector = CoffeeDetector(atom(), catalog())
    detector.update(snapshot())
    detector.update(snapshot(.1, press=.0003))
    detector.update(snapshot(.2, press=.0003, count=3))
    result = detector.update(snapshot(.3, press=.0003, count=8))
    assert result["actual_growth_observed"] and not result["completion_ready"]
    for i in range(4, 13):
        assert not detector.update(snapshot(i/10, press=.0003, count=8))["completion_ready"]
    result = detector.update(snapshot(1.3, press=.0003, count=8))
    assert result["completion_ready"] is True
    assert result["no_growth_elapsed_s"] == pytest.approx(1.)


def test_unobserved_time_and_zero_remaining_liquid_cannot_complete():
    detector = CoffeeDetector(atom(), catalog())
    detector.update(snapshot())
    detector.update(snapshot(.1, press=.0003, count=0))
    detector.update(snapshot(.2, press=.0003, count=3))
    assert not detector.update(snapshot(1.5, press=.0003, count=3))["completion_ready"]
    for i in range(16, 30):
        result = detector.update(snapshot(i/10, press=.0003, count=0))
    assert result["actual_growth_observed"] and not result["completion_ready"]
    assert result["passed"]


def test_missing_fluid_is_unknown_liquid_evidence_but_does_not_erase_button_score():
    a = atom()
    spec = dict(sample_id="sample", expected_duration_s=.3, parser="test", atoms=[a], provenance={})
    engine = AtomicEvaluator(spec, catalog())
    engine.update(snapshot())
    engine.update(snapshot(.1, press=.0003, fluid_error="unavailable"))
    point = engine.update(snapshot(.2, press=.0003, fluid_error="unavailable"))
    action = point["actions"]["coffee"]
    assert action["score"] == 100. and action["status"] == "completed"
    assert action["completion_ready"] is False
    assert action["current_metrics"]["contained_particles"] is None
    assert physical_completion(spec, point["actions"])
    assert not physical_completion(spec, point["actions"], require_lifecycle_ready=True)
    engine.update(snapshot(.3, press=.0003, fluid_error="unavailable"))
    final = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))
    assert final["validity"] == "valid" and final["total_score"] == 100 and final["success"] is True


def test_unpressed_final_is_known_failure():
    spec = dict(sample_id="sample", expected_duration_s=.3, parser="test", atoms=[atom()], provenance={})
    engine = AtomicEvaluator(spec, catalog())
    for i in range(4):
        engine.update(snapshot(i/10))
    final = engine.report(dict(status="simulation_budget_exhausted", sim_duration_s=.3))
    assert final["total_score"] == 0 and final["success"] is False and final["validity"] == "valid"


def test_coffee_completion_gate_is_current_even_after_score_latch():
    spec = dict(sample_id="sample", expected_duration_s=3., parser="test", atoms=[atom()], provenance={})
    engine = AtomicEvaluator(spec, catalog())
    engine.update(snapshot())
    engine.update(snapshot(.1, press=.0003))
    engine.update(snapshot(.2, press=.0003, count=8))
    for i in range(3, 13):
        result = engine.update(snapshot(i/10, press=.0003, count=8))
    action = result["actions"]["coffee"]
    assert action["completed_at_sim_time_s"] == .1
    assert action["score"] == 100 and action["completion_ready"]
    assert physical_completion(spec, result["actions"], require_lifecycle_ready=True)


def test_particle_count_follows_live_cup_pose_instead_of_world_bbox():
    counter = CupParticleCounter(region())
    pose = replace(snapshot().poses[0], xyz_m=(2., 3., 4.), quat_xyzw=(0., 0., 1., 0.))
    points = np.asarray([[2., 3., 4.05], [2.2, 3., 4.05], [2., 3., 3.99], [2., 3., 4.2]])
    assert counter.count(points, pose) == 1


@pytest.mark.asyncio
@pytest.mark.parametrize("mismatch", ["run_id", "generation", "sim_tick", "sim_time_s"])
async def test_particle_pose_join_refuses_each_foreign_stamp(mismatch):
    original = snapshot()

    class Source:
        async def snapshot(self):
            return original

    frame = render_frame(original, [[0., 0., .05]])
    setattr(frame, mismatch, "foreign" if mismatch == "run_id" else 2)
    capture, subscription = capture_service([frame])
    source = CoffeeSnapshotSource(Source(), capture, [atom()])
    result = await source.snapshot()
    assert result.joints == original.joints
    assert result.fluid_containments[0].contained_particles is None
    assert result.fluid_containments[0].error
    source.close()
    assert subscription.closed


@pytest.mark.asyncio
async def test_particle_pose_join_records_exact_native_buffer_digest_and_roundtrips():
    original = snapshot()

    class Source:
        async def snapshot(self):
            return original

    positions = np.asarray([[0., 0., .05], [4., 4., 4.]], dtype="<f4")
    capture, _ = capture_service([render_frame(original, positions)])
    result = await CoffeeSnapshotSource(Source(), capture, [atom()]).snapshot()
    fact = result.fluid_containments[0]
    assert fact.contained_particles == 1 and fact.particle_count == 2
    assert fact.positions_sha256 == hashlib.sha256(positions.tobytes()).hexdigest()
    assert decode_snapshot(encode_snapshot(result)) == result
    old = replace(original, fluid_containments=())
    assert "fluid_containments" not in json.loads(encode_snapshot(old))
    assert decode_snapshot(encode_snapshot(old)) == old


def test_non_capture_ticks_do_not_erase_plateau_but_a_missing_measured_interval_does():
    detector = CoffeeDetector(atom(), catalog())
    detector.update(snapshot())
    detector.update(snapshot(.1, press=.0003))
    detector.update(snapshot(.2, press=.0003, count=8))
    for tick in range(13, 73):
        t = tick/60
        result = detector.update(snapshot(t, press=.0003, count=8,
                                 fluid_error=None if tick % 6 == 0 else PARTICLE_SAMPLE_NOT_DUE))
    assert result["completion_ready"] and result["no_growth_elapsed_s"] == pytest.approx(1.)
    pending = detector.update(snapshot(73/60, press=.0003, fluid_error=PARTICLE_SAMPLE_NOT_DUE))
    assert pending["contained_particles"] is None
    assert pending["last_observed_contained_particles"] == 8
    assert pending["last_observed_fluid_sim_time_s"] == 1.2
    result = detector.update(snapshot(1.3, press=.0003, fluid_error="buffer_unavailable"))
    assert not result["completion_ready"]
    result = detector.update(snapshot(1.4, press=.0003, count=8))
    assert not result["completion_ready"] and result["no_growth_elapsed_s"] == 0.


@pytest.mark.asyncio
async def test_real_public_capture_subscription_is_independent_from_record_and_closes():
    from fastsim.runtime.render_state import (
        ParticleFluidRenderState, RenderStateCaptureService, RenderStateHub, RigidRenderState,
    )

    original = snapshot(.1)

    class Source:
        async def snapshot(self):
            return original

    hub = RenderStateHub("run", physics_hz=60.)
    service = RenderStateCaptureService(hub.subscribe, lambda: hub.subscriber_count, lambda: hub.last_sequence)
    record_subscription = service.subscribe(capacity=8, rate_hz=10.)
    source = CoffeeSnapshotSource(Source(), service, [atom()])
    assert service.subscriber_count == 2
    buffer = np.asarray([[0., 0., .05], [4., 4., 4.]], dtype="<f4").tobytes()
    frame = hub.publish(previous_sim_tick=0, generation=1, sim_tick=6, sim_time_s=.1,
        articulations=(), rigids=(RigidRenderState("objects.cup", (0., 0., 0.), (0., 0., 0., 1.),
                                                  (0., 0., 0.), (0., 0., 0.)),),
        particle_fluids=(ParticleFluidRenderState("fluids.coffee", 2, buffer),))
    result = await source.snapshot()
    assert result.fluid_containments[0].contained_particles == 1
    assert result.fluid_containments[0].positions_sha256 == hashlib.sha256(buffer).hexdigest()
    assert record_subscription.get(timeout=0.) is frame
    source.close()
    source.close()
    assert service.subscriber_count == 1 and not record_subscription.closed
    record_subscription.close()


@pytest.mark.asyncio
@pytest.mark.parametrize("missing", ["cup", "fluid"])
async def test_missing_capture_entity_is_unavailable_instead_of_zero(missing):
    original = snapshot()

    class Source:
        async def snapshot(self):
            return original

    frame = render_frame(original, [[0., 0., .05]])
    if missing == "cup":
        frame.rigids = ()
    else:
        frame.particle_fluids = ()
    capture, _ = capture_service([frame])
    result = await CoffeeSnapshotSource(Source(), capture, [atom()]).snapshot()
    assert result.fluid_containments[0].error
    assert result.fluid_containments[0].contained_particles is None


@pytest.mark.asyncio
async def test_observer_cleanup_closes_own_capture_even_if_terminal_sample_fails(tmp_path):
    observer = AtomicEvaluationObserver(dict(output_directory=str(tmp_path)))
    calls = []
    observer.source = SimpleNamespace(close=lambda: calls.append("closed"))

    async def sample(**_):
        raise RuntimeError("terminal fault")

    observer._sample = sample
    with pytest.raises(RuntimeError, match="terminal fault"):
        await observer.stop(None)
    assert calls == ["closed"]


def test_reject_missing_geometry_or_modified_geometry_or_invalid_growth_config():
    a = atom()
    a["cup_region"]["inner_polygon_xy_m"][0][0] = -.2
    with pytest.raises(ValueError, match="checksum"):
        validate_atom(a)
    a = atom()
    a["min_growth_particles"] = True
    with pytest.raises(ValueError, match="exact integer"):
        validate_atom(a)


def pinned_region():
    result = region()
    result.pop("geometry_sha256")
    result["provenance"] = dict(model_sha256="a" * 64, run_scale=[1., 1., 1.],
        composed_layers=[dict(uri="asset://cup.usda", sha256="b" * 64)])
    expected_payload = deepcopy(result)
    del expected_payload["provenance"]["composed_layers"][0]["uri"]
    result["geometry_sha256"] = content_digest(expected_payload)
    return result


def test_cup_hash_preserves_content_identity_across_location_and_core_numeric_forms():
    from fastsim.plan import canonical_json, freeze, thaw

    original = pinned_region()
    transformed = deepcopy(original)
    transformed["provenance"]["composed_layers"][0]["uri"] = "/other-machine/cache/cup.usda"
    transformed = json.loads(canonical_json(freeze(transformed)))
    assert type(transformed["local_to_region_rotation"][0][0]) is int
    assert type(original["local_to_region_rotation"][0][0]) is float
    validate_cup_region(transformed)
    assert _digest({k: v for k, v in thaw(freeze(transformed)).items()
                    if k != "geometry_sha256"}) == original["geometry_sha256"]


@pytest.mark.parametrize("alter", ["geometry", "model_sha", "layer_sha", "run_scale"])
def test_cup_hash_still_rejects_each_modified_physical_content(alter):
    value = pinned_region()
    if alter == "geometry":
        value["support_grid"]["values_z_m"][0][0] = .001
    elif alter == "model_sha":
        value["provenance"]["model_sha256"] = "c" * 64
    elif alter == "layer_sha":
        value["provenance"]["composed_layers"][0]["sha256"] = "c" * 64
    else:
        value["provenance"]["run_scale"][0] = 1.01
    with pytest.raises(ValueError, match="checksum"):
        validate_cup_region(value)


@pytest.mark.parametrize("bad_sha", [None, "", "b" * 63, "g" * 64])
def test_relocatable_cup_layer_requires_its_pinned_content_hash(bad_sha):
    value = pinned_region()
    value["provenance"]["composed_layers"][0]["sha256"] = bad_sha
    with pytest.raises(ValueError, match="SHA-256 content identity"):
        validate_cup_region(value)


def test_cup_geometry_survives_real_core_asset_binding_and_execution_plan_roundtrip(tmp_path, monkeypatch):
    from fastsim.config import load_config_file, load_project
    from fastsim.integrations.data_service.client import bind_assets
    from fastsim_plugin_mission.blueprint.model import thaw_value

    monkeypatch.setenv("FASTSIM_ASSETS_CACHE", str(tmp_path / "core-cache"))
    library = tmp_path / "assets"
    library.mkdir()
    (library / "cup.usda").write_text("#usda 1.0\n")
    package_src = Path(__file__).resolve().parents[2] / "src"
    project = tmp_path / "project.yaml"
    project.write_text(yaml.safe_dump(dict(
        schema="fastsim-project/1", installed_packages=False, offline=True,
        cache_dir=str(tmp_path / "compiler-cache"),
        trusted_roots=[str(tmp_path), str(package_src)],
        registries=[dict(name="mission-test", path=str(
            package_src / "fastsim_plugin_mission/catalog/index.yaml"))],
    )))
    a = atom()
    a["cup_region"] = pinned_region()
    source = tmp_path / "run.yaml"
    source.write_text(yaml.safe_dump(dict(
        schema="fastsim/2", name="cup-location-roundtrip", backend="isaaclab",
        scenario=dict(scene={}, behavior={}),
        plugins=dict(mission_evaluation=dict(use="plugin://fastsim/mission-evaluation@0.1.34",
            config=dict(atomic_evaluation=dict(output_directory=str(tmp_path / "output"),
                specification=dict(atoms=[a]))))),
    )))
    before = source.read_bytes()
    bound, bound_project, _report = bind_assets(source, service_url=None,
        asset_library=str(library), project_file=project)
    bound_document = load_config_file(bound).data
    bound_region = bound_document["plugins"]["mission_evaluation"]["config"][
        "atomic_evaluation"]["specification"]["atoms"][0]["cup_region"]
    assert bound_region["provenance"]["composed_layers"][0]["uri"] == str(library / "cup.usda")
    validate_cup_region(bound_region)
    plan = load_project(bound, project_file=bound_project).compiler().compile_file(bound).execution_plan
    locked = plan.plugins["mission_evaluation"]["config"]["atomic_evaluation"]
    prepared_atom = thaw_value(locked)["specification"]["atoms"][0]
    assert validate_atom(prepared_atom)["cup_region"]["geometry_sha256"] == a["cup_region"]["geometry_sha256"]
    assert CupParticleCounter(prepared_atom["cup_region"]).count(
        np.asarray([[0., 0., .05], [1., 1., 1.]]), snapshot().poses[0]) == 1
    assert source.read_bytes() == before


@pytest.mark.parametrize("direction", [True, False, 0, 2, -2, 1., -1., "+1"])
def test_press_direction_requires_exact_signed_integer(direction):
    with pytest.raises(ValueError, match="press_direction"):
        validate_atom(dict(atom(), press_direction=direction))


@pytest.mark.parametrize("direction", [-1, 1])
def test_button_uses_declared_physical_press_direction_and_rejects_opposite_excursion(direction):
    detector = CoffeeDetector(dict(atom(), press_direction=direction), catalog())
    detector.update(snapshot())
    wrong = detector.update(snapshot(.1, press=-direction*.0004))
    assert wrong["passed"] is False and wrong["peak_displacement_m"] == 0.
    right = detector.update(snapshot(.2, press=direction*.0003))
    assert right["passed"] is True
    assert right["press_direction"] == direction


def test_generic_button_still_requires_its_original_rebound():
    a = dict(atom(), kind="button", rebound_threshold_m=.00005)
    spec = dict(sample_id="sample", expected_duration_s=.3, parser="test", atoms=[a], provenance={})
    engine = AtomicEvaluator(spec, catalog())
    engine.update(snapshot())
    point = engine.update(snapshot(.1, press=.0003))
    assert point["actions"]["coffee"]["status"] == "pending"
    point = engine.update(snapshot(.2, press=.0002))
    assert point["actions"]["coffee"]["status"] == "completed"


def test_observer_does_not_terminate_on_button_score_before_fluid_plateau(tmp_path):
    spec = dict(sample_id="sample", expected_duration_s=2., atoms=[atom()])
    observer = AtomicEvaluationObserver(dict(output_directory=str(tmp_path), specification=spec))
    requests = []
    observer.lifecycle = SimpleNamespace(request_completion=lambda r: requests.append(r) or {})
    observer.lifecycle_document = {}
    action = dict(kind="coffee", status="completed", validity="valid", score=100., completion_ready=False)
    point = dict(validity="valid", actions={"coffee": action})
    observer._complete_at_deadline(snapshot(.1).evidence, point)
    assert not requests and not observer.completion_requested
    action["completion_ready"] = True
    observer._complete_at_deadline(snapshot(1.2).evidence, point)
    assert len(requests) == 1 and observer.completion_requested
    assert requests[0].reason_code == "EVALUATION_TASKS_COMPLETED"
