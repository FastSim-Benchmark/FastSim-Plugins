"""Declared source groups partition final commands without changing execution."""
from copy import deepcopy
from pathlib import Path

import numpy as np
import pytest
import yaml

from fastsim_plugin_mission.evaluation import rpl_runtime
from fastsim_plugin_mission.evaluation.artifacts import sha256
from fastsim_plugin_mission.evaluation.model_backends.rpl_hybrid import G2_TARGET_JOINTS, _split_target_settings
from test_rpl_runtime import prepare, setup
from test_rpl_hybrid_hold_left import rig


GROUPS = {side: dict(arm=side + "_arm", gripper=side + "_gripper") for side in ("left", "right")}


def test_split_generation_uses_declared_groups_and_same_timing(setup):
    setup.cfg["rpl_runtime"]["joint_target_bindings"] = deepcopy(GROUPS)
    cfg = prepare(setup)
    folder = Path(cfg["rpl_runtime_resolved"]["directory"])
    service = yaml.safe_load((folder / "service.yaml").read_text())["config"]
    deployment = yaml.safe_load((folder / "deployment.yaml").read_text())
    targets = deployment["model_plugin"]["config"]["policy"]["config"]["targets"]
    assert set(targets) == {"left_arm", "left_gripper", "right_arm", "right_gripper"}
    for side in GROUPS:
        for part, group in GROUPS[side].items():
            assert targets[side + "_" + part]["resource_group"] == group
            assert targets[side + "_" + part]["binding_role"] == "robot"
    assert service["split_targets"] == GROUPS
    assert deployment["model_plugin"]["config"]["scheduling"]["horizon_frames"] == 2
    assert service["targets"] == dict(left="left", right="right")
    contract = yaml.safe_load((folder / "contract.json").read_text())
    assert contract["machine_binding"]["joint_target_bindings"] == GROUPS
    setup.cfg["rpl_runtime"]["joint_target_bindings"]["left"]["arm"] = "other"
    with pytest.raises(ValueError, match="existing output"):
        prepare(setup)


@pytest.mark.parametrize("value", [[], {}, {"left": GROUPS["left"]},
    dict(left=dict(arm="a", gripper="a"), right=GROUPS["right"]),
    dict(left=dict(arm="", gripper="g"), right=GROUPS["right"]),
    dict(left=dict(arm="a", gripper="g", other="x"), right=GROUPS["right"])])
def test_malformed_bindings_are_rejected_before_generation(setup, value):
    setup.cfg["rpl_runtime"]["joint_target_bindings"] = value
    with pytest.raises(ValueError, match="joint_target_bindings"):
        prepare(setup)
    with pytest.raises(ValueError, match="split_targets"):
        _split_target_settings(value)


def source_project(tmp_path, *, alter=None):
    semantics = dict(joints=[n for names in G2_TARGET_JOINTS.values() for n in names], groups={}, joint_units={})
    for side, names in G2_TARGET_JOINTS.items():
        semantics["groups"][side + "_arm"] = list(names[:-1])
        semantics["groups"][side + "_gripper"] = list(names[-1:])
        semantics["joint_units"].update(zip(names, ["rad"] * 7 + ["m"], strict=True))
    if alter:
        alter(semantics)
    model = tmp_path / "model.usda"
    model.write_text("#usda 1.0\n")
    manifest = tmp_path / "robot.yaml"
    manifest.write_text(yaml.safe_dump(dict(schema="fastsim-component/1", id="robot://test/g2", version="1.0.0",
        kind="robot", semantics=semantics, variants=dict(isaaclab=dict(resources=dict(
            model=dict(uri="model.usda", sha256=sha256(model))))))))
    index = tmp_path / "index.yaml"
    index.write_text(yaml.safe_dump(dict(schema="fastsim-registry-index/1", components={
        "robot://test/g2": dict(stable="1.0.0", releases={"1.0.0": dict(manifest="robot.yaml", sha256=sha256(manifest))})})))
    project = tmp_path / "project.yaml"
    project.write_text(yaml.safe_dump(dict(schema="fastsim-project/1", installed_packages=False, offline=True,
        cache_dir=str(tmp_path / "cache"), trusted_roots=[str(tmp_path)], registries=[dict(name="fixture", path=str(index))])))
    source = dict(schema="fastsim/2", name="arbitrary", backend="isaaclab", scenario=dict(
        scene=dict(robots=dict(g2=dict(use="robot://test/g2@1.0.0"))), behavior={}))
    path = tmp_path / "source.yaml"
    path.write_text(yaml.safe_dump(source))
    cfg = dict(rpl_runtime=dict(joint_target_bindings=GROUPS), model_plugin=dict(bindings=dict(robot="g2")))
    return source, project, path, cfg


def test_real_core_manifest_validates_split_order_units_and_records_selected_identity(tmp_path):
    source, project, path, cfg = source_project(tmp_path)
    before = path.read_bytes()
    receipt = rpl_runtime.validate_joint_target_bindings(source, project, cfg, source_path=path)
    assert receipt["entity_id"] == "robots.g2"
    assert receipt["component"] == "robot://test/g2" and receipt["version"] == "1.0.0"
    assert len(receipt["manifest_sha256"]) == 64
    assert receipt["targets"]["left"]["arm"]["joint_names"] == list(G2_TARGET_JOINTS["left"][:-1])
    assert path.read_bytes() == before


@pytest.mark.parametrize("alter", [
    lambda s: s["groups"].pop("left_arm"),
    lambda s: s["groups"]["left_arm"].reverse(),
    lambda s: s["groups"]["right_gripper"].append("op3_e_joint1"),
    lambda s: s["joint_units"].update(op3_e_joint1="rad"),
])
def test_source_missing_wrong_order_overlap_or_units_cannot_be_silently_adapted(tmp_path, alter):
    source, project, path, cfg = source_project(tmp_path, alter=alter)
    with pytest.raises(ValueError, match="axis order/units"):
        rpl_runtime.validate_joint_target_bindings(source, project, cfg, source_path=path)


@pytest.mark.parametrize("hold_left", [False, True])
def test_split_real_sdk_actions_equal_unsplit_bit_for_bit_across_chunks_and_reset(rig, hold_left):
    default, split = rig(hold_left), rig(hold_left)
    split.backend.split_targets = deepcopy(GROUPS)
    for tick in range(2, 72, 2):
        a = default.backend.infer(default.observation(tick=tick))
        b = split.backend.infer(split.observation(tick=tick))
        assert len(a.tracks) == 2 and len(b.tracks) == 4
        for side, offset in (("left", 0), ("right", 2)):
            original = a.tracks[offset // 2]
            arm, grip = b.tracks[offset:offset + 2]
            np.testing.assert_array_equal(np.column_stack((arm.values, grip.values)), original.values)
            assert (arm.target, grip.target) == (side + "_arm", side + "_gripper")
            assert arm.units == ("rad",) * 7 and grip.units == ("m",)
            assert arm.step_duration_s == grip.step_duration_s == original.step_duration_s
        log = split.log[-1]
        assert [f["target"] for f in log["joint_actions"]] == [track.target for track in b.tracks]
        for fact, track in zip(log["joint_actions"], b.tracks, strict=True):
            np.testing.assert_array_equal(fact["submitted_positions"], track.values)
        np.testing.assert_array_equal(log["state"], default.log[-1]["state"])
    split.backend.reset()
    split.q[split.names["left"][0]] = .7
    value = split.backend.infer(split.observation("new", 2))
    if hold_left:
        assert value.tracks[0].values[0, 0] == .7
