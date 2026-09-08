#!/usr/bin/env python3
"""Validate and render G2 collision spheres for every modeled movable axis.

This is a CUDA acceptance witness, not a unit-test replacement.  It runs all
seven production G2 profiles in an empty collision world.  Each active axis is
perturbed through JointState and each non-carrier locked axis is perturbed by
rebuilding the cuRobo model.  Dynamic lock cases are also compared with a cold
model using the same values.  The witness writes seven collision-sphere contact
sheets plus a machine-readable manifest.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Any
from xml.etree import ElementTree

from fastsim_plugin_mission.robot_configuration import compile_solver_assets
from fastsim_plugin_mission.task.unisolver.arm.types import FkRequest
from fastsim_plugin_mission.task.unisolver.backends.curobo.alignment import (
    AlignmentBatch,
    AlignmentIdentity,
    AlignmentSample,
    CuroboAlignmentFacts,
    LinkPoseFact,
    SimulationAlignmentFacts,
    WorldCollisionSphere,
    WorldPose,
    alignment_render_data,
    evaluate_alignment,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.backend import CuroboBackend
from fastsim_plugin_mission.task.unisolver.backends.curobo.capture import (
    solver_joint_state_sha256,
)
from fastsim_plugin_mission.task.unisolver.backends.curobo.config import CuroboConfig
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.models import JointState

_CARRIER_JOINTS = (
    "joint_mobile_forward",
    "joint_mobile_side",
    "joint_mobile_yaw",
)
_MODEL_EXCLUDED_JOINTS = (
    "idx111_chassis_lwheel_front_joint1",
    "idx112_chassis_lwheel_front_joint2",
    "idx121_chassis_lwheel_rear_joint1",
    "idx122_chassis_lwheel_rear_joint2",
    "idx131_chassis_rwheel_front_joint1",
    "idx132_chassis_rwheel_front_joint2",
    "idx141_chassis_rwheel_rear_joint1",
    "idx142_chassis_rwheel_rear_joint2",
)


@dataclass(frozen=True, slots=True)
class _ProfileExpectation:
    locked_overlay: dict[str, float]
    active_case_count: int
    locked_case_count: int
    reachable_independent_count: int
    tool_frame: str
    has_attached_object_slot: bool
    active_carrier_joint_ids: tuple[str, ...] = ()
    locked_carrier_joint_ids: tuple[str, ...] = ()

    @property
    def modeled_case_count(self) -> int:
        return self.active_case_count + self.locked_case_count


_PROFILE_EXPECTATIONS = {
    "base_navigation": _ProfileExpectation(
        locked_overlay={},
        active_case_count=3,
        locked_case_count=24,
        reachable_independent_count=35,
        tool_frame="mobile_base_link",
        has_attached_object_slot=False,
        active_carrier_joint_ids=_CARRIER_JOINTS,
    ),
    "mobile_manipulation_left": _ProfileExpectation(
        locked_overlay={},
        active_case_count=10,
        locked_case_count=17,
        reachable_independent_count=35,
        tool_frame="left_gripper_center",
        has_attached_object_slot=True,
        active_carrier_joint_ids=_CARRIER_JOINTS,
    ),
    "mobile_manipulation_right": _ProfileExpectation(
        locked_overlay={},
        active_case_count=10,
        locked_case_count=17,
        reachable_independent_count=35,
        tool_frame="right_gripper_center",
        has_attached_object_slot=True,
        active_carrier_joint_ids=_CARRIER_JOINTS,
    ),
    "split_left": _ProfileExpectation(
        locked_overlay={},
        active_case_count=8,
        locked_case_count=16,
        reachable_independent_count=32,
        tool_frame="left_gripper_center",
        has_attached_object_slot=True,
    ),
    "split_right": _ProfileExpectation(
        locked_overlay={},
        active_case_count=8,
        locked_case_count=16,
        reachable_independent_count=32,
        tool_frame="right_gripper_center",
        has_attached_object_slot=True,
    ),
    "whole_body_left": _ProfileExpectation(
        locked_overlay={
            **{name: 0.0 for name in _CARRIER_JOINTS},
            "idx31_gripper_l_inner_joint1": -0.7,
        },
        active_case_count=12,
        locked_case_count=12,
        reachable_independent_count=35,
        tool_frame="left_gripper_center",
        has_attached_object_slot=True,
        locked_carrier_joint_ids=_CARRIER_JOINTS,
    ),
    "whole_body_right": _ProfileExpectation(
        locked_overlay={
            **{name: 0.0 for name in _CARRIER_JOINTS},
            "idx71_gripper_r_inner_joint1": -0.7,
        },
        active_case_count=12,
        locked_case_count=12,
        reachable_independent_count=35,
        tool_frame="right_gripper_center",
        has_attached_object_slot=True,
        locked_carrier_joint_ids=_CARRIER_JOINTS,
    ),
}

_EXPECTED_CASE_COUNT = 177
_EXPECTED_ACTIVE_CASE_COUNT = 63
_EXPECTED_LOCKED_CASE_COUNT = 114


@dataclass(frozen=True, slots=True)
class _RenderedCase:
    joint_id: str
    axis_role: str
    perturbed_position: float
    spheres: tuple[Any, ...]
    moved_sphere_ids: tuple[str, ...]
    max_center_delta_m: float


def _sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _joint_limits(path: str | Path) -> dict[str, tuple[float, float]]:
    root = ElementTree.parse(path).getroot()
    result: dict[str, tuple[float, float]] = {}
    for joint in root.findall("joint"):
        limit = joint.find("limit")
        if limit is None or "lower" not in limit.attrib or "upper" not in limit.attrib:
            continue
        result[joint.attrib["name"]] = (
            float(limit.attrib["lower"]),
            float(limit.attrib["upper"]),
        )
    return result


def _reachable_independent_movable_joint_ids(
    path: str | Path,
    root_link: str,
) -> set[str]:
    root = ElementTree.parse(path).getroot()
    children: dict[str, list[ElementTree.Element]] = {}
    for joint in root.findall("joint"):
        parent = joint.find("parent")
        if parent is None or "link" not in parent.attrib:
            raise AssertionError(f"URDF joint {joint.attrib.get('name')!r} has no parent link")
        children.setdefault(parent.attrib["link"], []).append(joint)

    result: set[str] = set()
    pending = [root_link]
    visited_links: set[str] = set()
    while pending:
        parent_link = pending.pop()
        if parent_link in visited_links:
            continue
        visited_links.add(parent_link)
        for joint in children.get(parent_link, ()):
            child = joint.find("child")
            if child is None or "link" not in child.attrib:
                raise AssertionError(f"URDF joint {joint.attrib.get('name')!r} has no child link")
            pending.append(child.attrib["link"])
            if joint.attrib.get("type") != "fixed" and joint.find("mimic") is None:
                result.add(joint.attrib["name"])
    return result


def _perturb(
    joint_id: str,
    value: float,
    limits: dict[str, tuple[float, float]],
) -> float:
    lower, upper = limits[joint_id]
    down_margin = value - lower
    up_margin = upper - value
    direction, available = (1.0, up_margin) if up_margin >= down_margin else (-1.0, down_margin)
    delta = min(0.1, 0.5 * available)
    if delta < 1.0e-3:
        raise AssertionError(f"no meaningful legal perturbation for {joint_id}: value={value}, limits={(lower, upper)}")
    candidate = value + direction * delta
    if not lower < candidate < upper:
        raise AssertionError(f"perturbation escaped limits for {joint_id}")
    return candidate


def _active_state(backend: CuroboBackend) -> JointState:
    cspace = backend.robot_config["robot_cfg"]["kinematics"]["cspace"]
    declared = dict(
        zip(
            cspace["joint_names"],
            cspace["default_joint_position"],
            strict=True,
        )
    )
    names = backend.plannable_joint_names
    return JointState(
        "g2",
        FrameId.world(),
        names,
        tuple(float(declared[name]) for name in names),
    )


def _empty_scene_render(
    backend: CuroboBackend,
    state: JointState,
    spheres: tuple[Any, ...],
    *,
    sample_id: str,
) -> tuple[bool, int]:
    source = backend.robot_alignment_source
    identity = AlignmentIdentity(
        "frame.world",
        source.model_sha256,
        source.joint_layout_sha256,
    )
    link_ids = tuple(sorted({item.link_id for item in source.sphere_templates}))
    fk = backend.solve_fk(FkRequest(state, link_ids))
    link_facts = tuple(
        LinkPoseFact(
            link_id,
            WorldPose(fk.link_poses[link_id].position, fk.link_poses[link_id].quaternion),
        )
        for link_id in link_ids
    )
    joint_digest = solver_joint_state_sha256(
        state.robot_id,
        state.joint_names,
        state.position,
    )
    root = WorldPose((0.0, 0.0, 0.0))
    simulation = SimulationAlignmentFacts(
        identity,
        joint_digest,
        root,
        link_facts,
        source.sphere_templates,
        (),
        (),
    )
    curobo = CuroboAlignmentFacts(
        identity,
        joint_digest,
        root,
        link_facts,
        tuple(
            WorldCollisionSphere(
                item.sphere_id,
                item.link_id,
                item.center,
                item.radius,
            )
            for item in spheres
        ),
        (),
        (),
        (),
    )
    sample = AlignmentSample(sample_id, simulation, curobo)
    report = evaluate_alignment(AlignmentBatch((sample,)))
    render = alignment_render_data(sample)
    sphere_layer = next(layer for layer in render.layers if layer.layer == "curobo_alignment.curobo_spheres")
    return report.accepted, len(sphere_layer.segments_world_m)


def _draw_profile(
    output_path: Path,
    profile: str,
    baseline_spheres: tuple[Any, ...],
    cases: tuple[_RenderedCase, ...],
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    from matplotlib import pyplot as plt
    from matplotlib.patches import Circle

    columns = 4
    rows = math.ceil(len(cases) / columns)
    figure, axes = plt.subplots(rows, columns, figsize=(20, 4.6 * rows), squeeze=False)
    baseline_by_id = {item.sphere_id: item for item in baseline_spheres}
    x_min = min(item.center[0] - item.radius for item in baseline_spheres)
    x_max = max(item.center[0] + item.radius for item in baseline_spheres)
    z_min = min(item.center[2] - item.radius for item in baseline_spheres)
    z_max = max(item.center[2] + item.radius for item in baseline_spheres)
    padding = 0.08
    moved_color = "#d62728"
    for axis, case in zip((item for row in axes for item in row), cases, strict=False):
        candidate_by_id = {item.sphere_id: item for item in case.spheres}
        for sphere in baseline_spheres:
            axis.add_patch(
                Circle(
                    (sphere.center[0], sphere.center[2]),
                    sphere.radius,
                    fill=False,
                    edgecolor="#7f7f7f",
                    linewidth=0.35,
                    alpha=0.35,
                )
            )
        for sphere in case.spheres:
            axis.add_patch(
                Circle(
                    (sphere.center[0], sphere.center[2]),
                    sphere.radius,
                    fill=False,
                    edgecolor="#ff7f0e",
                    linewidth=0.55,
                    alpha=0.7,
                )
            )
        for sphere_id in case.moved_sphere_ids:
            before = baseline_by_id[sphere_id]
            after = candidate_by_id[sphere_id]
            axis.plot(
                (before.center[0], after.center[0]),
                (before.center[2], after.center[2]),
                color=moved_color,
                linewidth=0.7,
                alpha=0.8,
            )
        axis.set_xlim(x_min - padding, x_max + padding)
        axis.set_ylim(z_min - padding, z_max + padding)
        axis.set_aspect("equal", adjustable="box")
        axis.grid(alpha=0.15, linewidth=0.4)
        axis.set_title(
            f"[{case.axis_role}] {case.joint_id}\nq={case.perturbed_position:.4f}, "
            f"moved={len(case.moved_sphere_ids)}, max={case.max_center_delta_m * 1000:.2f} mm",
            fontsize=8,
        )
        axis.set_xlabel("x [m]", fontsize=7)
        axis.set_ylabel("z [m]", fontsize=7)
        axis.tick_params(labelsize=6)
    for axis in tuple(item for row in axes for item in row)[len(cases) :]:
        axis.axis("off")
    figure.suptitle(
        f"G2 {profile}: every modeled movable axis in an empty scene\n"
        "gray=baseline, orange=perturbed modeled-axis pose, red=center displacement",
        fontsize=14,
    )
    figure.tight_layout(rect=(0.0, 0.0, 1.0, 0.96))
    figure.savefig(output_path, dpi=160)
    plt.close(figure)


def _validate_profile(
    g2_root: Path,
    output_dir: Path,
    profile: str,
    expectation: _ProfileExpectation,
    *,
    device: str,
) -> tuple[list[dict[str, object]], dict[str, object]]:
    compiled = compile_solver_assets({
        "robot": str(g2_root / "configs/robot.yaml"),
        "solver": str(g2_root / "configs/solvers/curobo.yaml"),
        "profile": f"{g2_root / 'configs/profiles.yaml'}#{profile}",
    })
    common = {
        **compiled.config,
        "warmup": False,
        "world_filter_link": None,
        "joint_velocity_limits": {
            name: limit for name, limit in compiled.config["joint_velocity_limits"].items()
            if name not in expectation.locked_overlay
        },
        "device": device,
        "publish_model_descriptor": True,
        "use_cuda_graph": False,
    }
    backend = CuroboBackend(
        CuroboConfig(
            **common,
            locked_joints=expectation.locked_overlay,
        )
    )
    records: list[dict[str, object]] = []
    rendered_cases: list[_RenderedCase] = []
    try:
        baseline_state = _active_state(backend)
        baseline_active = dict(
            zip(
                baseline_state.joint_names,
                baseline_state.position,
                strict=True,
            )
        )
        baseline_locks = dict(backend.locked_joint_positions)
        baseline_spheres = backend.compute_collision_spheres(FkRequest(baseline_state))
        baseline_by_id = {item.sphere_id: item for item in baseline_spheres}
        limits = _joint_limits(
            backend.robot_config["robot_cfg"]["kinematics"]["urdf_path"],
        )
        reachable_independent = _reachable_independent_movable_joint_ids(
            backend.robot_config["robot_cfg"]["kinematics"]["urdf_path"],
            backend.robot_alignment_source.root_link,
        )
        active_carrier_ids = set(_CARRIER_JOINTS) & set(baseline_active)
        locked_carrier_ids = set(_CARRIER_JOINTS) & set(baseline_locks)
        active_ids = set(baseline_active)
        noncarrier_lock_ids = set(baseline_locks) - locked_carrier_ids
        modeled_ids = active_ids | noncarrier_lock_ids
        if active_ids & noncarrier_lock_ids:
            raise AssertionError(f"{profile} has axes declared both active and locked")
        if active_carrier_ids != set(expectation.active_carrier_joint_ids):
            raise AssertionError(
                f"{profile} active carrier mismatch: "
                f"expected={expectation.active_carrier_joint_ids!r}, "
                f"actual={tuple(sorted(active_carrier_ids))!r}"
            )
        if locked_carrier_ids != set(expectation.locked_carrier_joint_ids):
            raise AssertionError(
                f"{profile} locked carrier mismatch: "
                f"expected={expectation.locked_carrier_joint_ids!r}, "
                f"actual={tuple(sorted(locked_carrier_ids))!r}"
            )
        if modeled_ids & set(_MODEL_EXCLUDED_JOINTS):
            raise AssertionError(f"{profile} unexpectedly models an excluded wheel axis")
        model_excluded_ids = reachable_independent - modeled_ids - locked_carrier_ids
        if model_excluded_ids != set(_MODEL_EXCLUDED_JOINTS):
            raise AssertionError(
                f"{profile} model-excluded axes mismatch: "
                f"expected={_MODEL_EXCLUDED_JOINTS!r}, "
                f"actual={tuple(sorted(model_excluded_ids))!r}"
            )
        classified_ids = modeled_ids | locked_carrier_ids | model_excluded_ids
        if classified_ids != reachable_independent:
            raise AssertionError(
                f"{profile} independent-joint coverage is incomplete: "
                f"unclassified={tuple(sorted(reachable_independent - classified_ids))!r}, "
                f"unreachable_or_extra={tuple(sorted(classified_ids - reachable_independent))!r}"
            )
        if len(reachable_independent) != expectation.reachable_independent_count:
            raise AssertionError(
                f"{profile} expected {expectation.reachable_independent_count} reachable "
                f"independent axes, got {len(reachable_independent)}"
            )
        actual_counts = (len(active_ids), len(noncarrier_lock_ids), len(modeled_ids))
        expected_counts = (
            expectation.active_case_count,
            expectation.locked_case_count,
            expectation.modeled_case_count,
        )
        if actual_counts != expected_counts:
            raise AssertionError(
                f"{profile} modeled-axis counts mismatch: expected "
                f"{expected_counts[2]} ({expected_counts[0]} active + "
                f"{expected_counts[1]} locked), got {actual_counts[2]} "
                f"({actual_counts[0]} active + {actual_counts[1]} locked)"
            )
        if any(baseline_locks[name] != 0.0 for name in locked_carrier_ids):
            raise AssertionError(f"{profile} carrier overlay is not exact zero")
        tool_frames = tuple(backend.robot_config["robot_cfg"]["kinematics"]["tool_frames"])
        expected_tool_frames = (expectation.tool_frame,) + (
            ("attached_object",) if expectation.has_attached_object_slot else ()
        )
        if tool_frames != expected_tool_frames:
            raise AssertionError(
                f"{profile} tool frames mismatch: expected {expected_tool_frames!r}, got {tool_frames!r}"
            )
        collision_link_names = tuple(backend.robot_config["robot_cfg"]["kinematics"]["collision_link_names"])
        has_attached_object_slot = "attached_object" in collision_link_names
        if has_attached_object_slot is not expectation.has_attached_object_slot:
            raise AssertionError(
                f"{profile} attached-object slot mismatch: expected "
                f"{expectation.has_attached_object_slot}, got {has_attached_object_slot}"
            )
        baseline_layout_sha256 = backend.robot_alignment_source.joint_layout_sha256
        baseline_sphere_ids = tuple(item.sphere_id for item in baseline_spheres)

        def record_case(
            *,
            joint_id: str,
            axis_role: str,
            update_path: str,
            baseline_position: float,
            perturbed_position: float,
            state: JointState,
            actual: tuple[Any, ...],
            cold_center_error: float | None,
            cold_radius_error: float | None,
        ) -> None:
            if backend.robot_alignment_source.joint_layout_sha256 != baseline_layout_sha256:
                raise AssertionError(f"{profile}:{joint_id} changed the active joint layout")
            if any(backend.locked_joints[name] != 0.0 for name in locked_carrier_ids):
                raise AssertionError(f"{profile}:{joint_id} changed the frozen carrier")
            actual_by_id = {item.sphere_id: item for item in actual}
            if len(actual) != 154 or tuple(item.sphere_id for item in actual) != baseline_sphere_ids:
                raise AssertionError(f"{profile}:{joint_id} changed the authored sphere layout")
            baseline_radius_error = max(abs(item.radius - baseline_by_id[item.sphere_id].radius) for item in actual)
            if baseline_radius_error > 1.0e-9:
                raise AssertionError(f"{profile}:{joint_id} changed an authored sphere radius")
            center_deltas = {
                sphere_id: math.dist(item.center, baseline_by_id[sphere_id].center)
                for sphere_id, item in actual_by_id.items()
            }
            moved_ids = tuple(sorted(name for name, delta in center_deltas.items() if delta > 1.0e-5))
            max_delta = max(center_deltas.values())
            if not moved_ids or max_delta <= 1.0e-3:
                raise AssertionError(f"{profile}:{joint_id} did not move collision geometry")
            accepted, sphere_segments = _empty_scene_render(
                backend,
                state,
                actual,
                sample_id=f"g2-{profile}-{axis_role}-{joint_id}",
            )
            if not accepted or sphere_segments != 154 * 3 * 24:
                raise AssertionError(f"{profile}:{joint_id} failed empty-scene alignment rendering")
            records.append(
                {
                    "profile": profile,
                    "joint_id": joint_id,
                    "axis_role": axis_role,
                    "update_path": update_path,
                    "baseline_position": baseline_position,
                    "perturbed_position": perturbed_position,
                    "frozen_carrier_positions": {
                        name: baseline_locks[name] for name in _CARRIER_JOINTS if name in locked_carrier_ids
                    },
                    "model_sha256": backend.arm_model_descriptor.model_sha256,
                    "joint_layout_sha256": backend.robot_alignment_source.joint_layout_sha256,
                    "sphere_count": len(actual),
                    "sphere_radius_layout_max_error_m": baseline_radius_error,
                    "moved_sphere_count": len(moved_ids),
                    "max_center_delta_m": max_delta,
                    "cold_model_max_center_error_m": cold_center_error,
                    "cold_model_max_radius_error_m": cold_radius_error,
                    "empty_scene": True,
                    "alignment": "accepted",
                    "sphere_wireframe_segment_count": sphere_segments,
                }
            )
            rendered_cases.append(
                _RenderedCase(
                    joint_id,
                    axis_role,
                    perturbed_position,
                    actual,
                    moved_ids,
                    max_delta,
                )
            )

        for joint_id in sorted(active_ids):
            perturbed = _perturb(joint_id, baseline_active[joint_id], limits)
            position = tuple(
                perturbed if name == joint_id else value
                for name, value in zip(
                    baseline_state.joint_names,
                    baseline_state.position,
                    strict=True,
                )
            )
            state = JointState(
                baseline_state.robot_id,
                baseline_state.frame_id,
                baseline_state.joint_names,
                position,
            )
            if dict(backend.locked_joint_positions) != baseline_locks:
                raise AssertionError(f"{profile}:{joint_id} active update changed locked values")
            actual = backend.compute_collision_spheres(FkRequest(state))
            record_case(
                joint_id=joint_id,
                axis_role="active",
                update_path="joint_state",
                baseline_position=baseline_active[joint_id],
                perturbed_position=perturbed,
                state=state,
                actual=actual,
                cold_center_error=None,
                cold_radius_error=None,
            )

        for joint_id in sorted(noncarrier_lock_ids):
            perturbed = _perturb(joint_id, baseline_locks[joint_id], limits)
            updated = dict(baseline_locks)
            updated[joint_id] = perturbed
            canonical = tuple(sorted(updated.items()))
            if not backend.apply_locked_joint_positions(canonical):
                raise AssertionError(f"{profile}:{joint_id} did not rebuild its model epoch")
            if backend.locked_joint_positions != canonical:
                raise AssertionError(f"{profile}:{joint_id} did not retain the perturbed lock state")

            actual = backend.compute_collision_spheres(FkRequest(baseline_state))
            actual_by_id = {item.sphere_id: item for item in actual}
            reference = CuroboBackend(
                CuroboConfig(
                    **common,
                    locked_joints=updated,
                )
            )
            try:
                expected = {
                    item.sphere_id: item for item in reference.compute_collision_spheres(FkRequest(baseline_state))
                }
                cold_center_error = max(
                    math.dist(actual_by_id[name].center, expected[name].center) for name in actual_by_id
                )
                cold_radius_error = max(abs(actual_by_id[name].radius - expected[name].radius) for name in actual_by_id)
                if cold_center_error > 2.0e-6 or cold_radius_error > 1.0e-6:
                    raise AssertionError(f"{profile}:{joint_id} differs from a cold cuRobo model")
                if reference.arm_model_descriptor.model_sha256 != backend.arm_model_descriptor.model_sha256:
                    raise AssertionError(f"{profile}:{joint_id} model digest differs from cold load")
            finally:
                reference.close()
            record_case(
                joint_id=joint_id,
                axis_role="locked",
                update_path="apply_locked_joint_positions",
                baseline_position=baseline_locks[joint_id],
                perturbed_position=perturbed,
                state=baseline_state,
                actual=actual,
                cold_center_error=cold_center_error,
                cold_radius_error=cold_radius_error,
            )
    finally:
        backend.close()

    image_path = output_dir / f"g2-{profile}-modeled-joint-spheres.png"
    _draw_profile(
        image_path,
        profile,
        baseline_spheres,
        tuple(rendered_cases),
    )
    return records, {
        "profile": profile,
        "path": str(image_path.resolve()),
        "sha256": _sha256(image_path),
        "byte_size": image_path.stat().st_size,
        "case_count": len(rendered_cases),
        "active_case_count": sum(case.axis_role == "active" for case in rendered_cases),
        "locked_case_count": sum(case.axis_role == "locked" for case in rendered_cases),
        "expected_case_count": expectation.modeled_case_count,
        "expected_active_case_count": expectation.active_case_count,
        "expected_locked_case_count": expectation.locked_case_count,
        "reachable_independent_joint_count": expectation.reachable_independent_count,
        "active_carrier_joint_ids": expectation.active_carrier_joint_ids,
        "locked_carrier_joint_ids": expectation.locked_carrier_joint_ids,
        "end_effector_tool_frame": expectation.tool_frame,
        "resolved_tool_frames": expected_tool_frames,
        "has_attached_object_slot": expectation.has_attached_object_slot,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    g2_root_environment = os.environ.get("G2_TASK_READY_ROOT")
    parser.add_argument(
        "--g2-root",
        type=Path,
        default=Path(g2_root_environment) if g2_root_environment else None,
        help="G2 task-ready asset root (defaults to G2_TASK_READY_ROOT)",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("/tmp/fastsim-g2-modeled-joint-spheres"),
    )
    parser.add_argument("--device", choices=("cuda", "cpu"), default="cuda")
    args = parser.parse_args()
    if args.g2_root is None:
        parser.error("--g2-root is required when G2_TASK_READY_ROOT is unset")
    g2_root = args.g2_root.expanduser().resolve()
    output_dir = args.output_dir.expanduser().resolve()
    output_dir.mkdir(parents=True, exist_ok=True)

    all_records: list[dict[str, object]] = []
    artifacts: list[dict[str, object]] = []
    for profile, expectation in _PROFILE_EXPECTATIONS.items():
        records, artifact = _validate_profile(
            g2_root,
            output_dir,
            profile,
            expectation,
            device=args.device,
        )
        all_records.extend(records)
        artifacts.append(artifact)

    active_records = [record for record in all_records if record["axis_role"] == "active"]
    locked_records = [record for record in all_records if record["axis_role"] == "locked"]
    if len(all_records) != _EXPECTED_CASE_COUNT:
        raise AssertionError(f"expected {_EXPECTED_CASE_COUNT} modeled-axis cases, got {len(all_records)}")
    if len(active_records) != _EXPECTED_ACTIVE_CASE_COUNT:
        raise AssertionError(f"expected {_EXPECTED_ACTIVE_CASE_COUNT} active cases, got {len(active_records)}")
    if len(locked_records) != _EXPECTED_LOCKED_CASE_COUNT:
        raise AssertionError(f"expected {_EXPECTED_LOCKED_CASE_COUNT} locked cases, got {len(locked_records)}")
    for artifact in artifacts:
        if artifact["case_count"] != artifact["expected_case_count"]:
            raise AssertionError(f"{artifact['profile']} case count differs from expectation")
        if artifact["active_case_count"] != artifact["expected_active_case_count"]:
            raise AssertionError(f"{artifact['profile']} active count differs from expectation")
        if artifact["locked_case_count"] != artifact["expected_locked_case_count"]:
            raise AssertionError(f"{artifact['profile']} locked count differs from expectation")
    manifest = {
        "schema_version": "fastsim-g2-modeled-joint-spheres/2",
        "g2_root": str(g2_root),
        "device": args.device,
        "profile_count": len(_PROFILE_EXPECTATIONS),
        "case_count": len(all_records),
        "active_case_count": len(active_records),
        "locked_case_count": len(locked_records),
        "modeled_movable_axis_count_by_profile": {
            profile: expectation.modeled_case_count for profile, expectation in _PROFILE_EXPECTATIONS.items()
        },
        "empty_scene": True,
        "carrier_joint_ids": _CARRIER_JOINTS,
        "active_carrier_joint_ids_by_profile": {
            profile: expectation.active_carrier_joint_ids for profile, expectation in _PROFILE_EXPECTATIONS.items()
        },
        "locked_carrier_joint_ids_by_profile": {
            profile: expectation.locked_carrier_joint_ids for profile, expectation in _PROFILE_EXPECTATIONS.items()
        },
        "model_excluded_joint_ids": _MODEL_EXCLUDED_JOINTS,
        "model_excluded_joint_count": len(_MODEL_EXCLUDED_JOINTS),
        "model_excluded_semantics": ("simulator_state_only_not_in_curobo_kinematic_or_collision_graph"),
        "artifacts": artifacts,
        "cases": all_records,
    }
    manifest_path = output_dir / "g2-modeled-joint-spheres-manifest.json"
    manifest_path.write_text(
        json.dumps(manifest, indent=2, sort_keys=True, allow_nan=False) + "\n",
        encoding="utf-8",
    )
    print(
        json.dumps(
            {
                "manifest": str(manifest_path),
                "manifest_sha256": _sha256(manifest_path),
                "case_count": len(all_records),
                "active_case_count": len(active_records),
                "locked_case_count": len(locked_records),
                "minimum_max_center_delta_m": min(float(record["max_center_delta_m"]) for record in all_records),
                "maximum_cold_model_center_error_m": max(
                    float(record["cold_model_max_center_error_m"]) for record in locked_records
                ),
                "artifacts": artifacts,
            },
            indent=2,
            sort_keys=True,
            allow_nan=False,
        )
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
