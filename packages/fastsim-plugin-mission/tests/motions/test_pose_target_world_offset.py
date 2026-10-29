"""World translations remain independent of captured object and tool rotation."""

import math
from dataclasses import dataclass
from types import SimpleNamespace

import pytest
from fastsim_plugin_mission.blueprint.compiler import compile_blueprint
from fastsim_plugin_mission.evaluation.action_graph import ActionGraphTracker
from fastsim_plugin_mission.evaluation.models import EvaluationSnapshot, EvidenceStamp, PoseFact
from fastsim_plugin_mission.task.errors import ConfigurationError
from fastsim_plugin_mission.task.pose import PoseConfig, PoseEntry, PoseFrame, PoseSource, PoseTarget, PoseTrans
from fastsim_plugin_mission.task.pose.codec import decode_target, encode_target
from fastsim_plugin_mission.task.pose.evaluation import evaluate_target_chain


def _pose() -> PoseConfig:
    return PoseConfig(
        PoseSource.INLINE,
        PoseFrame.OBJECT,
        (PoseEntry("captured", (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),),
        object="cup",
    )


def _document() -> dict[str, object]:
    return {
        "name": "world_to_cup",
        "pose": {
            "source": "inline",
            "frame": "object",
            "object": "cup",
            "data": [{"name": "captured", "position": [0, 0, 0], "quaternion": [1, 0, 0, 0]}],
        },
        "trans": [],
    }


@dataclass(frozen=True)
class _Transform:
    """Small independent rigid-transform oracle; no simulator or native solver."""

    position: tuple[float, float, float]
    quaternion: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)

    def compose(self, child: "_Transform") -> "_Transform":
        w, x, y, z = self.quaternion
        u, a, b, c = child.quaternion
        rotation = (
            (1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)),
            (2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)),
            (2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)),
        )
        offset = tuple(sum(row[index] * child.position[index] for index in range(3)) for row in rotation)
        return _Transform(
            tuple(left + right for left, right in zip(self.position, offset, strict=True)),
            (w * u - x * a - y * b - z * c, w * a + x * u + y * c - z * b,
             w * b - x * c + y * u + z * a, w * c + x * b - y * a + z * u),
        )


def test_default_world_offset_preserves_legacy_target_document() -> None:
    target = decode_target(_document(), "target")
    assert target.world_offset_m == (0.0, 0.0, 0.0)
    assert encode_target(target) == _document()
    roots = (_Transform((1.0, 2.0, 3.0)),)
    assert evaluate_target_chain(target, roots, lambda _: ()) == roots


def test_explicit_zero_offset_is_omitted_on_encoding() -> None:
    document = _document()
    document["world_offset_m"] = [0, 0.0, -0.0]
    target = decode_target(document, "target")
    assert encode_target(target) == _document()


@pytest.mark.parametrize("offset", ((0, 0, 0.02), (-0.03, 0.04, 0.02)))
def test_world_offset_round_trips_and_normalizes_to_tuple(offset: tuple[float, float, float]) -> None:
    document = _document()
    document["world_offset_m"] = list(offset)
    target = decode_target(document, "target")
    assert target.world_offset_m == offset
    assert isinstance(target.world_offset_m, tuple)
    assert encode_target(target) == document


@pytest.mark.parametrize("offset", (
    [0, 0], [0, 0, 0, 0], [], None, "0,0,0.02", [0, 0, True],
    [False, 0, 0.02], [0, 0, "0.02"], [0, 0, math.inf], [0, math.nan, 0],
))
def test_codec_rejects_invalid_world_offset(offset: object) -> None:
    document = _document()
    document["world_offset_m"] = offset
    with pytest.raises(ConfigurationError, match="world_offset_m"):
        decode_target(document, "target")


@pytest.mark.parametrize("offset", (
    (0, 0), (0, 0, 0, 0), None, "0,0,0.02", (0, 0, True),
    (False, 0, 0.02), (0, 0, "0.02"), (0, 0, math.inf), (0, math.nan, 0),
))
def test_dto_rejects_invalid_world_offset(offset: object) -> None:
    with pytest.raises((TypeError, ValueError), match="world_offset_m"):
        PoseTarget("world_to_cup", _pose(), world_offset_m=offset)


def test_world_offset_does_not_allow_unknown_target_fields() -> None:
    document = _document()
    document["world_offset_m"] = [0, 0, 0.02]
    document["world_offset_frame"] = "object"
    with pytest.raises(ConfigurationError, match="unknown field"):
        decode_target(document, "target")


@pytest.mark.parametrize("quaternion", (
    (1.0, 0.0, 0.0, 0.0),
    (math.cos(0.75), 0.0, 0.0, math.sin(0.75)),
    (0.5, 0.5, 0.5, 0.5),
    (math.cos(0.63), math.sin(0.63) / math.sqrt(3), math.sin(0.63) / math.sqrt(3),
     math.sin(0.63) / math.sqrt(3)),
))
@pytest.mark.parametrize("lookup", (False, True))
def test_captured_yaw_and_tilt_cannot_rotate_world_lift(
    quaternion: tuple[float, float, float, float], lookup: bool,
) -> None:
    relation = _Transform((0.031, -0.027, 0.064), (0.5, 0.5, -0.5, 0.5))
    trans = (
        PoseTrans("cup_to_ee", from_object="cup", to_link="ee") if lookup else
        PoseTrans("cup_to_ee", position=relation.position, quaternion=relation.quaternion)
    )
    target = PoseTarget("world_to_cup", _pose(), (trans,), world_offset_m=(0.0, 0.0, 0.02))
    roots = (_Transform((0.7, -0.2, 0.91), quaternion), _Transform((-0.4, 0.5, 0.82), quaternion))
    def relations(_: PoseTrans) -> tuple[_Transform, ...]:
        return (relation,)
    actual = evaluate_target_chain(target, roots, relations, world_offset_transform=_Transform)
    unshifted = tuple(root.compose(relation) for root in roots)
    for shifted, original in zip(actual, unshifted, strict=True):
        assert shifted.position == pytest.approx(
            (original.position[0], original.position[1], original.position[2] + 0.02), abs=1e-12,
        )
        assert shifted.quaternion == pytest.approx(original.quaternion, abs=1e-12)


def test_world_offset_keeps_relation_order_and_candidate_expansion() -> None:
    constant = PoseTrans("cup_to_adapter", position=(0.02, 0.01, 0.0), quaternion=(0.5, 0.5, 0.5, 0.5))
    lookup = PoseTrans("adapter_to_ee", from_object="adapter", to_link="ee")
    target = PoseTarget("world_to_cup", _pose(), (constant, lookup), world_offset_m=(0.01, -0.03, 0.02))
    root = _Transform((0.7, -0.2, 0.91), (0.5, 0.5, -0.5, 0.5))
    first = _Transform(constant.position, constant.quaternion)
    variants = (_Transform((0.1, 0.2, 0.3)), _Transform((-0.1, 0.4, 0.2)))

    def relations(item: PoseTrans) -> tuple[_Transform, ...]:
        return (first,) if item is constant else variants

    actual = evaluate_target_chain(target, (root,), relations, world_offset_transform=_Transform)
    assert len(actual) == 2
    for shifted, tail in zip(actual, variants, strict=True):
        original = root.compose(first).compose(tail)
        assert shifted.position == pytest.approx(tuple(
            position + delta for position, delta in zip(original.position, target.world_offset_m, strict=True)
        ), abs=1e-12)
        assert shifted.quaternion == pytest.approx(original.quaternion, abs=1e-12)


def test_nonzero_world_offset_requires_concrete_transform_factory() -> None:
    target = PoseTarget("world_to_cup", _pose(), world_offset_m=(0.0, 0.0, 0.02))
    with pytest.raises(ValueError, match="world_offset"):
        evaluate_target_chain(target, (_Transform((0.0, 0.0, 0.0)),), lambda _: ())


def test_zero_world_offset_does_not_invoke_factory() -> None:
    def reject_call(_: tuple[float, float, float]) -> _Transform:
        pytest.fail("zero world offset must preserve the existing evaluator path")

    target = PoseTarget("world_to_cup", _pose())
    roots = (_Transform((1.0, 2.0, 3.0)),)
    assert evaluate_target_chain(target, roots, lambda _: (), world_offset_transform=reject_call) == roots


def _tracker(target):
    blueprint = compile_blueprint({
        "schema": "mission-blueprint/3", "name": "lift-goal", "entry": "lift",
        "lift": {"kind": "action", "action": {
            "type": "custom", "robot": "robot", "motions": [{
                "name": "lift", "kind": "pose", "robot": "robot", "solver_profile": "arm",
                "ee": "tool", "target": target,
            }],
        }},
    })
    catalog = SimpleNamespace(
        links=(SimpleNamespace(entity_id="robots.robot", authored_name="tool", link_id="tool-id"),
               SimpleNamespace(entity_id="objects.payload", authored_name="body", link_id="body-id")),
        articulations=(),
    )
    scene = {"robots": {"robot": {"id": "robots.robot"}}, "objects": {"payload": {"id": "objects.payload"}}}
    return ActionGraphTracker(blueprint, scene, catalog, position_tolerance_m=0.001)


def _snapshot(tick: int, *, object_z: float, tool_z: float) -> EvaluationSnapshot:
    return EvaluationSnapshot(
        EvidenceStamp("run", 1, tick, tick * 0.1, tick + 1, 1, 1, "a" * 64, 1, tick),
        ("robots.robot", "objects.payload"),
        (("tool-id", "robots.robot"), ("body-id", "objects.payload")),
        (
            PoseFact("robots.robot", None, "world", (0, 0, 0), (0, 0, 0, 1), (0, 0, 0)),
            PoseFact("objects.payload", None, "world", (0.7, -0.2, object_z), (0, 0, 0, 1), (0, 0, 0)),
            PoseFact("objects.payload", "body-id", "world", (0.7, -0.2, object_z), (0, 0, 0, 1), (0, 0, 0)),
            PoseFact("robots.robot", "tool-id", "world", (0.7, -0.2, tool_z), (0, 0, 0, 1), (0, 0, 0)),
        ), (), (),
    )


@pytest.mark.parametrize("dynamic_frame", ("object", "object_link", "robot", "ee", "world-live-relation"))
def test_dynamic_world_offset_cannot_infer_planning_capture_from_partial_motion_snapshot(dynamic_frame) -> None:
    target = _document()
    target["name"] = "world_to_payload"
    target["world_offset_m"] = [0.0, 0.0, 0.02]
    pose = target["pose"]
    pose["data"][0]["position"] = [0.0, 0.0, 0.0]
    pose.pop("object")
    pose["frame"] = dynamic_frame
    if dynamic_frame in {"object", "object_link"}:
        pose["object"] = "payload"
        if dynamic_frame == "object_link":
            pose["link"] = "body"
    if dynamic_frame == "world-live-relation":
        pose["frame"] = "world"
        pose["data"][0]["position"] = [0.7, -0.2, 0.91]
        target["trans"] = [{"name": "payload_to_tool", "from_object": "payload", "to_link": "tool"}]
    else:
        target["trans"] = [{"name": "payload_to_tool", "position": [0.0, 0.0, 0.05],
                            "quaternion": [1.0, 0.0, 0.0, 0.0]}]
    tracker = _tracker(target)
    # The true planning capture preceded observation: object .91, tool .96.
    # First observation is already +10 mm; the correct completed lift is +20 mm.
    tracker.update(_snapshot(1, object_z=0.92, tool_z=0.97))
    state = tracker.states["lift"]
    assert state.status == "active"
    assert "authoritative" in state.reason.lower()
    assert "planning" in state.reason.lower()
    assert "goal_xyz_m" not in state.evidence
    tracker.update(_snapshot(2, object_z=0.93, tool_z=0.98))
    assert state.status == "active"
    assert "authoritative" in state.reason.lower()
    assert tracker.finish()["actions"]["lift"]["status"] == "unknown"


def test_static_world_offset_and_constant_chain_remain_observable() -> None:
    target = _document()
    target["name"] = "world_to_payload"
    target["pose"].pop("object")
    target["pose"]["frame"] = "world"
    target["pose"]["data"][0]["position"] = [0.7, -0.2, 0.9]
    target["world_offset_m"] = [0.0, 0.0, 0.02]
    target["trans"] = [{"name": "payload_to_tool", "position": [0.0, 0.0, 0.05],
                        "quaternion": [1.0, 0.0, 0.0, 0.0]}]
    tracker = _tracker(target)
    tracker.update(_snapshot(1, object_z=0.92, tool_z=0.95))
    state = tracker.states["lift"]
    assert state.status == "active"
    assert state.evidence["goal_xyz_m"] == pytest.approx((0.7, -0.2, 0.97), abs=1e-12)
    tracker.update(_snapshot(2, object_z=0.93, tool_z=0.97))
    assert state.status == "completed"


def test_zero_world_offset_keeps_existing_dynamic_relation_evaluation() -> None:
    target = _document()
    target["name"] = "world_to_payload"
    target["pose"]["object"] = "payload"
    target["trans"] = [{"name": "payload_to_tool", "from_object": "payload", "to_link": "tool"}]
    tracker = _tracker(target)
    tracker.update(_snapshot(1, object_z=0.92, tool_z=0.97))
    assert tracker.states["lift"].status == "completed"
