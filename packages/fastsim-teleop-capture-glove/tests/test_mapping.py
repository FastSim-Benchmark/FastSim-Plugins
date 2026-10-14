from __future__ import annotations

import copy
import math
import time
from collections.abc import Mapping
from typing import cast

import pytest
from fastsim_control_source_spi import ControlIntentBatch, ObservationView
from fastsim_teleop_driver_spi import DeviceFrame
from fastsim_teleop_mapping_spi import TeleopMapping, TeleopMappingFactory

from fastsim_teleop_capture_glove.mapping import GLOVE_AXES, mapping_factory


def _config() -> dict[str, object]:
    names = [f"joint_{index}" for index in range(29)]
    return {
        "binding_role": "robot",
        "resource_group": "glove",
        "joint_names": names,
        "channels": {
            axis: {"joint_name": name, "sign": 1, "model_zero_rad": 0.0}
            for axis, name in zip(GLOVE_AXES, names[1:], strict=True)
        },
        "unobserved": {"joint_name": "joint_0", "position_rad": 0.3},
        "limits_rad": {name: [-math.pi, math.pi] for name in names},
        "hold_s": 0.05,
    }


def _frame(axes: Mapping[str, float] | None = None, *, sequence: int = 1, connected: bool = True) -> DeviceFrame:
    return DeviceFrame(
        device_id="capture.glove",
        connection_epoch=2,
        sequence=sequence,
        captured_monotonic_ns=time.monotonic_ns(),
        connected=connected,
        connection_quality=1.0 if connected else 0.0,
        axes=({axis: 0.0 for axis in GLOVE_AXES} if axes is None else axes) if connected else {},
    )


def _observation(*, generation: int = 3, observation_id: str = "obs.real.42") -> ObservationView:
    return ObservationView(
        run_id="run.real.1",
        generation=generation,
        sim_tick=42,
        sim_time_s=0.42,
        sequence=42,
        captured_monotonic_ns=time.monotonic_ns(),
        observation_id=observation_id,
        channels={},
    )


def _values(batch: ControlIntentBatch | None) -> tuple[float, ...]:
    assert isinstance(batch, ControlIntentBatch)
    assert len(batch.intents) == 1
    return batch.intents[0].frames[0].values


def _mutable(config: dict[str, object], key: str) -> dict[str, object]:
    return cast(dict[str, object], config[key])


def test_descriptor_declares_static_axes_absolute_joint_output_and_exact_config_schema() -> None:
    assert callable(mapping_factory)
    assert isinstance(mapping_factory(), TeleopMappingFactory)
    descriptor = mapping_factory().descriptor
    assert descriptor.component_id == "teleop-mapping://fastsim/capture-glove-joints"
    assert descriptor.distribution == "fastsim-teleop-capture-glove"
    assert descriptor.distribution_version == descriptor.component_version == "0.1.0"
    assert descriptor.entry_point_name == "fastsim.capture_glove_joints"
    assert len(descriptor.required_axes) == 28
    assert descriptor.required_axes == tuple(sorted(set(GLOVE_AXES)))
    assert descriptor.required_buttons == descriptor.required_poses == descriptor.observation_channels == ()
    output = descriptor.outputs[0]
    assert (output.binding_role, output.resource_group) == ("robot", "glove")
    assert (output.controller_id, output.command_space_id) == ("joint.passthrough@1", "joint.position@1")
    schema = descriptor.config_schema
    assert set(cast(Mapping[str, object], schema["properties"])) == set(_config())
    assert set(cast(tuple[str, ...], schema["required"])) == set(_config())
    properties = cast(Mapping[str, Mapping[str, object]], schema["properties"])
    assert properties["binding_role"]["enum"] == ("robot",)
    assert properties["resource_group"]["enum"] == ("glove",)
    assert properties["hold_s"]["exclusiveMinimum"] == 0
    assert properties["hold_s"]["maximum"] == 1
    assert properties["joint_names"]["minItems"] == properties["joint_names"]["maxItems"] == 29
    assert set(cast(Mapping[str, object], properties["channels"]["properties"])) == set(GLOVE_AXES)
    assert set(cast(tuple[str, ...], properties["channels"]["required"])) == set(GLOVE_AXES)


def test_mapping_emits_complete_absolute_radians_and_real_observation_identity() -> None:
    config = _config()
    channels = _mutable(config, "channels")
    channels[GLOVE_AXES[0]] = {"joint_name": "joint_1", "sign": -1, "model_zero_rad": 0.4}
    mapping = mapping_factory().create(config)
    assert isinstance(mapping, TeleopMapping)
    axes = {axis: 90.0 if index == 0 else float(index) for index, axis in enumerate(GLOVE_AXES)}
    before = time.monotonic_ns()
    batch = mapping.map_frame(_frame(axes), _observation())
    assert isinstance(batch, ControlIntentBatch)
    assert batch.run_id == "run.real.1"
    assert batch.generation == 3
    assert batch.observation_id == "obs.real.42"
    assert batch.produced_at_monotonic_ns >= before
    assert batch.details["device_id"] == "capture.glove"
    assert batch.details["device_sequence"] == 1
    assert batch.details["connection_epoch"] == 2
    assert _values(batch) == pytest.approx((0.3, 0.4 - math.pi / 2, *(math.radians(index) for index in range(1, 28))))
    frames = batch.intents[0].frames
    assert len(frames) == 2
    assert frames[0].units == frames[1].units == ("rad",) * 29
    assert frames[0].time_from_start_s == 0
    assert frames[1].time_from_start_s == 0.05
    assert frames[0].values == frames[1].values
    assert batch.intents[0].interpolation == "zero_order_hold"


def test_joint_target_order_comes_only_from_explicit_joint_names() -> None:
    config = _config()
    names = cast(list[str], config["joint_names"])
    names.reverse()
    mapping = mapping_factory().create(config)
    axes = {axis: float(index + 1) for index, axis in enumerate(reversed(GLOVE_AXES))}
    values = _values(mapping.map_frame(_frame(axes), _observation()))
    for axis, channel in _mutable(config, "channels").items():
        joint = cast(dict[str, object], channel)["joint_name"]
        assert values[names.index(cast(str, joint))] == pytest.approx(math.radians(axes[axis]))
    assert values[names.index("joint_0")] == 0.3


def test_same_frame_never_accumulates_and_missing_joint_is_explicitly_fixed() -> None:
    mapping = mapping_factory().create(_config())
    axes = dict.fromkeys(GLOVE_AXES, 30.0)
    first = _values(mapping.map_frame(_frame(axes), _observation()))
    second = _values(mapping.map_frame(_frame(axes, sequence=2), _observation(generation=4, observation_id="obs.next")))
    mapping.reset()
    third = _values(mapping.map_frame(_frame(axes, sequence=3), _observation()))
    assert first == second == third
    assert first[0] == 0.3
    assert first[1:] == pytest.approx((math.pi / 6,) * 28)
    zero = _values(mapping.map_frame(_frame(sequence=4), _observation()))
    assert zero == (0.3, *((0.0,) * 28))


def test_created_mapping_owns_immutable_calibration_snapshot() -> None:
    config = _config()
    mapping = mapping_factory().create(config)
    _mutable(config, "channels")[GLOVE_AXES[0]] = {"joint_name": "joint_1", "sign": -1, "model_zero_rad": 0.9}
    _mutable(config, "unobserved")["position_rad"] = -1.0
    _mutable(config, "limits_rad")["joint_1"] = [-0.1, 0.1]
    cast(list[str], config["joint_names"]).reverse()
    axes = dict.fromkeys(GLOVE_AXES, 45.0)
    values = _values(mapping.map_frame(_frame(axes), _observation()))
    assert values[0] == 0.3
    assert values[1:] == pytest.approx((math.pi / 4,) * 28)


def test_disconnect_emits_nothing_and_close_is_terminal() -> None:
    mapping = mapping_factory().create(_config())
    assert mapping.map_frame(_frame(connected=False), _observation()) is None
    mapping.reset()
    assert len(_values(mapping.map_frame(_frame(), _observation()))) == 29
    mapping.close()
    mapping.close()
    with pytest.raises(RuntimeError, match="closed"):
        mapping.reset()
    with pytest.raises(RuntimeError, match="closed"):
        mapping.map_frame(_frame(), _observation())


@pytest.mark.parametrize("delta", [-180.0, math.nextafter(180.0, 0.0), 0.0])
def test_shortest_delta_accepts_exact_allowed_extent(delta: float) -> None:
    mapping = mapping_factory().create(_config())
    values = _values(mapping.map_frame(_frame(dict.fromkeys(GLOVE_AXES, delta)), _observation()))
    assert values[1:] == pytest.approx((math.radians(delta),) * 28)


@pytest.mark.parametrize("delta", [-180.00001, 180.0, 359.0])
def test_raw_or_out_of_extent_encoders_are_rejected(delta: float) -> None:
    mapping = mapping_factory().create(_config())
    with pytest.raises(ValueError, match="shortest encoder delta"):
        mapping.map_frame(_frame(dict.fromkeys(GLOVE_AXES, delta)), _observation())


@pytest.mark.parametrize("extra", [False, True])
def test_connected_frame_requires_exactly_all_device_axes(extra: bool) -> None:
    axes = dict.fromkeys(GLOVE_AXES, 0.0)
    if extra:
        axes["axis.unknown"] = 0.0
    else:
        axes.pop(GLOVE_AXES[-1])
    mapping = mapping_factory().create(_config())
    with pytest.raises(ValueError, match="28 declared"):
        mapping.map_frame(_frame(axes), _observation())


@pytest.mark.parametrize("value", [float("nan"), float("inf"), True])
def test_mapping_rejects_nonfinite_or_nonnumeric_values_even_in_corrupted_dto(value: object) -> None:
    frame = _frame()
    axes: dict[str, object] = dict(frame.axes)
    axes[GLOVE_AXES[-1]] = value
    object.__setattr__(frame, "axes", axes)
    with pytest.raises(ValueError, match="finite number"):
        mapping_factory().create(_config()).map_frame(frame, _observation())


def test_joint_limit_boundaries_are_inclusive_and_excess_is_rejected_without_clipping() -> None:
    config = _config()
    limits = _mutable(config, "limits_rad")
    limits["joint_1"] = [-math.pi / 2, math.pi / 2]
    mapping = mapping_factory().create(config)
    for delta in [-90.0, 90.0]:
        axes = dict.fromkeys(GLOVE_AXES, 0.0)
        axes[GLOVE_AXES[0]] = delta
        assert _values(mapping.map_frame(_frame(axes), _observation()))[1] == math.radians(delta)
    axes[GLOVE_AXES[0]] = 90.01
    with pytest.raises(ValueError, match=r"joint_1.*outside"):
        mapping.map_frame(_frame(axes), _observation())


@pytest.mark.parametrize("hold_s", [1.0, 0.00001])
def test_hold_accepts_positive_bounded_duration(hold_s: float) -> None:
    config = _config()
    config["hold_s"] = hold_s
    batch = mapping_factory().create(config).map_frame(_frame(), _observation())
    assert isinstance(batch, ControlIntentBatch)
    assert batch.intents[0].frames[-1].time_from_start_s == hold_s


@pytest.mark.parametrize("hold_s", [0.0, -0.1, 1.00001, float("inf"), float("nan"), True, "0.05"])
def test_hold_rejects_invalid_duration(hold_s: object) -> None:
    config = _config()
    config["hold_s"] = hold_s
    with pytest.raises(ValueError, match="hold_s"):
        mapping_factory().create(config)


@pytest.mark.parametrize("field", list(_config()))
def test_factory_requires_every_explicit_calibration_field(field: str) -> None:
    config = _config()
    config.pop(field)
    with pytest.raises(ValueError, match="requires exactly"):
        mapping_factory().create(config)


@pytest.mark.parametrize(
    ("key", "value", "message"),
    [
        ("unexpected", 1, "requires exactly"),
        ("binding_role", "other", "binding_role=robot"),
        ("resource_group", "arm", "resource_group=glove"),
        ("joint_names", [f"joint_{i}" for i in range(28)], "exactly 29"),
        ("joint_names", ["joint"] * 29, "unique"),
        ("joint_names", ["bad/name", *(f"joint_{i}" for i in range(28))], "identifier"),
        ("joint_names", ["bad name", *(f"joint_{i}" for i in range(28))], "identifier"),
        ("joint_names", [True, *(f"joint_{i}" for i in range(28))], "identifier"),
    ],
)
def test_factory_rejects_invalid_top_level_config(key: str, value: object, message: str) -> None:
    config = _config()
    config[key] = value
    with pytest.raises(ValueError, match=message):
        mapping_factory().create(config)


@pytest.mark.parametrize(
    ("key", "value", "message"),
    [
        ("sign", 0, "sign"),
        ("sign", 2, "sign"),
        ("sign", True, "finite number"),
        ("model_zero_rad", float("nan"), "model_zero_rad"),
        ("joint_name", "missing", "unique members"),
        ("joint_name", "joint_2", "unique members"),
        ("unexpected", 1, "requires exactly"),
    ],
)
def test_factory_rejects_invalid_channel_binding(key: str, value: object, message: str) -> None:
    config = _config()
    channel = cast(dict[str, object], _mutable(config, "channels")[GLOVE_AXES[0]])
    channel[key] = value
    with pytest.raises(ValueError, match=message):
        mapping_factory().create(config)


def test_channel_names_must_be_the_exact_28_declared_axes() -> None:
    config = _config()
    channels = _mutable(config, "channels")
    channels["axis.pinky5"] = channels.pop(GLOVE_AXES[-1])
    with pytest.raises(ValueError, match="channels requires exactly"):
        mapping_factory().create(config)


@pytest.mark.parametrize(
    "unobserved",
    [
        {},
        {"joint_name": "joint_0"},
        {"joint_name": "joint_1", "position_rad": 0.0},
        {"joint_name": "unknown", "position_rad": 0.0},
        {"joint_name": "joint_0", "position_rad": 4.0},
        {"joint_name": "joint_0", "position_rad": float("nan")},
    ],
)
def test_unobserved_joint_requires_its_own_explicit_valid_fixed_position(unobserved: dict[str, object]) -> None:
    config = _config()
    config["unobserved"] = unobserved
    with pytest.raises(ValueError):
        mapping_factory().create(config)


@pytest.mark.parametrize("bounds", [[1.0, -1.0], [float("nan"), 1.0], [-1.0], [-1.0, 1.0, 2.0], "bad"])
def test_factory_rejects_invalid_joint_limits(bounds: object) -> None:
    config = _config()
    _mutable(config, "limits_rad")["joint_1"] = bounds
    with pytest.raises(ValueError, match="limits_rad"):
        mapping_factory().create(config)


def test_limits_require_all_29_joints_and_cannot_reference_unknown_joint() -> None:
    original = _config()
    for replacement in (None, "unknown"):
        config = copy.deepcopy(original)
        limits = _mutable(config, "limits_rad")
        removed = limits.pop("joint_1")
        if replacement is not None:
            limits[replacement] = removed
        with pytest.raises(ValueError, match="limits_rad requires exactly"):
            mapping_factory().create(config)


def test_model_zero_is_absolute_and_still_checked_against_limits_at_runtime() -> None:
    config = _config()
    channel = cast(dict[str, object], _mutable(config, "channels")[GLOVE_AXES[0]])
    channel["model_zero_rad"] = 4.0
    mapping = mapping_factory().create(config)
    with pytest.raises(ValueError, match=r"joint_1.*outside"):
        mapping.map_frame(_frame(), _observation())
    axes = dict.fromkeys(GLOVE_AXES, 0.0)
    axes[GLOVE_AXES[0]] = -90.0
    assert _values(mapping.map_frame(_frame(axes), _observation()))[1] == pytest.approx(4.0 - math.pi / 2)
