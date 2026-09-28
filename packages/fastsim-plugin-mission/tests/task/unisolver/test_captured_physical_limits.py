from types import SimpleNamespace

import pytest

from fastsim_plugin_mission.captured_limits import admit_lula_start_recovery, captured_lula_limits
from fastsim_plugin_mission.task.unisolver.arm.types import JointTrajectory
from fastsim_plugin_mission.task.unisolver.core import FrameId
from fastsim_plugin_mission.task.unisolver.core.motion import MotionConfiguration


def target(names=("waist",), positions=(0.,), units=("rad",), lower=(-.436399990579784,), upper=(.436399990579784,)):
    return SimpleNamespace(joint_ids=names, positions=positions, position_units=units,
                           lower_limits=lower, upper_limits=upper)


def test_captured_limits_keep_physical_precision_and_intersect_authored_bounds():
    original = MotionConfiguration(position_bounds={"waist": (-.4, .4364)})
    result = captured_lula_limits(original, target(), {"waist": "rad"}, ())
    assert result.position_bounds == {"waist": (-.4, .436399990579784)}
    assert original.position_bounds == {"waist": (-.4, .4364)}


def test_held_rebased_carrier_is_checked_in_physical_frame_not_shifted_box():
    physical = target(("x", "y", "yaw", "waist"), (8., -7., 2., 0.),
                      ("m", "m", "rad", "rad"), (-10., -10., -3., -.4), (10., 10., 3., .4))
    motion = MotionConfiguration(held_positions={"x": 0., "y": 0., "yaw": 0.})
    units = dict(zip(physical.joint_ids, physical.position_units, strict=True))
    result = captured_lula_limits(motion, physical, units,
                                  ("x", "y", "yaw"))
    assert result.position_bounds == {"waist": (-.4, .4)}
    assert result.held_positions == motion.held_positions


@pytest.mark.parametrize("motion,physical,units,carrier,match", [
    (MotionConfiguration(), target(), {"waist": "m"}, (), "differs"),
    (MotionConfiguration(), target(), {}, (), "differs"),
    (MotionConfiguration(position_bounds={"waist": (.5, .6)}), target(), {"waist": "rad"}, (), "empty"),
    (MotionConfiguration(), target(), {"waist": "rad"}, ("waist",), "coupled"),
    (MotionConfiguration(held_positions={"waist": 0.}), target(positions=(.5,)),
     {"waist": "rad"}, ("waist",), "exceeds"),
])
def test_invalid_capture_or_unsupported_projection_is_rejected(motion, physical, units, carrier, match):
    with pytest.raises(ValueError, match=match):
        captured_lula_limits(motion, physical, units, carrier)


def test_continuous_physical_joint_keeps_authored_interval():
    original = MotionConfiguration(position_bounds={"waist": (-1., 1.)})
    result = captured_lula_limits(original, target(lower=(None,), upper=(None,)), {"waist": "rad"}, ())
    assert result == original


def test_recovery_admission_keeps_exact_measurement_and_strict_later_limits():
    observed = target(positions=(.2000015,), lower=(-.2,), upper=(.2,))
    path = JointTrajectory(FrameId.world(), ("waist",), ((.20000150000000002,), (.2,), (.1,)), dt=1/60)
    result = admit_lula_start_recovery(path, observed, solver_dt=1/60, physics_hz=60., rate_policy="exact")
    assert result.position[0] == observed.positions
    assert result.position[1:] == path.position[1:]
    assert path.position[0] != result.position[0]


@pytest.mark.parametrize("fault", [
    "slow_source", "slow_commands", "accumulate", "later_outside", "start_too_far", "misaligned",
    "missing_physics", "missing_policy",
])
def test_recovery_admission_rejects_physical_interpolation_and_limit_gaps(fault):
    observed = target(positions=(.2000015,), lower=(-.2,), upper=(.2,))
    rows = ((.2000015,), (.2,), (.1,))
    if fault == "later_outside":
        rows = (rows[0], (.20000000001,), rows[-1])
    if fault == "start_too_far":
        observed.positions = (.20002,)
        rows = (observed.positions, *rows[1:])
    if fault == "misaligned":
        rows = ((.1,), *rows[1:])
    path = JointTrajectory(FrameId.world(), ("waist",), rows, dt=1/30 if fault == "slow_commands" else 1/60)
    with pytest.raises(ValueError, match="captured start recovery"):
        admit_lula_start_recovery(path, observed, solver_dt=1/30 if fault == "slow_source" else 1/60,
                                  physics_hz=None if fault == "missing_physics" else 60.,
                                  rate_policy=None if fault == "missing_policy" else
                                  "accumulate" if fault == "accumulate" else "exact")
