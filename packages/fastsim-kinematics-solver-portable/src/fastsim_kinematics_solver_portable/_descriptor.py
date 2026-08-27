"""Static capability description for the portable solver."""

from __future__ import annotations

from fastsim_kinematics_solver_spi import CollisionMode, JointType, KinematicsSolverDescriptor

PORTABLE_SOLVER_ID = "kinematics-solver://fastsim/portable"
PORTABLE_SOLVER_VERSION = "0.1.0"
PORTABLE_ALGORITHM = "damped-least-squares@1"

_DESCRIPTOR = KinematicsSolverDescriptor(
    solver_id=PORTABLE_SOLVER_ID,
    solver_version=PORTABLE_SOLVER_VERSION,
    model_formats=("urdf",),
    joint_types=(JointType.FIXED, JointType.REVOLUTE, JointType.CONTINUOUS, JointType.PRISMATIC),
    collision_modes=(CollisionMode.NONE,),
    supports_virtual_joints=True,
    supports_multi_arm_chains=True,
    supports_closed_chains=False,
    supports_multiple_solutions=False,
    supports_warm_start=True,
    supports_fk_diagnostics=True,
    cooperative_cancellation=True,
    algorithms=(PORTABLE_ALGORITHM,),
    config_schema={
        "type": "object",
        "additionalProperties": False,
        "properties": {
            "damping": {"type": "number", "exclusiveMinimum": 0.0, "maximum": 100.0, "default": 0.03},
            "position_weight": {
                "type": "number",
                "exclusiveMinimum": 0.0,
                "maximum": 1e6,
                "default": 1.0,
            },
            "orientation_weight": {
                "type": "number",
                "exclusiveMinimum": 0.0,
                "maximum": 1e6,
                "default": 1.0,
            },
            "max_angular_step_rad": {
                "type": "number",
                "exclusiveMinimum": 0.0,
                "maximum": 6.283185307179586,
                "default": 0.25,
            },
            "max_linear_step_m": {
                "type": "number",
                "exclusiveMinimum": 0.0,
                "maximum": 100.0,
                "default": 0.05,
            },
        },
    },
    distribution="fastsim-kinematics-solver-portable",
    distribution_version=PORTABLE_SOLVER_VERSION,
    entry_point_name=PORTABLE_SOLVER_ID,
    entry_point_value="fastsim_kinematics_solver_portable:solver_factory",
)


def portable_solver_descriptor() -> KinematicsSolverDescriptor:
    return _DESCRIPTOR


__all__ = (
    "PORTABLE_ALGORITHM",
    "PORTABLE_SOLVER_ID",
    "PORTABLE_SOLVER_VERSION",
    "portable_solver_descriptor",
)
