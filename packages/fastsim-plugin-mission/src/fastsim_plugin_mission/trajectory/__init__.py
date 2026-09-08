"""Simulator-independent, path-preserving, rest-to-rest trajectory generation.

Joint-space corners stop at zero velocity and acceleration. Collinear forward
segments share a scalar S-curve. No spline fitting or cloud waypoint API is used.
"""

from .model import JointLimits, TimedTrajectory, TrajectoryError, TrajectoryRequest
from .ruckig import parameterize_polyline
from .se2 import SE2Segment, SE2TrajectoryRequest, parameterize_se2

__all__ = (
    "JointLimits",
    "SE2Segment",
    "SE2TrajectoryRequest",
    "TimedTrajectory",
    "TrajectoryError",
    "TrajectoryRequest",
    "parameterize_polyline",
    "parameterize_se2",
)
