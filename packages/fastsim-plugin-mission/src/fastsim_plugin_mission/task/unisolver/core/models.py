from __future__ import annotations

import math
from dataclasses import dataclass
from enum import StrEnum

from fastsim_plugin_mission.task.unisolver.core.errors import FrameMismatchError
from fastsim_plugin_mission.task.unisolver.core.frames import FrameId
from fastsim_plugin_mission.task.unisolver.core.math import (
    finite_tuple,
    multiply_quaternions,
    normalize_quaternion,
    rotate_vector,
)


@dataclass(frozen=True, slots=True)
class Transform:
    """Unframed rigid transform using metres and a wxyz quaternion."""

    position: tuple[float, float, float] = (0.0, 0.0, 0.0)
    quaternion: tuple[float, float, float, float] = (1.0, 0.0, 0.0, 0.0)

    def __post_init__(self) -> None:
        object.__setattr__(
            self, "position", finite_tuple(self.position, length=3, name="position")
        )
        object.__setattr__(self, "quaternion", normalize_quaternion(self.quaternion))

    def compose(self, child: Transform) -> Transform:
        rotated = rotate_vector(self.quaternion, child.position)
        return Transform(
            position=(
                self.position[0] + rotated[0],
                self.position[1] + rotated[1],
                self.position[2] + rotated[2],
            ),
            quaternion=multiply_quaternions(self.quaternion, child.quaternion),
        )

    def inverse(self) -> Transform:
        """Return the inverse rigid transform."""

        w, x, y, z = self.quaternion
        inverse_quaternion = (w, -x, -y, -z)
        inverse_position = rotate_vector(
            inverse_quaternion,
            (-self.position[0], -self.position[1], -self.position[2]),
        )
        return Transform(inverse_position, inverse_quaternion)


IDENTITY_TRANSFORM = Transform()


@dataclass(frozen=True, slots=True)
class Pose:
    """A rigid pose whose frame is explicit.

    Position is expressed in metres and quaternion order is always wxyz.
    """

    frame_id: FrameId
    position: tuple[float, float, float]
    quaternion: tuple[float, float, float, float]

    def __post_init__(self) -> None:
        if not isinstance(self.frame_id, FrameId):
            raise TypeError("pose frame_id must be a FrameId")
        transform = Transform(self.position, self.quaternion)
        object.__setattr__(self, "position", transform.position)
        object.__setattr__(self, "quaternion", transform.quaternion)

    @property
    def transform(self) -> Transform:
        return Transform(self.position, self.quaternion)

    def compose(self, child: Transform) -> Pose:
        value = self.transform.compose(child)
        return Pose(self.frame_id, value.position, value.quaternion)

    def relative_to(self, parent: Pose) -> Transform:
        """Express this pose relative to another pose in the same frame."""

        if self.frame_id != parent.frame_id:
            raise FrameMismatchError("relative poses must use the same frame")
        return parent.transform.inverse().compose(self.transform)


@dataclass(frozen=True, slots=True)
class RobotRootState:
    """Observed pose of a solver robot's kinematic root in a stable frame.

    This is dynamic state only. Robot topology, links, limits and collision
    geometry remain owned by each solver backend's robot configuration.
    """

    robot_id: str
    pose: Pose
    revision: int = 0
    timestamp_s: float | None = None

    def __post_init__(self) -> None:
        robot_id = str(self.robot_id).strip()
        if not robot_id:
            raise ValueError("robot root robot_id must be non-empty")
        revision = int(self.revision)
        if revision < 0:
            raise ValueError("robot root revision must be non-negative")
        timestamp = self.timestamp_s
        if timestamp is not None:
            timestamp = float(timestamp)
            if not math.isfinite(timestamp):
                raise ValueError("robot root timestamp must be finite")
        object.__setattr__(self, "robot_id", robot_id)
        object.__setattr__(self, "revision", revision)
        object.__setattr__(self, "timestamp_s", timestamp)

    @property
    def frame_id(self) -> FrameId:
        return self.pose.frame_id

    @classmethod
    def identity(
        cls,
        robot_id: str,
        frame_id: FrameId,
        *,
        revision: int = 0,
    ) -> RobotRootState:
        return cls(
            robot_id=robot_id,
            pose=Pose(frame_id, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0)),
            revision=revision,
        )


class RobotStateUpdateErrorCode(StrEnum):
    ROBOT_MISMATCH = "robot_mismatch"
    FRAME_MISMATCH = "frame_mismatch"
    STALE_REVISION = "stale_revision"
    REVISION_CONFLICT = "revision_conflict"


@dataclass(frozen=True, slots=True)
class RobotStateUpdateError:
    code: RobotStateUpdateErrorCode
    message: str


@dataclass(frozen=True, slots=True)
class JointState:
    robot_id: str
    frame_id: FrameId
    joint_names: tuple[str, ...]
    position: tuple[float, ...]
    velocity: tuple[float, ...] | None = None
    acceleration: tuple[float, ...] | None = None
    revision: int = 0

    def __post_init__(self) -> None:
        robot_id = str(self.robot_id).strip()
        names = tuple(str(name).strip() for name in self.joint_names)
        if not robot_id or not names or any(not name for name in names):
            raise ValueError("robot_id and joint_names must be non-empty")
        if len(set(names)) != len(names):
            raise ValueError("joint_names must be unique")
        if not isinstance(self.frame_id, FrameId):
            raise TypeError("joint state frame_id must be a FrameId")
        position = finite_tuple(self.position, length=len(names), name="position")
        object.__setattr__(self, "robot_id", robot_id)
        object.__setattr__(self, "joint_names", names)
        object.__setattr__(self, "position", position)
        for field_name in ("velocity", "acceleration"):
            value = getattr(self, field_name)
            if value is not None:
                object.__setattr__(
                    self,
                    field_name,
                    finite_tuple(value, length=len(names), name=field_name),
                )
        if int(self.revision) < 0:
            raise ValueError("joint state revision must be non-negative")
        object.__setattr__(self, "revision", int(self.revision))


@dataclass(frozen=True, slots=True)
class JointCommand:
    robot_id: str
    frame_id: FrameId
    joint_names: tuple[str, ...]
    position: tuple[float, ...]
    velocity: tuple[float, ...] | None = None

    def __post_init__(self) -> None:
        validated = JointState(
            robot_id=self.robot_id,
            frame_id=self.frame_id,
            joint_names=self.joint_names,
            position=self.position,
            velocity=self.velocity,
        )
        object.__setattr__(self, "robot_id", validated.robot_id)
        object.__setattr__(self, "joint_names", validated.joint_names)
        object.__setattr__(self, "position", validated.position)
        object.__setattr__(self, "velocity", validated.velocity)
