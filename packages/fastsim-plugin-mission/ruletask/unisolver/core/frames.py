from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True, slots=True)
class FrameId:
    """Opaque coordinate-frame identity supplied by the caller.

    UniSolver compares frame identities but does not own frame transforms or
    simulator lifecycle. `planning()` is a convenience for epoch-scoped users
    such as FastSim.
    """

    value: str

    def __post_init__(self) -> None:
        value = str(self.value).strip()
        if not value:
            raise ValueError("frame id must be non-empty")
        object.__setattr__(self, "value", value)

    @classmethod
    def world(cls) -> "FrameId":
        return cls("world")

    @classmethod
    def planning(
        cls,
        robot_id: str,
        epoch: int,
        authority_id: str,
    ) -> "FrameId":
        if not robot_id or not authority_id or int(epoch) < 1:
            raise ValueError(
                "planning frame requires robot_id, authority_id and positive epoch"
            )
        return cls(f"planning:{authority_id}:{robot_id}:{int(epoch)}")


WORLD_FRAME = FrameId.world()

