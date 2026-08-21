"""Optional public helpers for FastSim control-source plugins."""

from .chunks import CandidateFrame, ControlCandidate, ControlChunkBuilder, TrackCandidate
from .generation import GenerationFence, GenerationToken, GenerationUpdate
from .heartbeat import HeartbeatSupervisor
from .lifecycle import LifecycleSnapshot, ProducerLifecycle, ProducerState
from .producer import ControlProducerKernel, ProducerKernelCleanupError, ProducerKernelOptions
from .tickets import BoundedExecutionOwner, ExecutionHandle, ProducerCleanupError

__all__ = (
    "BoundedExecutionOwner",
    "CandidateFrame",
    "ControlCandidate",
    "ControlChunkBuilder",
    "ControlProducerKernel",
    "ExecutionHandle",
    "GenerationFence",
    "GenerationToken",
    "GenerationUpdate",
    "HeartbeatSupervisor",
    "LifecycleSnapshot",
    "ProducerCleanupError",
    "ProducerKernelCleanupError",
    "ProducerKernelOptions",
    "ProducerLifecycle",
    "ProducerState",
    "TrackCandidate",
)
