"""FastSim SDK boundary used by the Mission CuRobo adapter.

Task/UniSolver modules deliberately import these public values through this
top-level module so the backend-neutral task package never owns a FastSim SDK
dependency.
"""

from fastsim.api.frames import FrameKind
from fastsim.api.geometry import (
    GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES,
    CollisionFilterMetadata,
    GeometryAttachmentRecord,
    GeometryAxis,
    GeometryAxisConvention,
    GeometryCatalogEntry,
    GeometryContentProfile,
    GeometryDType,
    GeometryPurpose,
    GeometryRepresentation,
    GeometryResourceLeaseDescriptor,
    GeometryResourceReadRequest,
    GeometryResourceReadResult,
    InlineBox,
    InlineCapsule,
    InlineCompound,
    InlineCylinder,
    InlineHalfspace,
    InlinePrimitive,
    InlineSphere,
    MeshResourceSchema,
    ResolvedGeometryResourceBatch,
    SceneGeometryError,
    SignedGeometryAxis,
    validate_geometry_projection,
)
from fastsim.api.planning import PlanningCaptureView, PlanningGeometryResourceRef
from fastsim.api.scene import Pose as FastSimPose
from fastsim.api.visualization import (
    VISUALIZATION_SERVICE_ID,
    VISUALIZATION_SERVICE_KEY,
    VisualizationEventRecord,
    VisualizationMetricRecord,
    VisualizationPrimitive,
    VisualizationPublishResult,
    lines,
    poses,
)

__all__ = (
    "GEOMETRY_RESOURCE_BATCH_READ_LIMIT_BYTES",
    "VISUALIZATION_SERVICE_ID",
    "VISUALIZATION_SERVICE_KEY",
    "CollisionFilterMetadata",
    "FastSimPose",
    "FrameKind",
    "GeometryAttachmentRecord",
    "GeometryAxis",
    "GeometryAxisConvention",
    "GeometryCatalogEntry",
    "GeometryContentProfile",
    "GeometryDType",
    "GeometryPurpose",
    "GeometryRepresentation",
    "GeometryResourceLeaseDescriptor",
    "GeometryResourceReadRequest",
    "GeometryResourceReadResult",
    "InlineBox",
    "InlineCapsule",
    "InlineCompound",
    "InlineCylinder",
    "InlineHalfspace",
    "InlinePrimitive",
    "InlineSphere",
    "MeshResourceSchema",
    "PlanningCaptureView",
    "PlanningGeometryResourceRef",
    "ResolvedGeometryResourceBatch",
    "SceneGeometryError",
    "SignedGeometryAxis",
    "VisualizationEventRecord",
    "VisualizationMetricRecord",
    "VisualizationPrimitive",
    "VisualizationPublishResult",
    "lines",
    "poses",
    "validate_geometry_projection",
)
