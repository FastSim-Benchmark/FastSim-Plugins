"""Public API for the dependency-free FastSim single-file recording format."""

from __future__ import annotations

from .branches import FSRBranchSegment, FSRTerminalBranch, resolve_terminal_branch
from .errors import FSRCodecError, FSRError, FSRFormatError, FSRIntegrityError, FSRLimitError, FSRStateError
from .model import (
    CANONICAL_PROFILE,
    FAST_INTEGRITY_PROFILE,
    FORMAT_SCHEMA,
    GAP_SCHEMA,
    STRONG_INTEGRITY_PROFILE,
    STRUCTURAL_INTEGRITY_PROFILE,
    AssetRef,
    BinaryReadPort,
    BinaryWritePort,
    DecodedRecord,
    Footer,
    FSRLimits,
    GapRecord,
    NumericFrame,
    RecordRef,
    RGBFrame,
    SeekMode,
    StreamDefinition,
    StreamKind,
)
from .reader import FSRReader
from .render_state import (
    MAX_RENDER_STATE_BYTES,
    MAX_RENDER_STATE_METADATA_BYTES,
    RENDER_STATE_PAYLOAD_CODEC,
    FSRArticulationRenderState,
    FSRGeometryTransform,
    FSRGeometryTransformSnapshot,
    FSRParticleFluidRenderState,
    FSRDeformableRenderState,
    FSRRenderStateFrame,
    FSRRigidRenderState,
    decode_render_state_payload,
    encode_render_state_payload,
)
from .typed import FSRTypedReader, classify_stream, decode_payload
from .writer import FSRWriter

__all__ = [
    "CANONICAL_PROFILE",
    "FAST_INTEGRITY_PROFILE",
    "FORMAT_SCHEMA",
    "GAP_SCHEMA",
    "STRONG_INTEGRITY_PROFILE",
    "STRUCTURAL_INTEGRITY_PROFILE",
    "AssetRef",
    "BinaryReadPort",
    "BinaryWritePort",
    "DecodedRecord",
    "FSRCodecError",
    "FSRBranchSegment",
    "FSRArticulationRenderState",
    "FSRGeometryTransform",
    "FSRGeometryTransformSnapshot",
    "FSRError",
    "FSRFormatError",
    "FSRIntegrityError",
    "FSRLimitError",
    "FSRReader",
    "FSRParticleFluidRenderState",
    "FSRDeformableRenderState",
    "FSRRenderStateFrame",
    "FSRRigidRenderState",
    "FSRTypedReader",
    "FSRStateError",
    "FSRTerminalBranch",
    "FSRWriter",
    "FSRLimits",
    "Footer",
    "GapRecord",
    "MAX_RENDER_STATE_BYTES",
    "MAX_RENDER_STATE_METADATA_BYTES",
    "NumericFrame",
    "RGBFrame",
    "RecordRef",
    "RENDER_STATE_PAYLOAD_CODEC",
    "SeekMode",
    "StreamKind",
    "StreamDefinition",
    "classify_stream",
    "decode_payload",
    "decode_render_state_payload",
    "encode_render_state_payload",
    "resolve_terminal_branch",
]

__version__ = "0.3.7"
