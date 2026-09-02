"""Frozen public identities and stream contracts for official Replay 0.2."""

PLUGIN_ID = "plugin://fastsim/replay"
PLUGIN_VERSION = "0.2.17"
PLUGIN_API_VERSION = "fastsim-plugin-runtime/1"

ARTIFACT_ID = "recording"
ARTIFACT_FORMAT = "fastsim.fsr"

AUTHORED_STREAM_ID = "control.authored"
AUTHORED_SCHEMA_ID = "fastsim-control/1"
AUTHORED_MEDIA_TYPE = "application/vnd.fastsim.control+json"
AUTHORED_PAYLOAD_CODEC = "fastsim-control-json-v1"
AUTHORED_KIND = "control.authored"

APPLIED_STREAM_ID = "control.applied"
APPLIED_SCHEMA_ID = "fastsim-applied-control-frame/1"
APPLIED_KIND = "control.applied"

RESULT_SCHEMA_ID = "fastsim-control-result/1"
RESULT_KIND = "control.result"

LIFECYCLE_STREAM_ID = "run.lifecycle"
LIFECYCLE_SCHEMA_ID = "fastsim-run-lifecycle-envelope/1"
LIFECYCLE_MEDIA_TYPE = "application/vnd.fastsim.run-lifecycle+json"
LIFECYCLE_PAYLOAD_CODEC = "fastsim-portable-json-v1"
LIFECYCLE_KIND = "run.lifecycle"
TERMINAL_SEMANTIC_CUT = "terminal_semantic_cut"

FLUID_EMISSION_STREAM_ID = "fluid.emissions"
FLUID_EMISSION_SCHEMA_ID = "fastsim-fluid-emission-batch/1"
FLUID_EMISSION_MEDIA_TYPE = "application/vnd.fastsim.fluid-emission-batch+json"
FLUID_EMISSION_PAYLOAD_CODEC = "fastsim-portable-json-v1"
FLUID_EMISSION_KIND = "fluid.emissions"
FLUID_AUDIT_SCHEMA_ID = "fastsim-fluid-audit/1"
FLUID_REPLAY_SERVICE_ID = "fastsim.fluid.replay@1"

RENDER_STATE_STREAM_ID = "render.state"
RENDER_STATE_SCHEMA_ID = "fastsim-render-state-frame/1"
RENDER_STATE_AUDIT_SCHEMA_ID = "fastsim-recorded-render-state/1"
RENDER_STATE_MEDIA_TYPE = "application/vnd.fastsim.render-state"
RENDER_STATE_PAYLOAD_CODEC = "fastsim-render-state-zlib-f32-v1"
RENDER_STATE_KIND = "render.state"
RENDER_STATE_APPLY_SERVICE_ID = "fastsim.render-state.apply@1"

MAX_INPUT_BYTES_HARD = 1 << 40

__all__ = (
    "APPLIED_KIND",
    "APPLIED_SCHEMA_ID",
    "APPLIED_STREAM_ID",
    "ARTIFACT_FORMAT",
    "ARTIFACT_ID",
    "AUTHORED_KIND",
    "AUTHORED_MEDIA_TYPE",
    "AUTHORED_PAYLOAD_CODEC",
    "AUTHORED_SCHEMA_ID",
    "AUTHORED_STREAM_ID",
    "LIFECYCLE_KIND",
    "LIFECYCLE_MEDIA_TYPE",
    "LIFECYCLE_PAYLOAD_CODEC",
    "LIFECYCLE_SCHEMA_ID",
    "LIFECYCLE_STREAM_ID",
    "FLUID_AUDIT_SCHEMA_ID",
    "FLUID_EMISSION_KIND",
    "FLUID_EMISSION_MEDIA_TYPE",
    "FLUID_EMISSION_PAYLOAD_CODEC",
    "FLUID_EMISSION_SCHEMA_ID",
    "FLUID_EMISSION_STREAM_ID",
    "FLUID_REPLAY_SERVICE_ID",
    "MAX_INPUT_BYTES_HARD",
    "PLUGIN_API_VERSION",
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "RESULT_KIND",
    "RESULT_SCHEMA_ID",
    "RENDER_STATE_KIND",
    "RENDER_STATE_AUDIT_SCHEMA_ID",
    "RENDER_STATE_APPLY_SERVICE_ID",
    "RENDER_STATE_MEDIA_TYPE",
    "RENDER_STATE_PAYLOAD_CODEC",
    "RENDER_STATE_SCHEMA_ID",
    "RENDER_STATE_STREAM_ID",
    "TERMINAL_SEMANTIC_CUT",
)
