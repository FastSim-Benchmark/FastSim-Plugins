"""Frozen public identities and stream contracts for official Replay 0.2."""

PLUGIN_ID = "plugin://fastsim/replay"
PLUGIN_VERSION = "0.2.4"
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
    "MAX_INPUT_BYTES_HARD",
    "PLUGIN_API_VERSION",
    "PLUGIN_ID",
    "PLUGIN_VERSION",
    "RESULT_KIND",
    "RESULT_SCHEMA_ID",
)
