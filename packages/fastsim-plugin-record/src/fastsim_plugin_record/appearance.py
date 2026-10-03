"""Capture effective appearance through the scoped Core service."""

from fastsim_recording_format.appearance import APPEARANCE_ASSET_ID, APPEARANCE_CODEC, embed_appearance

from .model import EmbeddedAsset


async def capture_appearance_assets(service, policy="auto"):
    if policy == "off":
        return (), {"status": "off"}
    capture = getattr(service, "capture_appearance_async", None)
    snapshot = await capture() if callable(capture) else None
    if snapshot is None or "unsupported_reason" in snapshot:
        reason = "backend has no appearance capture capability" if snapshot is None else snapshot["unsupported_reason"]
        if policy == "required":
            raise RuntimeError("required appearance capture unavailable: " + reason)
        return (), {"status": "unsupported", "reason": reason}
    index, textures = embed_appearance(snapshot)
    return (
        EmbeddedAsset(
            asset_id=APPEARANCE_ASSET_ID,
            media_type="application/json",
            payload_codec=APPEARANCE_CODEC,
            attributes={},
            payload=index,
        ),
        *(
            EmbeddedAsset(asset_id=name, media_type="image/png", payload_codec="raw", attributes={}, payload=data)
            for name, data in textures.items()
        ),
    ), {"status": "static"}
