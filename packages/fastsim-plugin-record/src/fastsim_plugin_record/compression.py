"""Shared Record compression policy, without weakening integrity."""

def resolve_compression(compression: str, integrity: str) -> str | None:
    if compression not in {"auto", "none", "zlib"}:
        raise ValueError("compression must be auto, none, or zlib")
    if integrity not in {"structural", "fast", "strong"}:
        raise ValueError("integrity must be structural, fast, or strong")
    if compression == "zlib" and integrity != "structural":
        raise ValueError(
            "explicit zlib compression requires structural integrity; use auto or none to preserve fast/strong"
        )
    return "zlib" if compression != "none" and integrity == "structural" else None
