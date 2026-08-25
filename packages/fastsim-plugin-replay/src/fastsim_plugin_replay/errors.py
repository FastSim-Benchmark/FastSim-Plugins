"""Stable Replay failure hierarchy."""


class ReplayError(RuntimeError):
    """Base class for safe offline and managed Replay failures."""


class ReplayInputError(ReplayError):
    """The selected recording is invalid or exceeds a configured bound."""


class ReplayCompatibilityError(ReplayError):
    """The recording cannot target the current simulation contract."""


class ReplayCodecError(ReplayError):
    """A stream requests an unsupported or inconsistent payload codec."""


class ReplayControlError(ReplayError):
    """A fresh command submission or terminal result failed."""


class ReplayCancelled(ReplayError):
    """Replay was cancelled by managed lifecycle shutdown."""


__all__ = (
    "ReplayCancelled",
    "ReplayCodecError",
    "ReplayCompatibilityError",
    "ReplayControlError",
    "ReplayError",
    "ReplayInputError",
)
