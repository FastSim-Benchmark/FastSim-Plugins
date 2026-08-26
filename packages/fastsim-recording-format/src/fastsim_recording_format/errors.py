"""Public exception hierarchy for the FSR container."""

from __future__ import annotations


class FSRError(Exception):
    """Base class for all recording-format failures."""


class FSRStateError(FSRError):
    """The writer or reader was used in an invalid lifecycle state."""


class FSRFormatError(FSRError):
    """Input does not follow the binary or canonical metadata format."""


class FSRIntegrityError(FSRError):
    """Input is structurally valid but fails an integrity invariant."""


class FSRLimitError(FSRError):
    """A configured safety bound was exceeded."""


class FSRCodecError(FSRError):
    """A validated stream declares an unsupported or inconsistent payload codec."""
