"""Exact Core lifecycle values used by the Record finalizer.

Record deliberately does not maintain a look-alike lifecycle protocol.  Importing
and re-exporting the public Core values makes an API drift fail at package import or
at the Core's exact-type gate instead of allowing a recording to report false
finalization success.
"""

from fastsim.api.recording import FinalizerRegistrationRequest, FinalizerResult

__all__ = ("FinalizerRegistrationRequest", "FinalizerResult")
