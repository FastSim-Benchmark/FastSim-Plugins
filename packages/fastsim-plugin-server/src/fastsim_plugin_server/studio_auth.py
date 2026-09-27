"""Locally pinned Studio grants; this module never discovers keys over a network."""

from __future__ import annotations

import asyncio
import base64
import binascii
import hashlib
import json
import re
import time
import uuid
from contextlib import suppress
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

_BASE64URL = re.compile(r"[A-Za-z0-9_-]+\Z", re.ASCII)
GRANT_TYPE = "fastsim-studio-access+jwt"
MAX_GRANT_TTL_S = 120
CLOCK_SKEW_S = 5


class StudioGrantError(ValueError):
    """The supplied credential does not meet the pinned grant contract."""


def _decode(value: object, *, maximum: int) -> bytes:
    if type(value) is not str or not 1 <= len(value) <= maximum or not _BASE64URL.fullmatch(value):
        raise StudioGrantError("invalid base64url value")
    try:
        decoded = base64.urlsafe_b64decode(value + "=" * (-len(value) % 4))
    except (ValueError, binascii.Error):
        raise StudioGrantError("invalid base64url value") from None
    if base64.urlsafe_b64encode(decoded).rstrip(b"=").decode("ascii") != value:
        raise StudioGrantError("non-canonical base64url value")
    return decoded


def _object(pairs: list[tuple[str, object]]) -> dict[str, object]:
    result: dict[str, object] = {}
    for key, value in pairs:
        if key in result:
            raise StudioGrantError("duplicate JSON member")
        result[key] = value
    return result


def _json(raw: bytes) -> dict[str, Any]:
    try:
        value = json.loads(raw.decode("utf-8"), object_pairs_hook=_object)
    except (ValueError, UnicodeError, RecursionError):
        raise StudioGrantError("invalid JSON object") from None
    if type(value) is not dict:
        raise StudioGrantError("invalid JSON object")
    return value


def _identifier(value: object, *, maximum: int = 256) -> str:
    if type(value) is not str:
        raise StudioGrantError("invalid grant identifier")
    try:
        length = len(value.encode("utf-8"))
    except UnicodeError:
        raise StudioGrantError("invalid grant identifier") from None
    if not 1 <= length <= maximum or any(ord(c) < 32 for c in value):
        raise StudioGrantError("invalid grant identifier")
    return value


@dataclass(frozen=True, slots=True)
class StudioGrantTrust:
    issuer: str
    workspace_id: str
    service_id: str
    keys: tuple[tuple[str, str], ...]

    def __post_init__(self) -> None:
        from .contract import normalize_browser_origin

        if normalize_browser_origin(self.issuer) != self.issuer:
            raise ValueError("Studio issuer must be one canonical browser origin")
        _identifier(self.workspace_id)
        _identifier(self.service_id)
        if type(self.keys) is not tuple or not 1 <= len(self.keys) <= 4:
            raise ValueError("Studio trust requires 1 to 4 pinned keys")
        seen: set[str] = set()
        for pair in self.keys:
            if type(pair) is not tuple or len(pair) != 2:
                raise ValueError("Studio trust keys must be (kid, public_key) tuples")
            kid, public_key = pair
            _identifier(kid, maximum=128)
            if kid in seen or len(_decode(public_key, maximum=64)) != 32:
                raise ValueError("Studio trust keys must have unique IDs and 32-byte Ed25519 public keys")
            seen.add(kid)


def read_studio_trust_file(path: Path) -> StudioGrantTrust:
    if not path.is_absolute():
        raise ValueError("Studio trust file must use an absolute path")
    with path.open("rb") as source:
        raw = source.read(16_385)
    if len(raw) > 16_384:
        raise ValueError("Studio trust file exceeds 16 KiB")
    value = _json(raw)
    if set(value) != {"schema", "issuer", "workspace_id", "service_id", "keys"}:
        raise ValueError("Studio trust file contains unsupported or missing fields")
    if value["schema"] != "fastsim-studio-trust/1" or type(value["keys"]) is not list:
        raise ValueError("Studio trust file must match fastsim-studio-trust/1")
    keys: list[tuple[str, str]] = []
    for item in value["keys"]:
        if type(item) is not dict or set(item) != {"kid", "public_key"}:
            raise ValueError("Studio trust keys require only kid and public_key")
        keys.append((item["kid"], item["public_key"]))
    return StudioGrantTrust(value["issuer"], value["workspace_id"], value["service_id"], tuple(keys))


@dataclass(frozen=True, slots=True)
class VerifiedStudioGrant:
    identity: tuple[str, str, str, str, str, str]
    expires_at: int
    principal: str


class StudioGrantVerifier:
    def __init__(self, trust: StudioGrantTrust) -> None:
        try:
            from cryptography.hazmat.primitives.asymmetric.ed25519 import Ed25519PublicKey
        except ImportError:
            raise ValueError("Studio grants require fastsim-plugin-server[studio]") from None
        self._trust = trust
        self._keys = {
            kid: Ed25519PublicKey.from_public_bytes(_decode(public_key, maximum=64)) for kid, public_key in trust.keys
        }

    def verify(self, token: str, *, client_id: str | None, origin: str | None) -> VerifiedStudioGrant:
        from cryptography.exceptions import InvalidSignature

        if len(token) > 8192:
            raise StudioGrantError("grant exceeds its size limit")
        parts = token.split(".")
        if len(parts) != 3:
            raise StudioGrantError("invalid signed grant")
        header = _json(_decode(parts[0], maximum=1024))
        if set(header) != {"typ", "alg", "kid"} or header["typ"] != GRANT_TYPE or header["alg"] != "EdDSA":
            raise StudioGrantError("unsupported grant header")
        kid = _identifier(header["kid"], maximum=128)
        key = self._keys.get(kid)
        if key is None:
            raise StudioGrantError("unknown signing key")
        payload = _decode(parts[1], maximum=7168)
        signature = _decode(parts[2], maximum=128)
        try:
            key.verify(signature, (parts[0] + "." + parts[1]).encode("ascii"))
        except (InvalidSignature, ValueError):
            raise StudioGrantError("invalid grant signature") from None
        claims = _json(payload)
        if (
            claims.get("iss") != self._trust.issuer
            or claims.get("aud") != self._trust.service_id
            or claims.get("workspace_id") != self._trust.workspace_id
            or claims.get("scope") != "service.use"
            or origin != self._trust.issuer
        ):
            raise StudioGrantError("grant authority binding does not match")
        subject = _identifier(claims.get("sub"))
        _identifier(claims.get("jti"), maximum=128)
        claimed_client = _identifier(claims.get("client_id"))
        client_uuid = claimed_client.removeprefix("web-client-")
        try:
            canonical_client = str(uuid.UUID(client_uuid))
        except ValueError:
            raise StudioGrantError("grant client must be a UUID") from None
        if canonical_client != client_uuid or client_id != claimed_client:
            raise StudioGrantError("grant client binding does not match")
        issued, not_before, expires = (claims.get(name) for name in ("iat", "nbf", "exp"))
        now = time.time()
        if type(issued) is not int or type(not_before) is not int or type(expires) is not int:
            raise StudioGrantError("grant timestamps must be integer Unix seconds")
        if (
            not 0 < expires - issued <= MAX_GRANT_TTL_S
            or not issued <= not_before < expires
            or issued > now + CLOCK_SKEW_S
            or not_before > now + CLOCK_SKEW_S
            or expires <= now
        ):
            raise StudioGrantError("grant is expired, premature, or outside its lifetime limit")
        identity = (
            self._trust.issuer,
            subject,
            self._trust.workspace_id,
            self._trust.service_id,
            claimed_client,
            self._trust.issuer,
        )
        principal = "studio:" + hashlib.sha256(json.dumps(identity).encode("utf-8")).hexdigest()
        return VerifiedStudioGrant(identity, expires, principal)


@dataclass(slots=True)
class StudioGrantBinding:
    identity: tuple[str, str, str, str, str, str]
    expires_at: int
    deadline: float
    references: int = 0
    changed: asyncio.Event = field(default_factory=asyncio.Event, repr=False)

    @property
    def expired(self) -> bool:
        return time.monotonic() >= self.deadline

    async def wait_expired(self) -> None:
        while not self.expired:
            self.changed.clear()
            with suppress(TimeoutError):
                await asyncio.wait_for(self.changed.wait(), timeout=max(0.0, self.deadline - time.monotonic()))


class StudioGrantBindings:
    """Bounded event-loop-owned bindings shared by direct REST, tickets, and media."""

    def __init__(self, *, capacity: int = 4096) -> None:
        self._capacity = capacity
        self._bindings: dict[tuple[str, str, str, str, str, str], StudioGrantBinding] = {}

    def bind(self, grant: VerifiedStudioGrant) -> StudioGrantBinding:
        binding = self._bindings.get(grant.identity)
        if binding is None:
            self._bindings = {
                key: value for key, value in self._bindings.items() if value.references or not value.expired
            }
            if len(self._bindings) >= self._capacity:
                raise StudioGrantError("Studio authorization binding capacity is exhausted")
            binding = StudioGrantBinding(
                grant.identity,
                grant.expires_at,
                time.monotonic() + grant.expires_at - time.time(),
            )
            self._bindings[grant.identity] = binding
        elif grant.expires_at > binding.expires_at:
            binding.expires_at = grant.expires_at
            binding.deadline = time.monotonic() + grant.expires_at - time.time()
            binding.changed.set()
        return binding


def reject_relay_candidate(value: str) -> None:
    """Refuse TURN relay candidates without excluding globally addressed direct hosts."""
    fields = value.removeprefix("a=").removeprefix("candidate:").split()
    if len(fields) < 8 or fields[6] != "typ" or fields[7] not in {"host", "srflx", "prflx"}:
        raise ValueError("Studio direct media requires a non-relay ICE candidate")


def reject_relay_sdp(value: str) -> None:
    for line in value.splitlines():
        if line.startswith("a=candidate:"):
            reject_relay_candidate(line)
