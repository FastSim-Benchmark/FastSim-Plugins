"""Explicit, audited robot-manifest substitutions for sensor-only render jobs."""

from collections.abc import Mapping

from .command import verify_physics_integration_contract, verify_simulation_contract
from .errors import ReplayCompatibilityError


def verify_render_contract(source, target, overrides):
    # Robot render substitutions may relax component provenance, but they may
    # never relax native physics integration semantics.
    verify_physics_integration_contract(source, target)
    try:
        verify_simulation_contract(source, target)
        return
    except ReplayCompatibilityError:
        if not overrides:
            raise

    def field(value, name):
        return value.get(name) if isinstance(value, Mapping) else getattr(value, name, None)

    def plain(value):
        if isinstance(value, Mapping):
            return {k: plain(v) for k, v in value.items()}
        if isinstance(value, (tuple, list)):
            return [plain(v) for v in value]
        return value

    def same(name):
        a, b = field(source, name), field(target, name)
        if a is None or b is None or plain(a) != plain(b):
            raise ReplayCompatibilityError(f"render component override changes {name}")

    for name in ("backend", "seed", "control_targets"):
        same(name)
    a, b = field(source, "rates"), field(target, "rates")
    if not isinstance(a, Mapping) or not isinstance(b, Mapping):
        raise ReplayCompatibilityError("render component override requires source/target rates")
    for name in ("physics_hz", "control_hz", "rate_policy"):
        if name not in a or name not in b or a[name] != b[name]:
            raise ReplayCompatibilityError(f"render component override changes {name}")

    def components(value):
        entries = field(value, "components")
        if not isinstance(entries, (tuple, list)):
            raise ReplayCompatibilityError("render component override requires component provenance")
        result = {}
        for component in entries:
            if not isinstance(component, Mapping):
                raise ReplayCompatibilityError("invalid render component provenance")
            # Plugin selection changes from Mission to Replay/Record by design;
            # neither plugins nor sensors participate in the entity replay digest.
            if component.get("kind") in ("sensor", "plugin"):
                continue
            identity = component.get("identity")
            if not isinstance(identity, str) or identity in result:
                raise ReplayCompatibilityError("ambiguous render component identity")
            result[identity] = plain(component)
        return result

    sources, targets = components(source), components(target)
    if sources.keys() != targets.keys():
        raise ReplayCompatibilityError("render component override changes physical component identities")
    used = set()
    for identity, original in sources.items():
        replacement = targets[identity]
        if original == replacement:
            continue
        pair = (original.get("manifest_sha256"), replacement.get("manifest_sha256"))
        if pair not in overrides or original.get("kind") != "robot" or replacement.get("kind") != "robot":
            raise ReplayCompatibilityError("render component change is outside the explicit robot manifest pair")
        # Identity, kind, variant and every resource field are unchanged. The
        # operator separately audits that the new manifest only exposes links;
        # old FSR manifests do not carry full entity params/scale/semantics.
        allowed = {"manifest_sha256", "version"}
        if {k: v for k, v in original.items() if k not in allowed} != {
            k: v for k, v in replacement.items() if k not in allowed
        }:
            raise ReplayCompatibilityError("render component override changes robot resources or variant")
        if not original.get("resources"):
            raise ReplayCompatibilityError("render component override requires pinned robot resources")
        used.add(pair)
    if used != set(overrides):
        raise ReplayCompatibilityError("render component override pair does not match the actual manifests")


def verify_structural_render_contract(source, target):
    """Admit explicit render conversion only; native geometry gate still required."""
    def field(value, name):
        return value.get(name) if isinstance(value, Mapping) else getattr(value, name, None)
    def physical(value):
        components = field(value, 'components')
        if not isinstance(components, (list, tuple)):
            raise ReplayCompatibilityError('structural render requires component provenance')
        result = {}
        for item in components:
            if item.get('kind') in ('plugin', 'sensor'):
                continue
            key = item.get('identity')
            if not isinstance(key, str) or key in result:
                raise ReplayCompatibilityError('ambiguous structural component identity')
            result[key] = item
        return result
    a, b = physical(source), physical(target)
    if a.keys() != b.keys():
        raise ReplayCompatibilityError('structural render physical identities differ')
    for key, original in a.items():
        replacement = b[key]
        if original.get('kind') != replacement.get('kind'):
            raise ReplayCompatibilityError('structural render component kinds differ')
        if original.get('kind') in ('fluid', 'deformable') and original != replacement:
            raise ReplayCompatibilityError('structural render procedural component provenance differs')
    source_rates, target_rates = field(source, 'rates'), field(target, 'rates')
    if not isinstance(source_rates, Mapping) or not isinstance(target_rates, Mapping):
        raise ReplayCompatibilityError('structural render requires clock rates')
    for name in ('physics_hz', 'control_hz', 'rate_policy'):
        if name not in source_rates or name not in target_rates or source_rates[name] != target_rates[name]:
            raise ReplayCompatibilityError('structural render clock rates differ')
