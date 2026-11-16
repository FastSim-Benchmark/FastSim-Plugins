"""Unilateral separation checks over a complete, fixed collision-pair inventory.

The numerical adapter owns geometry and supplies signed distances. This guard
never removes a collision pair or issues physical control. A clear contact set
is necessary, but is not sufficient to report the requested pose as reached.
"""

import math
from collections.abc import Iterator, Mapping
from typing import TypeAlias

from .contact_exit_config import MAX_CONTACT_PENETRATION_M

CollisionPair: TypeAlias = tuple[str, str]


class ContactSeparationRegression(ValueError):
    """A declared active contact regressed; other guard failures are distinct."""


def _distances(values: Mapping[CollisionPair, float]) -> dict[CollisionPair, float]:
    if not isinstance(values, Mapping) or not values:
        raise ValueError("contact exit requires a nonempty complete collision inventory")
    result = {}
    for pair, value in values.items():
        if (not isinstance(pair, tuple) or len(pair) != 2
                or any(not isinstance(name, str) or not name or name != name.strip() for name in pair)):
            raise ValueError("contact exit collision pairs must contain two exact frame/geometry identities")
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
            raise ValueError("contact exit distances must be finite signed metres")
        result[pair] = float(value)
    return result


class UnilateralContactGuard:
    """Validate every sample atomically; retired contacts may not reappear.

    ``contact_pairs`` is the resolved explicit request. ``initial_distances``
    must cover the adapter's entire prepared collision inventory, including
    other scene collisions and enabled self-collision pairs. Later samples
    must retain exactly that inventory, even after contact clears.
    """

    def __init__(
        self,
        initial_distances: Mapping[CollisionPair, float],
        contact_pairs: frozenset[CollisionPair],
        *,
        minimum_clearance_m: float = .005,
    ) -> None:
        if (isinstance(minimum_clearance_m, bool) or not isinstance(minimum_clearance_m, (int, float))
                or not math.isfinite(minimum_clearance_m) or minimum_clearance_m <= 0.):
            raise ValueError("contact exit clearance must be finite and positive")
        from ._contact_exit_distances import _DistanceSample

        initial = initial_distances if type(initial_distances) is _DistanceSample else _distances(initial_distances)
        if (not isinstance(contact_pairs, frozenset) or not contact_pairs
                or not contact_pairs.issubset(initial)):
            raise ValueError("contact exit identities must resolve inside the complete collision inventory")
        self.minimum_clearance_m = float(minimum_clearance_m)
        self._active = frozenset(pair for pair in contact_pairs if initial[pair] < minimum_clearance_m)
        if not self._active:
            raise ValueError("contact exit did not capture a declared near-contact pair")
        self._dense_inventory = initial.inventory if type(initial) is _DistanceSample else None
        checked: Iterator[tuple[CollisionPair, float]]
        if type(initial) is _DistanceSample:
            violation = initial.ordinary_violation(self._active, minimum_clearance_m)
            if violation is not None:
                raise ValueError(f"contact exit has an undeclared collision: {violation!r}")
            checked = ((pair, initial[pair]) for pair in self._active)
        else:
            checked = iter(initial.items())
        for pair, gap in checked:
            if pair in self._active:
                if gap < -MAX_CONTACT_PENETRATION_M:
                    raise ValueError(f"contact exit initial penetration exceeds 2 mm: {pair!r}")
            elif gap < minimum_clearance_m:
                raise ValueError(f"contact exit has an undeclared collision: {pair!r}")
        # Identities are validated once, but every later distance remains live.
        # Only active contacts need a best-separation history. Keeping ordinary
        # far pairs in every fork copies an entire scene for each short segment.
        self._inventory = initial.keys()
        self._last = {pair: initial[pair] for pair in self._active}
        self._separated: frozenset[CollisionPair] = frozenset()

    @property
    def all_contacts_clear(self) -> bool:
        return self._active.issubset(self._separated)

    def fork(self) -> "UnilateralContactGuard":
        """Check a proposed future path without advancing measured history."""
        result = object.__new__(type(self))
        result.minimum_clearance_m = self.minimum_clearance_m
        result._active = self._active
        result._inventory = self._inventory
        result._dense_inventory = self._dense_inventory
        result._last = dict(self._last)
        result._separated = self._separated
        return result

    def _rebind_equivalent_inventory(self, distances: Mapping[CollisionPair, float]) -> None:
        """Adopt equal immutable topology, never distances or separation history.

        A replacement geometry owns a new dense array inventory. Check exact
        pair order once before using its numeric fast path; otherwise every
        sample would expand the entire scene into a Python dictionary.
        """
        from ._contact_exit_distances import _DistanceSample

        if type(distances) is _DistanceSample and self._dense_inventory is not None:
            if distances.inventory.pairs != self._dense_inventory.pairs:
                raise ValueError('contact exit collision inventory changed or omitted a pair')
            self._dense_inventory = distances.inventory
            self._inventory = distances.keys()

    def _reference_branch(self, initial_distances: Mapping[CollisionPair, float]) -> "UnilateralContactGuard":
        """Check reference progress from its own C0, retaining measured retirements.

        An acknowledged reference may lag an outward-moving measured state.
        Its existing C0 is not a new physical observation. The separate actual
        to candidate segment still uses an unmodified measured-history fork.
        """
        initial = self._current(initial_distances)
        result = self.fork()
        for pair in self._active - self._separated:
            result._last[pair] = initial[pair]
        result.validate(initial)
        return result

    def _current(self, distances: Mapping[CollisionPair, float]) -> Mapping[CollisionPair, float]:
        from ._contact_exit_distances import _DistanceSample

        if type(distances) is _DistanceSample and distances.inventory is self._dense_inventory:
            return distances
        if not isinstance(distances, Mapping) or distances.keys() != self._inventory:
            raise ValueError("contact exit collision inventory changed or omitted a pair")
        # Equal keys already have the exact validated identities. Numeric values
        # are checked and copied afresh; neither a distance nor clearance is cached.
        current = {}
        for pair, gap in distances.items():
            if isinstance(gap, bool) or not isinstance(gap, (int, float)) or not math.isfinite(gap):
                raise ValueError("contact exit distances must be finite signed metres")
            current[pair] = float(gap)
        return current

    def validate(self, distances: Mapping[CollisionPair, float]) -> None:
        current = self._current(distances)
        separated = set(self._separated)
        from ._contact_exit_distances import _DistanceSample

        checked: Iterator[tuple[CollisionPair, float]]
        if type(current) is _DistanceSample:
            violation = current.ordinary_violation(self._active-self._separated, self.minimum_clearance_m)
            if violation is not None:
                raise ValueError(f"contact exit collided outside an active contact: {violation!r}")
            checked = ((pair, current[pair]) for pair in self._active)
        else:
            checked = iter(current.items())
        for pair, gap in checked:
            if pair in self._active and pair not in self._separated:
                if gap < -MAX_CONTACT_PENETRATION_M:
                    raise ValueError(f"contact exit penetration exceeds 2 mm: {pair!r}")
                if gap + 1e-6 < self._last[pair]:
                    raise ContactSeparationRegression(f"contact exit deepened a contact: {pair!r}")
                if gap >= self.minimum_clearance_m:
                    separated.add(pair)
            elif gap < self.minimum_clearance_m:
                raise ValueError(f"contact exit collided outside an active contact: {pair!r}")
        # Compare against the best separation reached, so per-sample floating
        # point allowance cannot accumulate into physical inward motion.
        self._last = {pair: max(gap, current[pair]) for pair, gap in self._last.items()}
        self._separated = frozenset(separated)
