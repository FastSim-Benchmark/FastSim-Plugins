"""Private immutable numeric samples over one validated complete pair inventory."""
from collections.abc import Iterator, Mapping
from dataclasses import dataclass
from types import MappingProxyType
from typing import Any

from .contact_exit_guard import CollisionPair


@dataclass(frozen=True, slots=True, init=False, eq=False)
class _DistanceInventory:
    pairs: tuple[CollisionPair, ...]
    indices: Mapping[CollisionPair, int]

    def __init__(self, pairs: tuple[CollisionPair, ...]) -> None:
        if (not isinstance(pairs, tuple) or not pairs or any(not isinstance(pair, tuple) or len(pair) != 2 or any(
                not isinstance(name, str) or not name or name != name.strip() for name in pair
        ) for pair in pairs)):
            raise ValueError('contact exit requires exact collision identities')
        indices = {pair: index for index, pair in enumerate(pairs)}
        if len(indices) != len(pairs):
            raise ValueError('contact exit collision inventory contains duplicate pairs')
        object.__setattr__(self, 'pairs', pairs)
        object.__setattr__(self, 'indices', MappingProxyType(indices))


@dataclass(frozen=True, slots=True, init=False, eq=False)
class _DistanceSample(Mapping[CollisionPair, float]):
    inventory: _DistanceInventory
    _values: Any

    def __init__(self, inventory: _DistanceInventory, values: Any) -> None:
        import numpy as np

        raw = np.asarray(values)
        if (not isinstance(values, np.ndarray) or raw.dtype.kind not in 'fi' or raw.shape != (len(inventory.pairs),)
                or not np.all(np.isfinite(raw))):
            raise ValueError('contact exit distances must be finite signed metres')
        object.__setattr__(self, 'inventory', inventory)
        # A read-only flag on a caller-owned array is insufficient: its owner
        # could enable writes again after validation. Bytes own this sample.
        packed = np.asarray(raw, dtype=np.float64).tobytes()
        object.__setattr__(self, '_values', np.frombuffer(packed, dtype=np.float64))

    def __len__(self) -> int:
        return len(self.inventory.pairs)

    def __iter__(self) -> Iterator[CollisionPair]:
        return iter(self.inventory.pairs)

    def __getitem__(self, pair: CollisionPair) -> float:
        return float(self._values[self.inventory.indices[pair]])

    def ordinary_violation(self, active: frozenset[CollisionPair], clearance: float) -> CollisionPair | None:
        import numpy as np

        for index in np.flatnonzero(self._values < clearance):
            pair = self.inventory.pairs[int(index)]
            if pair not in active:
                return pair
        return None
